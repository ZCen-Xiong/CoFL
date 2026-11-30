import numpy as np
import pytest
import torch
from cofl.experiments.cofm_reference_eval import visible_near_labels,reference_join_metrics
from cofl.models.cofm import CofMConfig,CofMPolicy
from cofl.planning.point_field import PointTeacher
from cofl.planning.configuration_field import PlanarWorld,Box2D


def test_dense_near_queries_keep_training_normalization_and_visibility(tmp_path):
    teacher=PointTeacher(PlanarWorld('test',Box2D(0,4,-2,2),(),(.5,0),(3.8,0)),resolution=.05).solve()
    teacher.save(tmp_path/'teacher.npz');pose=dict(state_xy=[.5,0.],heading_rad=.2)
    with np.load(tmp_path/'teacher.npz') as archive:
        labels=visible_near_labels(archive,pose,np.full((240,320),15.),radius_m=2.)
    distance=np.linalg.norm(labels['world_xy']-pose['state_xy'],axis=1)
    assert len(distance)>100 and distance.max()<=2.+1e-6
    np.testing.assert_allclose(labels['query'][:,1],distance/5,atol=1e-7)


def record(timestamp,shift=0.):
    x=(timestamp+np.arange(31)*.02)*.2+shift
    trajectory=np.stack((np.stack((x,np.full(31,.41)),-1),np.stack((x,np.full(31,-.41)),-1)),axis=1)
    return dict(route='route',status='ok',timestamp_s=timestamp,integration_dt_s=.02,endpoints_world=trajectory.tolist())


def test_both_endpoint_position_and_velocity_are_checked_at_same_timestamp():
    continuous=reference_join_metrics([record(0.),record(.2)])
    assert continuous['checked_consecutive_02s_links']==1
    assert continuous['checked_velocity_links']==1 and continuous['checked_consecutive_02s_velocity_links']==1
    assert continuous['endpoint_position_jump_max_m']<1e-10
    assert continuous['endpoint_velocity_jump_max_m_s']<1e-10
    jump=reference_join_metrics([record(0.),record(.2,.1)])
    assert jump['endpoint_position_jump_max_m']==pytest.approx(.1)
    missing=reference_join_metrics([record(0.),record(1.)])
    assert missing['uncovered_previous_reference_links']==1
    assert missing['endpoint_position_jump_max_m'] is None
    assert missing['checked_velocity_links']==0 and missing['unmeasured_velocity_links']==1


def test_reference_end_position_does_not_imply_measurable_old_velocity():
    old=record(0.);old['endpoints_world']=old['endpoints_world'][:11]
    result=reference_join_metrics([old,record(.2)])
    assert result['checked_reference_links']==1
    assert result['endpoint_position_jump_max_m']<1e-10
    assert result['checked_velocity_links']==0
    assert result['position_links_without_velocity_support']==1
    assert result['endpoint_velocity_jump_max_m_s'] is None


def test_point_prediction_does_not_depend_on_other_queries_in_batch():
    torch.set_num_threads(2);torch.manual_seed(31);model=CofMPolicy(CofMConfig(image_size=64,d_model=32)).eval()
    query=torch.tensor([[[.1,.15],[-.4,.3],[.7,.2]]])
    with torch.no_grad():
        features=model.encode(rgb=torch.rand(1,3,64,64),depth=torch.ones(1,1,64,64),goal_ego=torch.tensor([[1.,0.]]))
        # Isolate query interaction from FP32 GEMM rounding under different batch shapes.
        model.decoder.double();query=query.double()
        context=model.decoder.prepare_context(features.double())
        joint=model.decoder.decode(query,context)
        one=model.decoder.decode(query[:,:1],context)
    torch.testing.assert_close(joint[:,:1],one,atol=1e-10,rtol=1e-10)
