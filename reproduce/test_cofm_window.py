"""Physical point matching, discontinuity boundaries and multi-view loss scale."""
from types import SimpleNamespace
import numpy as np
import pytest
import torch
from cofl.runtime.temporal_field import rotation
from cofl.training.cofm_temporal import temporal_terms
from cofl.training.cofm_window import WindowIndex,PoseWindow,sample_window,window_temporal_terms,freeze_batch_norm_statistics,packed_window_loss,backward_window_batch


def pose(i):
    xy=np.array([i*.05,0.]);yaw=i*.02
    return dict(state_xy=xy.tolist(),heading_rad=yaw,timestamp_s=i*.2,
                goal_ego=((np.array([2.,0.])-xy)@rotation(yaw)).tolist())


def indexed_data():
    frames=[dict(pose=pose(i)) for _ in range(2) for i in range(8)]
    routes=[dict(directory='train-route',house_id='train-house',scene_id='a',frames=8,goal=[2.,0.],split='train'),
            dict(directory='val-route',house_id='val-house',scene_id='b',frames=8,goal=[2.,0.],split='validation')]
    return SimpleNamespace(frames=frames,manifest=dict(routes=routes),train_ids=list(range(8)),validation_ids=list(range(8,16)))


def test_windows_stay_in_route_house_split_and_have_stride_one():
    data=indexed_data();index=WindowIndex(data,5)
    assert [w.frame_ids for w in index.train]==[tuple(range(i,i+5)) for i in range(4)]
    assert len(index.validation)==4
    assert all(min(w.frame_ids)>=8 for w in index.validation)
    assert {w.house_id for w in index.train}=={'train-house'}


@pytest.mark.parametrize('kind',['time','reset','translation','yaw'])
def test_pose_or_clock_discontinuity_breaks_windows(kind):
    data=indexed_data();p=data.frames[4]['pose']
    if kind=='time':p['timestamp_s']+=.01
    if kind=='reset':p['pose_reset']=True
    if kind=='translation':
        p['state_xy'][0]+=1.;p['goal_ego']=((np.array([2.,0.])-p['state_xy'])@rotation(p['heading_rad'])).tolist()
    if kind=='yaw':
        p['heading_rad']+=1.;p['goal_ego']=((np.array([2.,0.])-p['state_xy'])@rotation(p['heading_rad'])).tolist()
    index=WindowIndex(data,3)
    assert index.boundaries
    assert not any(w.frame_ids[0]<4<=w.frame_ids[-1] for w in index.train)


def test_target_change_cannot_silently_use_same_canonical_teacher():
    data=indexed_data();data.frames[4]['pose']['goal_ego'][0]+=.2
    with pytest.raises(ValueError,match='canonical teacher'):WindowIndex(data,3)


def sparse_frames():
    frames=[]
    for ids in [[1,2],[2,3],[3,4]]:
        a=np.asarray(ids)
        frames.append(dict(pose=dict(heading_rad=0.),labels=dict(world_index=a,
            world_xy=np.stack((a*.1,a*0),-1),query=np.stack((a,a*.1),-1).astype(np.float32),
            field=np.tile([.2,0.],(len(a),1)).astype(np.float32))))
    return SimpleNamespace(frames=frames)


def test_pairwise_visible_tracks_do_not_require_all_frame_intersection():
    data=sparse_frames();window=PoseWindow((0,1,2),'r','h','train')
    sample=sample_window(data,window,np.random.default_rng(9),queries=8)
    np.testing.assert_array_equal(sample['anchor_world_ids'],[2,3])
    assert sample['query'].shape==(3,8,2)
    assert sample['coverage']['visible_anchor_observations']==4
    assert (sample['positions']<0).any()
    for t in range(3):
        for k,anchor in enumerate(sample['anchor_world_ids']):
            q=sample['positions'][t,k]
            if q>=0:assert sample['query'][t,q,0]==anchor


def test_same_id_at_different_world_position_is_rejected():
    data=sparse_frames();data.frames[1]['labels']['world_xy'][0,0]+=.01
    with pytest.raises(ValueError,match='different positions'):
        sample_window(data,PoseWindow((0,1,2),'r','h','train'),np.random.default_rng(9),queries=8)


def test_two_frame_temporal_loss_equals_existing_pair_loss():
    generator=torch.Generator().manual_seed(19)
    p=torch.rand(2,7,2,generator=generator,dtype=torch.float64,requires_grad=True)
    target=torch.ones_like(p);yaw=torch.tensor([0.,.3],dtype=torch.float64)
    positions=torch.arange(7).repeat(2,1)
    a,b=temporal_terms(p,yaw,target);c,d,stats=window_temporal_terms(p,yaw,target,positions)
    torch.testing.assert_close(a,c,atol=1e-14,rtol=1e-14);torch.testing.assert_close(b,d,atol=1e-14,rtol=1e-14)
    assert stats['valid_tracks']==7


def test_invisible_observations_do_not_affect_loss_or_receive_gradient():
    yaw=torch.tensor([0.,.2,.4,.6,.8],dtype=torch.float64)
    world=np.array([.2,.1]);values=np.stack([world@rotation(float(a)) for a in yaw])[:,None]
    values[2]=99.;values[3]=-20.
    p=torch.tensor(values,requires_grad=True);target=torch.ones_like(p)
    positions=torch.tensor([[0],[0],[-1],[-1],[0]])
    mse,angular,stats=window_temporal_terms(p,yaw,target,positions)
    assert mse.item()<1e-25 and abs(angular.item())<1e-12
    (mse+angular).backward();assert torch.count_nonzero(p.grad[2:4])==0
    assert stats['valid_pair_observations']==3 and stats['by_lag'][4]['valid_pair_observations']==1


def test_tracks_are_equal_weight_even_with_different_observation_counts():
    p=torch.tensor([[[0.,0.],[0.,0.]],[[1.,0.],[0.,0.]],[[2.,0.],[2.,0.]]])
    target=torch.ones_like(p);positions=torch.tensor([[0,1],[0,-1],[0,1]])
    mse,_,stats=window_temporal_terms(p,torch.zeros(3),target,positions)
    # First point: (.5+2+.5)/3=1. Second point: one pair error=2. Equal-point mean=1.5.
    assert mse.item()==pytest.approx(1.5)
    assert stats['valid_pair_observations']==4


def test_no_overlap_is_unmeasured_not_a_zero_error_observation():
    p=torch.ones(5,2,2,requires_grad=True)
    mse,angle,stats=window_temporal_terms(p,torch.zeros(5),p.detach(),torch.empty((5,0),dtype=torch.long))
    assert stats['valid_tracks']==0 and stats['angular_tracks']==0
    (mse+angle).backward();assert torch.count_nonzero(p.grad)==0


def test_batch_norm_statistics_fixed_while_affine_parameters_remain_trainable():
    layer=torch.nn.BatchNorm1d(2);layer.train();before=layer.running_mean.clone()
    freeze_batch_norm_statistics(layer)
    layer(torch.tensor([[1.,2.],[3.,4.]])).square().mean().backward()
    torch.testing.assert_close(layer.running_mean,before)
    assert layer.weight.requires_grad and layer.weight.grad.abs().sum()>0


def test_window_microbatch_gradients_equal_full_batch_with_missing_observations():
    class Model(torch.nn.Module):
        def __init__(self):super().__init__();self.weight=torch.nn.Parameter(torch.tensor([.7,.3]))
        def forward(self,query,**kwargs):return query*self.weight
    data=sparse_frames();data.inputs=lambda frames:{}
    rng=np.random.default_rng(4)
    a=sample_window(data,PoseWindow((0,1,2),'r','h','train'),rng,queries=8)
    b=sample_window(data,PoseWindow((0,1),'r','h','train'),rng,queries=8)
    # Unequal frame, shared-point and target-direction counts must not change weighting.
    b['target'][0,3:]=0.
    packed=Model();loss,_=packed_window_loss(packed,data,[a,b],'cpu');loss.backward()
    micro=Model();values=backward_window_batch(micro,data,[a,b],'cpu')
    assert values['frame_encodes']==5
    assert values['loss']==pytest.approx(float(loss.detach()),rel=2e-6)
    torch.testing.assert_close(packed.weight.grad,micro.weight.grad,atol=1e-5,rtol=2e-6)
def test_deterministic_pooling_preserves_values_gradients_and_checkpoint_keys():
    from cofl.training.cofm_window import deterministic_training_pooling
    import torch
    from torch import nn
    model=nn.Sequential(nn.Conv2d(3,4,1),nn.AdaptiveAvgPool2d((7,7)))
    value=torch.randn(2,3,28,28,requires_grad=True)
    expected=model(value);expected.sum().backward();gradient=value.grad.clone();value.grad=None
    keys=list(model.state_dict())
    deterministic_training_pooling(model)
    actual=model(value);actual.sum().backward()
    torch.testing.assert_close(actual,expected)
    torch.testing.assert_close(value.grad,gradient)
    assert list(model.state_dict())==keys

