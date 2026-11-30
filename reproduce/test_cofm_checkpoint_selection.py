"""Checkpoint choice follows house-balanced world errors with a fidelity guard."""
from types import SimpleNamespace
import math
import numpy as np
import pytest
import torch
from cofl.training.cofm_checkpoint_selection import world_consistency_score,world_consistency_guard
from cofl.training.cofm_temporal import validation_score


def test_world_ranking_uses_equal_house_weight_and_ignores_composite_loss():
    value=dict(objective=.001,by_house={
        'large':dict(aligned_pair_angle_mean_deg=1.,aligned_pair_angle_p95_deg=3.),
        'small':dict(aligned_pair_angle_mean_deg=5.,aligned_pair_angle_p95_deg=7.)})
    assert world_consistency_score(value)==8.
    value['objective']=10.
    assert world_consistency_score(value)==8.


def test_world_guard_rejects_wrong_or_degenerate_fields_despite_small_temporal_error():
    baseline=dict(heldout_field_rmse=.1,aligned_pair_rmse=.02)
    candidate=dict(sampled_teacher_field_rmse=.11,aligned_pair_rmse=.01,pair_direction_coverage=1.)
    assert world_consistency_guard(candidate,baseline)
    assert not world_consistency_guard(dict(candidate,sampled_teacher_field_rmse=.2),baseline)
    assert not world_consistency_guard(dict(candidate,aligned_pair_rmse=.03),baseline)
    assert not world_consistency_guard(dict(candidate,pair_direction_coverage=.5),baseline)
    assert not world_consistency_guard(dict(candidate,aligned_pair_rmse=float('nan')),baseline)


def test_sampled_validation_preserves_house_balance_and_reports_fidelity():
    class IdentityModel:
        def eval(self):return self
        def train(self):return self
        def __call__(self,query,**kwargs):return query
    frames=[]
    for n,v in [(1000,[1.,0.]),(1000,[1.,0.]),(16,[1.,0.]),(16,[0.,1.])]:
        frames.append(dict(labels=dict(query=np.tile(v,(n,1)).astype(np.float32),
                                       field=np.tile([1.,0.],(n,1)).astype(np.float32)),
                           pose=dict(heading_rad=0.)))
    data=SimpleNamespace(frames=frames,validation_ids=[0,1,2,3],
        pairs=[(0,1,np.arange(1000),np.arange(1000)),(2,3,np.arange(16),np.arange(16))],
        manifest=dict(routes=[dict(frames=2,house_id='large',scene_id='a'),dict(frames=2,house_id='small',scene_id='b')]),
        inputs=lambda ids:{})
    value=validation_score(IdentityModel(),data,2.,'cpu',return_metrics=True)
    assert value['by_house']['large']['aligned_pair_angle_mean_deg']==pytest.approx(0.)
    assert value['by_house']['small']['aligned_pair_angle_mean_deg']==pytest.approx(90.)
    assert world_consistency_score(value)==pytest.approx(90.)
    assert value['sampled_world_points']==528
    assert value['sampled_teacher_field_rmse']==pytest.approx(math.sqrt(32/2112))
    assert value['pair_direction_coverage']==1.
