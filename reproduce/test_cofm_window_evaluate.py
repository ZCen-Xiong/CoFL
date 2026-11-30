"""Lag evaluation keeps route boundaries and reports missing directions honestly."""
from copy import deepcopy
from types import SimpleNamespace
import numpy as np
import pytest
from cofl.experiments.cofm_window_evaluate import lag_metrics,window_guard,multiframe_score


def test_multiple_lags_use_matched_world_ids_and_never_cross_routes():
    frames=[];predictions=[];routes=[]
    for house in ['one','two']:
        for i in range(5):
            frames.append(dict(pose=dict(heading_rad=0.),labels=dict(world_index=np.array([1,2]),world_xy=np.array([[0.,0.],[2.,0.]]))))
            predictions.append(np.array([[1.,0.],[1.,0.]]))
        routes.append(dict(frames=5,house_id=house,width_bucket='65-85cm',measured_gap_point_fine_xy=[0.,0.]))
    predictions[4]=np.array([[0.,1.],[1.,0.]])
    data=SimpleNamespace(frames=frames,manifest=dict(routes=routes))
    value=lag_metrics(data,predictions)
    assert value['1']['possible_frame_pairs']==8 and value['4']['possible_frame_pairs']==2
    assert value['4']['evaluated_world_pairs']==4
    assert value['4']['common_world_point_coverage']==1.
    assert value['4']['aligned_pair_angle_mean_deg']==pytest.approx(22.5)
    assert value['4']['near_gap']['aligned_pair_angle_mean_deg']==pytest.approx(45.)
    assert set(value['4']['by_house'])=={'one','two'}
    assert value['4']['by_house']['two']['aligned_pair_angle_mean_deg']==pytest.approx(0.)
    empty=lag_metrics(data,predictions,lags=[6])['6']
    assert empty['aligned_pair_rmse'] is None and empty['frame_pair_coverage']==0.


def test_disjoint_visible_points_count_as_no_overlap_not_zero_error():
    frames=[dict(pose=dict(heading_rad=0.),labels=dict(world_index=np.array([i]),world_xy=np.array([[0.,0.]]))) for i in range(2)]
    data=SimpleNamespace(frames=frames,manifest=dict(routes=[dict(frames=2,house_id='one',width_bucket='65-85cm',measured_gap_point_fine_xy=[0.,0.])]))
    value=lag_metrics(data,[np.ones((1,2)),np.ones((1,2))],lags=[1])['1']
    assert value['union_world_point_observations']==2 and value['common_world_point_coverage']==0.
    assert value['aligned_pair_rmse'] is None and value['aligned_pair_angle_mean_deg'] is None


def fixture():
    pair=dict(aligned_pair_rmse=.01,aligned_pair_angle_mean_deg=2.,aligned_pair_angle_p95_deg=6.,pair_direction_coverage=1.)
    return dict(heldout_field_rmse=.04,heldout_direction_error_deg=10.,
        amplitude=dict(amplitude_rms_ratio=1.,near_zero_prediction_fraction=0.,near_teacher_field_rmse=.06),
        lag_metrics={str(lag):dict(pair,by_house={'one':dict(pair),'two':dict(pair)}) for lag in [1,2,4]})


def test_multilag_selection_is_fixed_and_guard_rejects_long_lag_collapse():
    baseline=fixture();value=deepcopy(baseline)
    assert multiframe_score(value)==8. and window_guard(value,baseline)
    value['lag_metrics']['4']['by_house']['two']['pair_direction_coverage']=0.
    assert not window_guard(value,baseline)
    value=deepcopy(baseline);value['lag_metrics']['4']['aligned_pair_rmse']=.03
    assert not window_guard(value,baseline)
    value=deepcopy(baseline);value['amplitude']['amplitude_rms_ratio']=.1
    assert not window_guard(value,baseline)
