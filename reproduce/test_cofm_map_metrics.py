import numpy as np
import pytest
from cofl.experiments.cofm_map_metrics import field_metrics, temporal_metrics


def frame(ids, target, pred, reference=None, **metadata):
    return dict(world_index=np.asarray(ids,dtype=np.int64),target=np.asarray(target,dtype=float).reshape(-1,2),
                predictions={'m':np.asarray(pred,dtype=float).reshape(-1,2)},reference_valid=np.ones(len(ids),bool) if reference is None else reference,**metadata)


def test_missing_directions_do_not_disappear_from_denominator():
    m=field_metrics([[1,0],[1,0],[1,0],[0,0]],[[1,0],[0,0],[np.nan,np.nan],[0,0]])
    assert m['vector_coverage']==.75 and m['missing_count']==1
    assert m['direction_coverage']==pytest.approx(1/3)
    assert m['component_rmse']==pytest.approx(np.sqrt(1/6))
    assert m['amplitude_rms_ratio']==pytest.approx(np.sqrt(.5))
    assert m['teacher_angle_mean_deg']==0


def test_empty_unmeasurable_is_none():
    m=field_metrics(np.empty((0,2)),np.empty((0,2)))
    assert m['component_rmse'] is None and m['direction_coverage'] is None
    assert temporal_metrics([], 'm')['1']['aligned_pair_rmse'] is None


def test_world_matching_is_by_id_not_row_and_missing_is_counted():
    a=frame([1,2,3],[[1,0]]*3,[[1,0],[1,0],[np.nan,0]])
    b=frame([3,1,2],[[1,0]]*3,[[0,1],[0,1],[np.nan,0]])
    m=temporal_metrics([a,b],'m')['1']
    assert m['reference_common_points']==3 and m['finite_common_points']==1
    assert m['vector_coverage']==pytest.approx(1/3)
    assert m['direction_coverage']==pytest.approx(1/3)
    assert m['aligned_pair_rmse']==1 and m['direction_mean_deg']==90


def test_reference_mask_filters_evaluation_only_and_zero_predictions_fail_coverage():
    a=frame([1,2],[[1,0],[1,0]],[[0,0],[1,0]],reference=[True,False])
    b=frame([1,2],[[1,0],[1,0]],[[0,0],[-1,0]])
    m=temporal_metrics([a,b],'m')['1']
    assert m['reference_common_points']==1 and m['vector_coverage']==1
    assert m['aligned_pair_rmse']==0 and m['direction_coverage']==0
    assert m['direction_mean_deg'] is None


def test_absent_overlap_and_sequence_boundaries():
    a=frame([1],[[1,0]],[[1,0]],case_id='a')
    b=frame([2],[[1,0]],[[1,0]],case_id='a')
    m=temporal_metrics([a,b],'m')['1']
    assert m['vector_coverage'] is None and m['aligned_pair_rmse'] is None
    assert m['frame_pair_coverage']==0
    b['case_id']='b'
    with pytest.raises(ValueError,match='crosses'):temporal_metrics([a,b],'m')


def test_angle_percentile_is_over_points_not_pair_means():
    a=frame([1,2],[[1,0]]*2,[[1,0]]*2)
    b=frame([1,2],[[1,0]]*2,[[1,0],[0,1]])
    c=frame([1,2],[[1,0]]*2,[[1,0],[-1,0]])
    m=temporal_metrics([a,b,c],'m')['1']
    assert m['direction_mean_deg']==45 and m['direction_p95_deg']==90


def test_invalid_ids_and_shapes_are_rejected():
    a=frame([1,1],[[1,0]]*2,[[1,0]]*2)
    with pytest.raises(ValueError,match='Repeated'):temporal_metrics([a],'m')
    with pytest.raises(ValueError,match='shape'):field_metrics([1,0],[[1,0]])
    with pytest.raises(ValueError,match='positive'):temporal_metrics([], 'm',lags=[0])


def test_empty_frame_is_missing_not_error():
    a=frame([],[],[])
    b=frame([1],[[1,0]],[[1,0]])
    a['world_index']=[]
    m=temporal_metrics([a,b],'m')['1']
    assert m['reference_common_points']==0 and m['vector_coverage'] is None
    assert m['aligned_pair_rmse'] is None
