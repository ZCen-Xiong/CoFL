import numpy as np
import pytest

from cofl.training.cofm_near_evaluation_metrics import pooled_temporal_metrics, choose_near_candidate


def frame(n, angle=0., **metadata):
    radians = np.radians(angle)
    return dict(world_index=np.arange(n), target=np.tile([1., 0.], (n, 1)),
                predictions={'m': np.tile([np.cos(radians), np.sin(radians)], (n, 1))}, **metadata)


def test_point_pooling_percentile_and_rmse():
    sequences = [[frame(100), frame(100)], [frame(1), frame(1, 90)]]
    m = pooled_temporal_metrics(sequences, 'm')['1']
    assert m['direction_p95_deg'] == 0  # Mean of per-route P95 would be 45.
    assert m['direction_mean_deg'] == pytest.approx(90 / 101)
    assert m['component_rmse'] == pytest.approx(np.sqrt(1 / 101))
    assert m['possible_frame_pairs'] == 2
    assert m['reference_common_points'] == 101


def test_no_sequence_crossing_and_homogeneity():
    result = pooled_temporal_metrics([[frame(1)], [frame(1, 90)]], 'm')['1']
    assert result['possible_frame_pairs'] == 0
    assert result['direction_mean_deg'] is None
    assert result['vector_coverage'] is None
    with pytest.raises(ValueError, match='route_id'):
        pooled_temporal_metrics([[frame(1, route_id='a'), frame(1, route_id='b')]], 'm')


def test_zero_missing_and_no_overlap():
    a, b = frame(2), frame(2)
    a['predictions']['m'][:] = [[0, 0], [np.nan, np.nan]]
    b['predictions']['m'][:] = 0
    m = pooled_temporal_metrics([[a, b]], 'm')['1']
    assert m['vector_coverage'] == .5
    assert m['direction_coverage'] == 0
    assert m['direction_mean_deg'] is None
    assert m['component_rmse'] == 0
    assert m['missing_count'] == 1
    b['world_index'] += 10
    m = pooled_temporal_metrics([[a, b]], 'm')['1']
    assert m['reference_common_points'] == 0
    assert m['component_rmse'] is None
    assert m['possible_frame_pairs'] == 1


def evaluation():
    field = dict(component_rmse=1., direction_mean_deg=10., direction_p95_deg=20.,
                 amplitude_rms_ratio=1., direction_coverage=1., valid_direction_points=256)
    return dict(near=field.copy(), visible=field.copy(), critical=field.copy(),
                visible_magnitude=dict(supported_near_zero_fraction=0.),
                temporal={str(lag): dict(component_rmse=1., direction_mean_deg=10., direction_coverage=1.)
                          for lag in (1, 2, 4)})


def candidate():
    result = evaluation()
    result['near'].update(component_rmse=.9, direction_mean_deg=9.)
    return result


def test_guards_pass_and_reject_collapsed_magnitude():
    assert choose_near_candidate(evaluation(), candidate())['qualified']
    treatment = candidate()
    treatment['visible']['amplitude_rms_ratio'] = 0.
    assert not choose_near_candidate(evaluation(), treatment)['qualified']
    treatment = candidate()
    treatment['visible_magnitude']['supported_near_zero_fraction'] = .02
    assert not choose_near_candidate(evaluation(), treatment)['qualified']


@pytest.mark.parametrize('side', ['control', 'treatment'])
def test_every_required_metric_fails_closed(side):
    for section, metrics in evaluation().items():
        required = {'near': ('component_rmse', 'direction_mean_deg'),
                    'visible': ('component_rmse', 'direction_mean_deg', 'amplitude_rms_ratio', 'direction_coverage'),
                    'critical': ('direction_mean_deg', 'direction_p95_deg', 'valid_direction_points'),
                    'visible_magnitude': ('supported_near_zero_fraction',)}
        paths = [(section, k) for k in required[section]] if section != 'temporal' else [
            (section, lag, key) for lag, values in metrics.items() for key in values]
        for path in paths:
            for bad in (None, np.nan, np.inf, 'missing'):
                control, treatment = evaluation(), candidate()
                data = control if side == 'control' else treatment
                for key in path[:-1]:
                    data = data[key]
                if bad == 'missing':
                    del data[path[-1]]
                else:
                    data[path[-1]] = bad
                assert not choose_near_candidate(control, treatment)['qualified'], (side, path, bad)


def test_support_minimum_and_temporal_regression():
    treatment = candidate()
    treatment['critical']['valid_direction_points'] = 255
    assert not choose_near_candidate(evaluation(), treatment)['qualified']
    treatment = candidate()
    treatment['temporal']['2']['direction_mean_deg'] = 10.52
    assert not choose_near_candidate(evaluation(), treatment)['qualified']
