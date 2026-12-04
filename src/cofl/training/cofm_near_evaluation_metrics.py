"""Point-weighted temporal evaluation and fixed near-field selection guards."""
from __future__ import annotations

import numpy as np

from cofl.experiments.cofm_map_metrics import (
    _frame, _angle, _ratio, temporal_metrics,
    TEACHER_DIRECTION_EPS, PREDICTION_DIRECTION_EPS,
)


def pooled_temporal_metrics(sequences, prediction_key, lags=(1, 2, 4)):
    """Pool raw matched points, keeping every sequence boundary intact."""
    lags = tuple(lags)
    # Validate even when no sequences were supplied.
    temporal_metrics([], prediction_key, lags)
    sequences = [list(sequence) for sequence in sequences]
    for sequence in sequences:
        temporal_metrics(sequence, prediction_key, lags=())
    prepared = [[_frame(f, prediction_key) for f in seq] for seq in sequences]
    result = {}
    for lag in lags:
        nref = nfinite = nrefdir = ndir = possible = overlap = supported = directional = 0
        squared = 0.
        angular = []
        for sequence in prepared:
            pairs = max(len(sequence) - int(lag), 0)
            possible += pairs
            for i in range(pairs):
                ids0, t0, p0, r0 = sequence[i]
                ids1, t1, p1, r1 = sequence[i + lag]
                _, a, b = np.intersect1d(ids0, ids1, assume_unique=True, return_indices=True)
                ref = r0[a] & r1[b]
                finite = ref & np.isfinite(p0[a]).all(axis=1) & np.isfinite(p1[b]).all(axis=1)
                refdir = ref & (np.linalg.norm(t0[a], axis=1) > TEACHER_DIRECTION_EPS) & (np.linalg.norm(t1[b], axis=1) > TEACHER_DIRECTION_EPS)
                direction = refdir & finite & (np.linalg.norm(p0[a], axis=1) > PREDICTION_DIRECTION_EPS) & (np.linalg.norm(p1[b], axis=1) > PREDICTION_DIRECTION_EPS)
                nref += int(ref.sum())
                nfinite += int(finite.sum())
                nrefdir += int(refdir.sum())
                ndir += int(direction.sum())
                overlap += int(ref.any())
                supported += int(finite.any())
                directional += int(direction.any())
                squared += float(np.square(p0[a][finite] - p1[b][finite]).sum())
                if direction.any():
                    angular.append(_angle(p0[a][direction], p1[b][direction]))
        angles = np.concatenate(angular) if angular else np.empty(0)
        mean = float(angles.mean()) if ndir else None
        p95 = float(np.percentile(angles, 95)) if ndir else None
        rmse = float(np.sqrt(squared / (2 * nfinite))) if nfinite else None
        result[str(lag)] = dict(
            component_rmse=rmse, aligned_pair_rmse=rmse,
            direction_mean_deg=mean, direction_p95_deg=p95,
            aligned_pair_angle_mean_deg=mean, aligned_pair_angle_p95_deg=p95,
            vector_coverage=_ratio(nfinite, nref), direction_coverage=_ratio(ndir, nrefdir),
            reference_common_points=nref, finite_common_points=nfinite,
            reference_direction_points=nrefdir, valid_direction_points=ndir,
            missing_count=nref-nfinite, possible_frame_pairs=possible,
            reference_overlap_frame_pairs=overlap, supported_frame_pairs=supported,
            directional_frame_pairs=directional, frame_pair_coverage=_ratio(supported, possible),
            scope='Raw world vectors at identical world_index within each sequence; no runtime memory or zero imputation')
    return result


def choose_near_candidate(control, treatment):
    """Require every fixed guard; absent or nonfinite metrics fail closed."""
    checks = {}

    def value(data, path):
        try:
            for key in path:
                data = data[key]
            if data is None or isinstance(data, (bool, str)):
                return None
            number = float(data)
            return number if np.isfinite(number) else None
        except (KeyError, TypeError, ValueError, OverflowError):
            return None

    def compare(name, path, factor=1., offset=0., minimum=False, amplitude=False):
        c, t = value(control, path), value(treatment, path)
        if amplitude and c is not None and t is not None:
            c, t = abs(c - 1.), abs(t - 1.)
        checks[name] = bool(c is not None and t is not None and
                            (t >= factor*c + offset if minimum else t <= factor*c + offset))

    compare('near_rmse', ('near', 'component_rmse'), .9)
    compare('near_direction', ('near', 'direction_mean_deg'), .9)
    compare('visible_rmse', ('visible', 'component_rmse'), 1.02)
    compare('visible_direction', ('visible', 'direction_mean_deg'), offset=.5)
    compare('critical_direction', ('critical', 'direction_mean_deg'), offset=1.)
    compare('critical_p95', ('critical', 'direction_p95_deg'), offset=3.)
    compare('visible_amplitude', ('visible', 'amplitude_rms_ratio'), offset=.02, amplitude=True)
    compare('visible_near_zero', ('visible_magnitude', 'supported_near_zero_fraction'), offset=.01)
    compare('visible_direction_coverage', ('visible', 'direction_coverage'), offset=-.01, minimum=True)
    for label, data in (('control', control), ('treatment', treatment)):
        count = value(data, ('critical', 'valid_direction_points'))
        checks[f'{label}_critical_support'] = bool(count is not None and count >= 256)
    # Include unexpected reported lags as well as the required benchmark lags.
    lag_keys = {'1', '2', '4'}
    for data in (control, treatment):
        if isinstance(data.get('temporal'), dict):
            lag_keys.update(data['temporal'])
    for lag in sorted(lag_keys, key=str):
        compare(f'temporal_{lag}_direction', ('temporal', lag, 'direction_mean_deg'), 1.05, .01)
        compare(f'temporal_{lag}_rmse', ('temporal', lag, 'component_rmse'), 1.05, 1e-5)
        compare(f'temporal_{lag}_coverage', ('temporal', lag, 'direction_coverage'), offset=-.01, minimum=True)
    return dict(qualified=all(checks.values()), checks=checks)
