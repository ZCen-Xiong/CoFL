"""Coverage-aware point-field and raw world-frame temporal benchmark metrics.

These functions never construct observations from reference masks. Predictions must
already be independent world-coordinate vectors; no runtime memory is applied.
Call temporal_metrics separately for each uninterrupted same-goal route/case.
"""
from __future__ import annotations

import numpy as np


TEACHER_DIRECTION_EPS = .01
PREDICTION_DIRECTION_EPS = 1e-4


def _vectors(value, name):
    array = np.asarray(value, dtype=np.float64)
    if array.ndim != 2 or array.shape[1] != 2:
        raise ValueError(f'{name} must have shape [N,2]')
    return array


def _reference(target, valid):
    mask = np.isfinite(target).all(axis=1)
    if valid is not None:
        supplied = np.asarray(valid, dtype=bool)
        if supplied.shape != (len(target),):
            raise ValueError('reference_valid must have shape [N]')
        mask &= supplied
    return mask


def _angle(a, b):
    """Arguments must contain finite nonzero vectors selected by the caller."""
    aa = a / np.linalg.norm(a, axis=1)[:, None]
    bb = b / np.linalg.norm(b, axis=1)[:, None]
    # atan2 is well-conditioned near both zero and 180 degrees.
    cross = aa[:, 0]*bb[:, 1] - aa[:, 1]*bb[:, 0]
    return np.degrees(np.arctan2(np.abs(cross), np.sum(aa*bb, axis=1)))


def _ratio(numerator, denominator):
    return float(numerator/denominator) if denominator else None


def field_metrics(target, prediction, reference_valid=None):
    """Compare predictions with a reference, retaining missing-support counts.

    RMSE is sqrt(mean over both vector components of supported valid points)).
    Amplitude is sqrt(sum|prediction|^2 / sum|target|^2) on that same support.
    Direction coverage uses *all* valid reference directions as its denominator,
    so absent or near-zero predictions cannot obtain perfect coverage.
    Empty denominators and unmeasurable errors are None, never zero.
    """
    target = _vectors(target, 'target')
    prediction = _vectors(prediction, 'prediction')
    if target.shape != prediction.shape:
        raise ValueError('target and prediction shapes differ')
    reference = _reference(target, reference_valid)
    finite = reference & np.isfinite(prediction).all(axis=1)
    reference_direction = reference & (np.linalg.norm(target, axis=1) > TEACHER_DIRECTION_EPS)
    direction = reference_direction & finite & (np.linalg.norm(prediction, axis=1) > PREDICTION_DIRECTION_EPS)
    angles = _angle(target[direction], prediction[direction])
    nref, nfinite, ndirref, ndir = map(int, (reference.sum(), finite.sum(), reference_direction.sum(), direction.sum()))
    target_power = float(np.square(target[finite]).sum())
    rmse = float(np.sqrt(np.square(prediction[finite]-target[finite]).mean())) if nfinite else None
    mean = float(angles.mean()) if ndir else None
    p95 = float(np.percentile(angles, 95)) if ndir else None
    return dict(component_rmse=rmse, teacher_component_rmse=rmse,
                teacher_angle_mean_deg=mean, teacher_angle_p95_deg=p95,
                direction_mean_deg=mean, direction_p95_deg=p95,
                amplitude_rms_ratio=float(np.sqrt(np.square(prediction[finite]).sum()/target_power)) if target_power else None,
                vector_coverage=_ratio(nfinite, nref), direction_coverage=_ratio(ndir, ndirref),
                missing_count=nref-nfinite, reference_points=nref, finite_vector_points=nfinite,
                reference_direction_points=ndirref, valid_direction_points=ndir,
                direction_threshold_teacher=TEACHER_DIRECTION_EPS,
                direction_threshold_prediction=PREDICTION_DIRECTION_EPS)


def _frame(frame, key):
    target = _vectors(frame['target'], 'frame target')
    indices = np.asarray(frame['world_index'])
    if indices.shape != (len(target),) or (len(indices) and not np.issubdtype(indices.dtype, np.integer)):
        raise ValueError('world_index must be integer [N]')
    if not len(indices):
        indices = indices.astype(np.int64)
    if len(np.unique(indices)) != len(indices):
        raise ValueError('Repeated world_index within a frame')
    prediction = _vectors(frame['predictions'][key], 'frame prediction')
    if prediction.shape != target.shape:
        raise ValueError('Frame prediction and target shapes differ')
    return indices, target, prediction, _reference(target, frame.get('reference_valid'))


def temporal_metrics(frames, prediction_key, lags=(1, 2, 4)):
    """Compare raw world vectors at matching points within one continuous case.

    Coverage denominators include every common reference-valid world point,
    including those where this method has no finite prediction. Direction error
    requires reference direction norm>.01 in both frames and prediction norm
    >1e-4 in both frames. Zero predictions can have low vector RMSE but will
    consequently have zero direction coverage. Frame-pair counts are separate
    from point counts. This function performs no coordinate transform or memory.
    """
    frames = list(frames)
    for metadata in ('case_id', 'route_id', 'house_id', 'split'):
        values = [f[metadata] for f in frames if metadata in f]
        if values and (len(values) != len(frames) or any(v != values[0] for v in values)):
            raise ValueError(f'Sequence crosses or incompletely defines {metadata}')
    if any(not isinstance(lag, (int, np.integer)) or isinstance(lag, bool) or lag <= 0 for lag in lags):
        raise ValueError('lags must be positive integers')
    prepared = [_frame(frame, prediction_key) for frame in frames]
    result = {}
    for lag in lags:
        reference_count = finite_count = reference_direction_count = direction_count = 0
        possible_pairs = max(len(frames)-int(lag), 0)
        visible_pairs = supported_pairs = directional_pairs = 0
        squared_error = 0.
        angular = []
        for i in range(possible_pairs):
            ids0, target0, pred0, ref0 = prepared[i]
            ids1, target1, pred1, ref1 = prepared[i+lag]
            _, a, b = np.intersect1d(ids0, ids1, assume_unique=True, return_indices=True)
            ref = ref0[a] & ref1[b]
            finite = ref & np.isfinite(pred0[a]).all(axis=1) & np.isfinite(pred1[b]).all(axis=1)
            refdir = ref & (np.linalg.norm(target0[a], axis=1) > TEACHER_DIRECTION_EPS) & (np.linalg.norm(target1[b], axis=1) > TEACHER_DIRECTION_EPS)
            direction = refdir & finite & (np.linalg.norm(pred0[a], axis=1) > PREDICTION_DIRECTION_EPS) & (np.linalg.norm(pred1[b], axis=1) > PREDICTION_DIRECTION_EPS)
            reference_count += int(ref.sum()); finite_count += int(finite.sum())
            reference_direction_count += int(refdir.sum()); direction_count += int(direction.sum())
            visible_pairs += int(ref.any()); supported_pairs += int(finite.any()); directional_pairs += int(direction.any())
            squared_error += float(np.square(pred0[a][finite]-pred1[b][finite]).sum())
            if direction.any():angular.append(_angle(pred0[a][direction], pred1[b][direction]))
        angles = np.concatenate(angular) if angular else np.empty(0)
        rmse = float(np.sqrt(squared_error/(2*finite_count))) if finite_count else None
        mean = float(angles.mean()) if len(angles) else None
        p95 = float(np.percentile(angles, 95)) if len(angles) else None
        result[str(lag)] = dict(component_rmse=rmse, aligned_pair_rmse=rmse,
            direction_mean_deg=mean, direction_p95_deg=p95,
            aligned_pair_angle_mean_deg=mean, aligned_pair_angle_p95_deg=p95,
            vector_coverage=_ratio(finite_count, reference_count),
            direction_coverage=_ratio(direction_count, reference_direction_count),
            reference_common_points=reference_count, finite_common_points=finite_count,
            reference_direction_points=reference_direction_count, valid_direction_points=direction_count,
            missing_count=reference_count-finite_count, possible_frame_pairs=possible_pairs,
            reference_overlap_frame_pairs=visible_pairs, supported_frame_pairs=supported_pairs,
            directional_frame_pairs=directional_pairs, frame_pair_coverage=_ratio(supported_pairs, possible_pairs),
            scope='Raw world vectors at identical world_index; no runtime memory or zero imputation')
    return result
