"""Validation-only checkpoint ranking for raw world-frame consistency."""
import math


def world_consistency_score(metrics):
    houses = list(metrics.get('by_house', {}).values()) or [metrics]
    values = [h['aligned_pair_angle_mean_deg'] + h['aligned_pair_angle_p95_deg'] for h in houses]
    if not values or not all(math.isfinite(v) for v in values):
        return float('inf')
    return sum(values) / len(values)


def world_consistency_guard(metrics, baseline):
    def field_rmse(value):
        return value.get('heldout_field_rmse', value.get('sampled_teacher_field_rmse', float('inf')))

    quantities = [field_rmse(metrics), field_rmse(baseline),
                  metrics['aligned_pair_rmse'], baseline['aligned_pair_rmse']]
    return (all(math.isfinite(v) for v in quantities)
            and field_rmse(metrics) <= 1.25 * field_rmse(baseline)
            and metrics['aligned_pair_rmse'] <= 1.1 * baseline['aligned_pair_rmse']
            and metrics.get('pair_direction_coverage', 1.) >= .99)
