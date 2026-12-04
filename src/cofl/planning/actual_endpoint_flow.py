"""Integrate real, ordered AMB extremities without searching body poses."""

from dataclasses import asdict

import numpy as np

from cofl.planning.endpoint_flow import EndpointFlowConfig
from cofl.simulation.amb import wrap_angle


def integrate_period(geometry, state, pair, field, config=EndpointFlowConfig()):
    """Return a trace and a full-period trajectory, or a trace and no action.

    Both endpoint velocities use one time scale. Each numerical substep is
    inverted before the next query and retains the same endpoint identities.
    Obstacle checks belong to the executor and cannot influence pair choice.
    """
    points = geometry.pair_from_state(state, pair)
    states = [state]
    samples = []
    trace = dict(pair=pair, arms=[3, 1] if pair == 0 else [4, 2],
                 initial_endpoints_world=points.tolist(), samples=samples)
    dt = config.integration_dt_s
    radius = geometry.e0_m + geometry.q_limit_m + max(
        geometry.rotor_radius_13_m, geometry.rotor_radius_24_m)
    for _ in range(round(config.period_s / dt)):
        vector = np.asarray(field(points), dtype=float)
        if vector.shape != (2, 2):
            raise ValueError("Field must return one XY vector per query")
        valid = np.isfinite(vector).all(axis=1)
        sample = dict(endpoints_world=points.tolist(),
                      field_world=[v.tolist() if ok else None for v, ok in zip(vector, valid)])
        samples.append(sample)
        if not valid.all():
            return dict(trace, status="field_support_missing"), None
        endpoint_speed = np.linalg.norm(vector, axis=1).max()
        if endpoint_speed < 1e-8:
            return dict(trace, status="field_zero"), None
        com_speed = np.linalg.norm(vector.mean(axis=0))
        scale = min(config.speed_m_s / max(com_speed, 1e-12),
                    config.max_endpoint_speed_m_s / endpoint_speed)
        for _ in range(12):
            next_points = points + dt * scale * vector
            try:
                target = geometry.state_from_pair(next_points, pair=pair, previous_yaw=state.yaw)
            except ValueError:
                # Reducing a step can approach a travel limit without clipping q.
                failure = "mechanism_travel_limit"
            else:
                travel = np.linalg.norm(target.xy - state.xy)
                yaw = abs(wrap_angle(target.yaw - state.yaw))
                q = abs(target.q - state.q)
                material_travel = travel + q + radius * yaw
                if (travel <= dt * config.speed_m_s + 1e-10
                        and yaw <= dt * config.max_yaw_rate_rad_s + 1e-10
                        and 2 * q <= dt * config.max_width_rate_m_s + 1e-10
                        and material_travel <= dt * config.max_endpoint_speed_m_s + 1e-10):
                    break
                failure = "rate_limit"
            scale *= .5
        else:
            return dict(trace, status=failure), None
        error = np.linalg.norm(geometry.pair_from_state(target, pair) - next_points, axis=1).max()
        if error > 1e-8:
            return dict(trace, status="ordered_inverse_mismatch"), None
        sample.update(scale=scale, next_endpoints_world=next_points.tolist(),
                      inverse_state=asdict(target), inverse_error_m=float(error))
        points, state = next_points, target
        states.append(state)
    return dict(trace, status="ok"), states
