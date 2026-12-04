"""Diagnostic projection of dual-streamline endpoint motion onto the current span."""

from collections import Counter
from dataclasses import asdict, dataclass

import numpy as np

from cofl.planning.endpoint_section_bridge import _inverse_many, _legal_bridge
from cofl.planning.forward_endpoint_flow import _span
from cofl.planning.transverse_endpoint_flow import (
    TransverseConfig, TransverseEndpointPlanner, _arc, _at_arc,
)
from cofl.simulation.amb import AmbState, wrap_angle


@dataclass(frozen=True)
class SpanFitConfig(TransverseConfig):
    shape_preview_periods: int = 3


@dataclass
class _Candidate:
    reference: np.ndarray
    unconstrained: np.ndarray
    executed: np.ndarray
    states: list[AmbState]
    velocity: np.ndarray
    jump: float | None
    progress: float
    shrink: float
    preview: tuple | None


def _at_span(tips, width):
    """Retain the midpoint and chord direction while adjusting both ends equally."""
    centers = tips.mean(axis=1)
    chord = tips[:, 1] - tips[:, 0]
    half = chord * (.5 * width / np.linalg.norm(chord, axis=1))[:, None]
    return np.stack((centers - half, centers + half), axis=1)


def _sample_pair(path, arcs, ratios, progress):
    return np.stack([_at_arc(path[:, arm], arcs[arm], progress * ratio)
                     for arm, ratio in enumerate(ratios)], axis=1)


def common_station_reference(path, axis):
    """Pair first forward crossings of identical goal-axis sections."""
    station = (path - path[0]) @ axis
    # A backwards branch does not define a forward reference on this pair.
    count = []
    for arm in range(2):
        turn = np.flatnonzero(np.diff(station[:, arm]) <= 1e-8)
        count.append(int(turn[0]+1) if len(turn) else len(path))
    horizon = min(station[count[arm]-1, arm] for arm in (0, 1))
    knots = np.concatenate([station[:count[arm], arm] for arm in (0, 1)])
    samples = np.unique(np.r_[0.,knots[knots < horizon],horizon])
    return np.stack([_at_arc(path[:count[arm], arm],station[:count[arm], arm],samples)
                     for arm in (0, 1)],axis=1)


class TransverseSpanFitPlanner(TransverseEndpointPlanner):
    """Use the first transverse reference's midpoint and yaw increments for hold."""

    def __init__(self, geometry, config=SpanFitConfig()):
        super().__init__(geometry, config)

    def _states(self, endpoints):
        centers, yaw, q = _inverse_many(self.geometry, endpoints)
        return [AmbState(*p, wrap_angle(angle), shape) for p, angle, shape in zip(centers, yaw, q)]

    def _blocked(self, states, observed):
        return observed is not None and any(
            observed.swept_lower_bounds(self.geometry, a, [b])[0] < self.config.clearance_m
            for a, b in zip(states, states[1:])
        )

    def _hold_forecast(self, candidate, observed, width):
        cfg = self.config
        record = dict(status="insufficient_preview", checked_periods=0.,
                      source="future sweep against observed surface hits")
        if observed is None:
            return record
        raw, projected = candidate.preview
        states = self._states(projected)
        for index in range(len(candidate.states), len(states)):
            if not _legal_bridge(self.geometry, projected[index - 1:index + 1], cfg.dt_s, cfg):
                return record
            record["checked_periods"] = index * cfg.dt_s / cfg.period_s
            if self._blocked(states[index - 1:index + 1], observed):
                remaining = (index - 1) * cfg.dt_s
                raw_shrink = max(0., width - float(_span(raw[index])))
                shrink_time = raw_shrink / cfg.search.span_rate_m_s
                record.update(status="hold_preview_blocked_wait_late" if
                              remaining < cfg.period_s + shrink_time else "hold_preview_blocked_can_wait",
                              time_to_block_s=remaining, raw_flow_contraction_at_block_m=raw_shrink)
                return record
        if record["checked_periods"] >= cfg.shape_preview_periods - 1e-6:
            record["status"] = "no_measured_block_in_preview"
        return record

    def _paired_references(self, path, requested, goal_axis):
        arcs = [_arc(path[:, arm]) for arm in range(2)]
        for ratios in ((1., 1.), (1., .85), (.85, 1.), (1., .7), (.7, 1.), (1., .5), (.5, 1.)):
            horizon = min(arcs[arm][-1] / ratio for arm, ratio in enumerate(ratios))
            sweep = np.linspace(0., min(horizon, 6 * max(requested, self.config.restart_stride_m)), 81)
            def sample(progress):
                return _sample_pair(path, arcs, ratios, progress)
            yield sweep, sample

    def _candidates(self, actual, path, requested, goal_axis):
        cfg = self.config
        width = float(_span(actual))
        steps = round(cfg.period_s / cfg.dt_s)
        hold, contract = [], []
        rejected = Counter()
        for sweep,sample in self._paired_references(path, requested, goal_axis):
            center_arc = _arc(sample(sweep).mean(axis=1))
            budget = min(requested, cfg.search.speed_m_s * cfg.period_s, center_arc[-1])
            for factor in (1., .95, .85, .70, .55, .4, .25):
                distance = budget * factor
                progress = np.arange(steps * cfg.shape_preview_periods + 1) * (distance / steps)
                progress = progress[progress <= center_arc[-1] + 1e-8]
                if len(progress) <= steps:
                    continue
                paired = sample(np.interp(progress,center_arc,sweep))
                raw = actual + (paired - path[0])
                if np.min(_span(raw)) <= 1e-8:
                    rejected["degenerate_transported_chord"] += 1
                    continue
                projected = _at_span(raw, width)
                forward = float((raw[steps].mean(axis=0) - actual.mean(axis=0)) @ goal_axis)
                if forward < .00025:
                    rejected["no_forward_progress"] += 1
                    continue
                reference = paired[:steps + 1]
                unconstrained = raw[:steps + 1]
                raw_width = _span(unconstrained)
                choices = [(hold, projected[:steps + 1], (raw, projected), 0.)]
                if np.max(raw_width) <= width + 1e-7 and raw_width[-1] < width - 1e-6:
                    choices.append((contract, unconstrained, None, width - float(raw_width.min())))
                for candidates, executed, preview, shrink in choices:
                    if not _legal_bridge(self.geometry, executed, cfg.dt_s, cfg):
                        rejected["inverse_or_rate"] += 1
                        continue
                    velocity = np.diff(executed, axis=0) / cfg.dt_s
                    jump = None if self.previous_velocity is None else float(
                        np.linalg.norm(velocity[0] - self.previous_velocity, axis=1).max())
                    candidates.append(_Candidate(reference, unconstrained, executed,
                                                 self._states(executed), velocity, jump,
                                                 forward, shrink, preview))
        return hold, contract, rejected

    def plan(self, state, field, observed=None, *, goal, feedback_speed=None, **_):
        cfg, geometry = self.config, self.geometry
        seed, selection = self.select_seed(state, goal, field)
        trace = dict(seed=selection)
        if seed is None:
            return dict(trace, status=selection["status"]), None
        path, stop = self._integrate(seed, field)
        trace.update(raw_endpoints_world=path.tolist(), raw_stop=stop,
                     injection_span_m=float(_span(seed)), capture_index=0,
                     capture_span_m=float(_span(seed)))
        if len(path) < 2:
            return dict(trace, status="insufficient_flow_support"), None
        requested, source = self._requested_stride(feedback_speed)
        trace.update(speed_reference_source=source, requested_distance_m=float(requested))
        actual = geometry.pair_from_state(state, 1)
        width = float(_span(actual))
        axis = np.asarray(goal) - state.xy
        axis /= np.linalg.norm(axis)
        hold, contract, rejected = self._candidates(actual, path, requested, axis)
        fastest_contract = max((c.progress for c in contract), default=0.)
        hold.sort(key=lambda c: -c.progress + .012 * (c.jump or 0.))
        contract.sort(key=lambda c: (c.progress < cfg.contraction_progress_fraction * fastest_contract,
                                      round(c.shrink, 4), -c.progress + .012 * (c.jump or 0.)))
        forecast = dict(status="no_kinematically_legal_hold")
        for projected, candidates in ((True, hold), (False, contract)):
            for candidate in candidates:
                if self._blocked(candidate.states, observed):
                    rejected["observed_connector_blocked"] += 1
                    if projected and forecast["status"] == "no_kinematically_legal_hold":
                        forecast = dict(status="no_measured_safe_hold_this_cycle")
                    continue
                if projected:
                    forecast = self._hold_forecast(candidate, observed, width)
                    if forecast["status"] == "hold_preview_blocked_wait_late":
                        rejected["measured_hold_late"] += 1
                        continue
                chosen = candidate.executed
                target = candidate.states[-1]
                correction = np.linalg.norm(chosen - candidate.unconstrained, axis=2)
                trace.update(status="proposed", decision="hold_projected" if projected else "contract",
                    search=dict(rejections=dict(rejected)), forecast=forecast,
                    shape_projection=dict(applied=projected, max_endpoint_correction_m=float(correction.max()),
                                          held_span_m=width if projected else None),
                    connected_state=asdict(target), execution_dt_s=cfg.dt_s,
                    execution_substeps=[asdict(s) for s in candidate.states[1:]],
                    bridge_preview_endpoints=chosen.tolist(), paired_reference_world=candidate.reference.tolist(),
                    unconstrained_endpoint_path_world=candidate.unconstrained.tolist(),
                    commanded_span_m=float(_span(chosen[-1])), actual_progress_delta_m=candidate.progress,
                    actual_endpoint_travel_m=np.linalg.norm(np.diff(chosen, axis=0), axis=2).sum(axis=0).tolist(),
                    endpoint_velocity_jump_m_s=candidate.jump,
                    connected_tip_velocity=candidate.velocity[-1].tolist(),
                    seed_endpoint_shift_m=None if self.previous_seed is None else float(
                        np.linalg.norm(seed - self.previous_seed, axis=1).max()),
                    endpoint_forward_offset_m=((chosen[1:, 1] - chosen[1:, 0]) @ axis).tolist())
                return trace, target
        return dict(trace, status="no_feasible_short_endpoint_motion", forecast=forecast,
                    search=dict(rejections=dict(rejected))), None
