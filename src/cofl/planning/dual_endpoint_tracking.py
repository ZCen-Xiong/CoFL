"""First-transverse dual-endpoint selection with hold-first span tracking (2026-12-03 rule).

Each 0.2 s period:
  1. scan perpendiculars of the COG->goal line from the COG outward; the first one holding a pair
     spaced at the measured Arm2/4 outer span, both ends depth-supported, gives the seed pair
     (ties on that line: midpoint closest to the COG->goal line);
  2. integrate each seed independently through the same frozen F(x,y) with the CoFL-S normalized
     Euler rule (100 steps, base step 0.01, progress time scaling); each arm stops at the last
     supported point;
  3. transport the short reference displacement onto the measured Arm2/4 tips, pair by arc-length
     ratios, hold the current span when the measured surfaces allow it and contraction can still be
     done in time, otherwise take the least-contracting legal streamline reference;
  4. inverse-solve COG, yaw, q per 0.04 s sub-step; rates, coupling and measured sweeps must pass.

Every failure is attributed to the furthest stage reached: seed, integration support,
inverse (mechanism range), execution rate, or measured collision.
"""

from collections import Counter
from dataclasses import asdict, dataclass

import numpy as np

from cofl.planning.endpoint_section_bridge import _inverse_many
from cofl.planning.forward_endpoint_flow import _span
from cofl.planning.transverse_endpoint_flow import TransverseEndpointPlanner, _cone
from cofl.planning.transverse_span_fit import SpanFitConfig, TransverseSpanFitPlanner


@dataclass(frozen=True)
class DualTrackConfig(SpanFitConfig):
    measured_clearance_m: float = .02
    # 0: only the first qualifying perpendicular (main rule). >0: diagnostic variant that moves to
    # later qualifying perpendiculars when the first pair cannot be integrated.
    later_sections: int = 0
    # Variant only: a qualifying endpoint must also be this far from measured surface hits (the point
    # field's own 2 cm hard-clearance domain). 0 keeps the main rule (query support only).
    seed_measured_clearance_m: float = 0.
    # Executed stride may exceed the speed x 0.2 s reference estimate by this factor (still capped by
    # the 0.2 m/s COG limit); 1.0 is the literal rule, under which the kinematic proxy can never speed up.
    stride_growth: float = 1.25
    # Contraction candidates are ranked by a measured-surface preview of their own continued reference.
    contract_preview: bool = True
    # Hold only if the held span stays measured-safe over the distance needed to contract to the
    # mechanism minimum at the span-rate limit, plus one period.
    min_outer_span_m: float = .60
    max_preview_periods: int = 40


def bridge_violations(geometry, tips, dt, cfg):
    """Return the violated execution constraints of an endpoint bridge, split by kind."""
    xy, yaw, q = _inverse_many(geometry, tips)
    delta = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    dr = abs(np.diff(yaw)); dq = abs(np.diff(q))
    radius = geometry.e0_m + geometry.q_limit_m + max(geometry.rotor_radius_13_m, geometry.rotor_radius_24_m)
    s, eps = cfg.search, 1e-9
    out = []
    if np.max(abs(q)) > geometry.q_limit_m + eps:
        out.append("inverse_q_limit")
    if np.any(delta > s.speed_m_s * dt + eps):
        out.append("rate_cog_speed")
    if np.any(dr > s.yaw_rate_rad_s * dt + eps):
        out.append("rate_yaw")
    if np.any(2 * dq > s.span_rate_m_s * dt + eps):
        out.append("rate_span")
    if np.any(delta + dq + radius * dr > s.tip_speed_m_s * dt + eps):
        out.append("rate_tip_speed")
    return out


RATIOS = ((1., 1.), (1., .85), (.85, 1.), (1., .7), (.7, 1.), (1., .5), (.5, 1.))
STAGE_ORDER = ("integration_support", "no_forward_progress", "inverse", "rate", "collision_measured")


def _stage(reason):
    if reason.startswith("inverse"):
        return "inverse"
    if reason.startswith("rate"):
        return "rate"
    if reason in ("observed_connector_blocked", "measured_hold_late"):
        return "collision_measured"
    if reason in ("no_forward_progress", "degenerate_transported_chord"):
        return "no_forward_progress"
    return reason


class DualEndpointTrackingPlanner(TransverseSpanFitPlanner):
    def __init__(self, geometry, config=DualTrackConfig()):
        super().__init__(geometry, config)

    # ---------- seed selection ----------
    def qualifying_sections(self, state, goal, field):
        """Yield (pair, record) for each perpendicular with a qualifying pair, nearest first."""
        cfg, g = self.config, self.geometry
        if cfg.seed_method == "old_lattice":
            # Attribution control: the earlier forward lattice seeds, same integration and tracking.
            pair, record = TransverseEndpointPlanner.select_seed(self, state, goal, field)
            if pair is not None:
                yield pair, dict(record, section_index=-1, requested_width_m=float(g.outer_spans(state.q)[1]))
            return
        heading = g.camera_pose(state)["heading_rad"]
        to_goal = np.asarray(goal) - state.xy
        length = np.linalg.norm(to_goal)
        if length < 1e-9:
            return
        width = g.outer_spans(state.q)[1]
        axis = to_goal / length
        normal = np.array([-axis[1], axis[0]])
        actual = g.pair_from_state(state, 1)
        if (actual[1] - actual[0]) @ normal < 0:
            normal = -normal
        scan_end = min(length, cfg.sector_radius_m)
        stations = np.r_[np.arange(0, scan_end, cfg.section_step_m), scan_end]
        offsets = np.arange(cfg.offset_step_m, cfg.sector_radius_m, cfg.offset_step_m)
        offsets = np.r_[0., np.column_stack((-offsets, offsets)).ravel()]
        for index, station in enumerate(stations):
            centers = state.xy + station * axis + offsets[:, None] * normal
            pairs = centers[:, None, :] + np.array([-.5, .5])[None, :, None] * width * normal
            cone = _cone(pairs, state.xy, heading, cfg.sector_radius_m).all(axis=-1)
            if not cone.any():
                continue
            flat = pairs[cone].reshape(-1, 2)
            ok = np.isfinite(field(flat)).all(axis=1)
            observed = getattr(self, "_observed", None)
            if cfg.seed_measured_clearance_m > 0 and observed is not None:
                ok &= observed.point_clearance(flat) >= cfg.seed_measured_clearance_m
            supported = ok.reshape(-1, 2).all(axis=1)
            if supported.any():
                k = np.flatnonzero(cone)[np.flatnonzero(supported)[0]]
                pair = pairs[k]
                yield pair, dict(status="selected", section_index=index, distance_m=float(station),
                                 midpoint_offset_m=float(offsets[k]), width_m=float(_span(pair)),
                                 requested_width_m=float(width), points_world=pair.tolist(),
                                 endpoint_support=[True, True], qualifying_pairs_on_line=int(supported.sum()))

    # ---------- integration ----------
    def _arm_paths(self, seed, field):
        """Independent CoFL-S normalized Euler paths for both seeds, batched per step.

        Each arm stops on its own at the last supported point (no extrapolation past the
        depth-supported query domain)."""
        cfg = self.config
        progress = np.linspace(0., 1., cfg.num_steps)
        steps = cfg.policy_dt / ((1. - progress) + cfg.time_scale_bias * progress ** cfg.time_scale_power)
        paths = [[seed[0]], [seed[1]]]
        stops = [None, None]
        for step in steps:
            live = [arm for arm in range(2) if stops[arm] is None]
            if not live:
                break
            v = np.asarray(field(np.array([paths[arm][-1] for arm in live])))
            nxt = {}
            for row, arm in enumerate(live):
                if not np.isfinite(v[row]).all():
                    stops[arm] = "field_support_missing"
                elif np.linalg.norm(v[row]) <= 1e-8:
                    stops[arm] = "field_zero"
                else:
                    nxt[arm] = paths[arm][-1] + step * v[row]
            if nxt:
                ok = np.isfinite(field(np.array(list(nxt.values())))).all(axis=1)
                for good, (arm, point) in zip(ok, nxt.items()):
                    if good:
                        paths[arm].append(point)
                    else:
                        stops[arm] = "next_point_unsupported"
        return [(np.array(paths[arm]), stops[arm] or "normalized_horizon") for arm in range(2)]

    def _integrate(self, seed, field):
        if self.config.integration_method == "old_synchronous":
            # Attribution control: earlier synchronous speed-capped integration of both seeds.
            path, stop = TransverseEndpointPlanner._integrate(self, seed, field)
            self._arm_stops = dict(stops=[stop, stop], supported_steps=[len(path) - 1] * 2, common_steps=len(path) - 1,
                                   arc_m=[float(np.linalg.norm(np.diff(path[:, a], axis=0), axis=1).sum()) for a in (0, 1)])
            return path, stop
        arms = self._arm_paths(seed, field)
        n = min(len(a[0]) for a in arms)
        path = np.stack([a[0][:n] for a in arms], axis=1)
        self._arm_stops = dict(stops=[a[1] for a in arms], supported_steps=[len(a[0]) - 1 for a in arms],
                               arc_m=[float(np.linalg.norm(np.diff(a[0], axis=0), axis=1).sum()) for a in arms],
                               common_steps=n - 1)
        return path, "+".join(a[1] for a in arms)

    # ---------- execution helpers ----------
    def _blocked(self, states, observed):
        return observed is not None and any(
            observed.swept_lower_bounds(self.geometry, a, [b])[0] < self.config.measured_clearance_m
            for a, b in zip(states, states[1:]))

    def _candidates(self, actual, path, requested, goal_axis):
        # Same candidate grid as the span-fit tracker, with rate/inverse failures split by kind.
        cfg = self.config
        width = float(_span(actual))
        steps = round(cfg.period_s / cfg.dt_s)
        hold, contract = [], []
        rejected = Counter()
        from cofl.planning.transverse_span_fit import _Candidate, _at_span
        for ratio_rank, (sweep, sample) in enumerate(self._paired_references(path, requested, goal_axis)):
            ratio = RATIOS[ratio_rank]
            center_arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(sample(sweep).mean(axis=1), axis=0), axis=1))]
            cap = min(cfg.search.speed_m_s * cfg.period_s, center_arc[-1])
            distances = sorted({round(min(requested * f, cap), 6)
                                for f in (cfg.stride_growth, 1., .95, .85, .70, .55, .4, .25)}, reverse=True)
            for distance in distances:
                # Absolute preview distance, the same for every stride candidate of this period.
                nominal = min(max(requested, cfg.restart_stride_m), cfg.search.speed_m_s * cfg.period_s)
                lookahead = nominal + max(0., width - cfg.min_outer_span_m) / cfg.search.span_rate_m_s * (
                    nominal / cfg.period_s)
                # Executed prefix sampled at this candidate's stride, preview continued at the nominal stride
                # to a fixed distance (independent of the candidate stride).
                extra = max(0., lookahead - distance)
                periods = min(cfg.max_preview_periods, max(cfg.shape_preview_periods - 1, int(np.ceil(extra / nominal))))
                progress = np.r_[np.arange(steps + 1) * (distance / steps),
                                 distance + np.arange(1, steps * periods + 1) * (nominal / steps)]
                progress = progress[progress <= center_arc[-1] + 1e-8]
                if len(progress) <= steps:
                    rejected["integration_support_short_preview"] += 1
                    continue
                paired = sample(np.interp(progress, center_arc, sweep))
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
                    choices.append((contract, unconstrained, raw, width - float(raw_width.min())))
                elif np.max(raw_width) > width + 1e-7:
                    rejected["contract_reference_would_widen"] += 1
                for bucket, executed, preview, shrink in choices:
                    bad = bridge_violations(self.geometry, executed, cfg.dt_s, cfg)
                    if bad:
                        for reason in bad:
                            rejected[reason] += 1
                        continue
                    velocity = np.diff(executed, axis=0) / cfg.dt_s
                    jump = None if self.previous_velocity is None else float(
                        np.linalg.norm(velocity[0] - self.previous_velocity, axis=1).max())
                    candidate = _Candidate(reference, unconstrained, executed, self._states(executed),
                                           velocity, jump, forward, shrink, preview)
                    candidate.ratio, candidate.ratio_rank = ratio, ratio_rank
                    bucket.append(candidate)
        return hold, contract, rejected

    # ---------- one period ----------
    def _plan_from_seed(self, state, seed, selection, field, observed, goal, feedback_speed):
        cfg, geometry = self.config, self.geometry
        trace = dict(seed=selection)
        path, stop = self._integrate(seed, field)
        trace.update(raw_endpoints_world=path.tolist(), raw_stop=stop, arm_integration=self._arm_stops,
                     injection_span_m=float(_span(seed)), integration=dict(
                         method="CoFL-S normalized Euler", num_steps=cfg.num_steps, policy_dt=cfg.policy_dt,
                         time_scale_bias=cfg.time_scale_bias, time_scale_power=cfg.time_scale_power,
                         boundary="each arm stops at its last depth-supported point; no extrapolation"))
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
        # Equal arc-length pairing first (the natural synchronous reference); unequal ratios are fallbacks.
        hold.sort(key=lambda c: (c.ratio_rank, -c.progress + .012 * (c.jump or 0.)))
        horizon = 1e9
        if cfg.contract_preview and contract and observed is not None:
            # Rank cheaply first; evaluate previews in that order and stop at the first fully safe one
            # among the not-slow group (later ones cannot outrank it).
            contract.sort(key=lambda c: (c.progress < cfg.contraction_progress_fraction * fastest_contract,
                                         round(c.shrink, 4), c.ratio_rank, -c.progress))
            for c in contract:
                c.block_s = None
            for count, c in enumerate(contract):
                c.block_s = self._contract_block_time(c, observed)
                if c.block_s is None or count >= 24:
                    for rest in contract[count + 1:]:
                        rest.block_s = -1.   # not evaluated: ranked after evaluated ones
                    break
        else:
            for c in contract:
                c.block_s = None
        # Least contraction among references whose own continuation stays measured-safe over the preview;
        # if none does, the one that stays safe longest, then the larger contraction.
        contract.sort(key=lambda c: (c.block_s is not None,
                                     -(c.block_s if c.block_s is not None else horizon),
                                     c.progress < cfg.contraction_progress_fraction * fastest_contract,
                                     round(c.shrink, 4) if c.block_s is None else -round(c.shrink, 4),
                                     c.ratio_rank, -c.progress + .012 * (c.jump or 0.)))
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
                    if forecast["status"] == "hold_preview_blocked":
                        rejected["measured_hold_late"] += 1
                        continue
                    if forecast["status"] == "insufficient_preview" and \
                            forecast.get("checked_periods", 0.) < cfg.shape_preview_periods - 1e-6:
                        rejected["hold_preview_unverified"] += 1
                        continue
                chosen = candidate.executed
                target = candidate.states[-1]
                spans = _span(chosen)
                travel = np.linalg.norm(np.diff(chosen, axis=0), axis=2).sum(axis=0)
                trace.update(status="proposed", decision="hold_projected" if projected else "contract",
                    search=dict(rejections=dict(rejected)), forecast=forecast, arc_ratio=list(candidate.ratio),
                    shape_projection=dict(applied=projected, held_span_m=width if projected else None,
                        max_endpoint_correction_m=float(np.linalg.norm(chosen - candidate.unconstrained, axis=2).max())),
                    connected_state=asdict(target), execution_dt_s=cfg.dt_s,
                    execution_substeps=[asdict(s) for s in candidate.states[1:]],
                    bridge_preview_endpoints=chosen.tolist(), paired_reference_world=candidate.reference.tolist(),
                    unconstrained_endpoint_path_world=candidate.unconstrained.tolist(),
                    commanded_span_m=float(spans[-1]), actual_progress_delta_m=candidate.progress,
                    actual_endpoint_travel_m=travel.tolist(),
                    endpoint_travel_mismatch_m=float(abs(travel[1] - travel[0])),
                    endpoint_velocity_jump_m_s=candidate.jump,
                    contract_preview_block_s=getattr(candidate, "block_s", None), connected_tip_velocity=candidate.velocity[-1].tolist(),
                    seed_endpoint_shift_m=None if self.previous_seed is None else float(
                        np.linalg.norm(seed - self.previous_seed, axis=1).max()),
                    endpoint_forward_offset_m=((chosen[1:, 1] - chosen[1:, 0]) @ axis).tolist(),
                    segment_span_m=dict(start=float(spans[0]), max=float(spans.max()), min=float(spans.min()),
                                        end=float(spans[-1])))
                return trace, target
        return dict(trace, status="no_feasible_short_endpoint_motion", forecast=forecast,
                    search=dict(rejections=dict(rejected))), None

    def _preview_block_time(self, tips, first, observed):
        """Time (s) at which a continued reference first leaves the q range or fails a measured sweep.

        Checked per 0.2 s period after the executed prefix (the executed prefix itself is checked
        per 0.04 s sub-step); None means safe over the whole preview."""
        if observed is None:
            return None
        cfg = self.config
        steps = round(cfg.period_s / cfg.dt_s)
        states = self._states(tips)
        for index in range(first, len(states) - 1, steps):
            end = min(index + steps, len(states) - 1)
            # Future rates can be met by slowing down; only the mechanism range and measured surfaces block.
            if any(abs(s.q) > self.geometry.q_limit_m + 1e-9 for s in states[index:end + 1]) or \
                    self._blocked([states[index], states[end]], observed):
                return index * cfg.dt_s
        return None

    def _contract_block_time(self, candidate, observed):
        if candidate.preview is None:
            return None
        return self._preview_block_time(candidate.preview, len(candidate.states) - 1, observed)

    def _hold_forecast(self, candidate, observed, width):
        raw, projected = candidate.preview
        block = self._preview_block_time(projected, len(candidate.states) - 1, observed)
        preview_s = (len(projected) - 1) * self.config.dt_s
        if observed is None:
            return dict(status="insufficient_preview", checked_periods=0.)
        if block is None:
            return dict(status="no_measured_block_in_preview", checked_periods=preview_s / self.config.period_s,
                        preview_distance_m=float(np.linalg.norm(np.diff(projected.mean(axis=1), axis=0), axis=1).sum()))
        return dict(status="hold_preview_blocked", time_to_block_s=block, checked_periods=block / self.config.period_s,
                    raw_flow_contraction_at_block_m=float(width - _span(raw[round(block / self.config.dt_s)])))

    def plan(self, state, field, observed=None, *, goal, feedback_speed=None, **_):
        cfg = self.config
        self._observed = observed
        attempts, last = [], None
        for number, (seed, selection) in enumerate(self.qualifying_sections(state, goal, field)):
            if number > cfg.later_sections:
                break
            trace, target = self._plan_from_seed(state, seed, selection, field, observed, goal, feedback_speed)
            trace["failure_stage"] = None if target is not None else self._classify(trace)
            attempts.append(dict(section_index=selection["section_index"], distance_m=selection["distance_m"],
                                 status=trace["status"], failure_stage=trace["failure_stage"]))
            last = (trace, target)
            if target is not None:
                break
        if last is None:
            return dict(seed=dict(status="no_supported_transverse_seed"), status="no_supported_transverse_seed",
                        failure_stage="seed"), None
        trace, target = last
        trace["section_attempts"] = attempts
        trace["later_section_used"] = len(attempts) > 1 and target is not None
        return trace, target

    def select_seed(self, state, goal, field):
        for pair, record in self.qualifying_sections(state, goal, field):
            return pair, record
        return None, dict(status="no_supported_transverse_seed")

    def _classify(self, trace):
        status = trace.get("status")
        if status in ("no_supported_transverse_seed", "goal_coincident"):
            return "seed"
        if status == "insufficient_flow_support":
            return "integration_support"
        rejections = trace.get("search", {}).get("rejections", {})
        stages = Counter()
        for reason, count in rejections.items():
            stages[_stage(reason)] += count
        trace["failure_stage_counts"] = dict(stages)
        # Furthest stage any candidate reached is the binding failure.
        for stage in reversed(STAGE_ORDER):
            if stages.get(stage):
                return stage
        return "integration_support" if rejections.get("integration_support_short_preview") else "unclassified"


# ---------------------------------------------------------------------------------------------
# Variant (2026-12-03, developed after the first formal round): station-indexed span anticipation.
# The two CoFL-S curves are read as a width profile W(s) over goal-axis stations s. The measured
# Arm2/4 span is held while every narrowing ahead can still be reached at the span-rate limit, and
# otherwise reduced by the least amount that keeps it reachable. The COG pursues the curves' midline.
# ---------------------------------------------------------------------------------------------
from cofl.planning.transverse_span_fit import common_station_reference  # noqa: E402
from cofl.simulation.amb import wrap_angle  # noqa: E402


@dataclass(frozen=True)
class StationTrackConfig(DualTrackConfig):
    contraction_rate_fraction: float = .8
    pursuit_lookahead_m: float = .10
    terminal_sink_ignore_m: float = .35
    terminal_approach_m: float = .45
    preview_periods: int = 2
    # "lookahead": midline 0.10 m past the first curve station (original). "bottleneck" (contiguous study):
    # while the curves narrow ahead, pursue the midline at the narrowest station so the lateral shift starts
    # as soon as the narrowing is seen, like the contraction.
    pursuit_mode: str = "lookahead"


class StationTrackingPlanner(DualEndpointTrackingPlanner):
    def __init__(self, geometry, config=StationTrackConfig()):
        super().__init__(geometry, config)

    def _motion(self, actual, width, w_end, direction, dist, dang, periods=1, nominal=None):
        """Tips over `periods` periods: the first period's span change and yaw change continue; after the
        first period the stride is the nominal reference stride (fixed preview distance)."""
        cfg = self.config
        steps = round(cfg.period_s / cfg.dt_s)
        tau = np.arange(steps * periods + 1) / steps          # time in periods
        c0 = (actual[1] - actual[0]) / width
        ang = np.arctan2(c0[1], c0[0]) + np.minimum(tau, 1.) * dang
        span = np.maximum(np.minimum(width, cfg.min_outer_span_m) if w_end < width else width,
                          width + tau * (w_end - width))
        later = dist if nominal is None else nominal
        mids = actual.mean(axis=0) + (np.minimum(tau, 1.) * dist + np.maximum(tau - 1., 0.) * later)[:, None] * direction
        chord = np.stack((np.cos(ang), np.sin(ang)), axis=1)
        return np.stack((mids - .5 * span[:, None] * chord, mids + .5 * span[:, None] * chord), axis=1)

    def _preview_safe(self, c, observed):
        """Measured-surface sweep of the continued motion, checked per 0.2 s period."""
        if observed is None:
            return True
        steps = round(self.config.period_s / self.config.dt_s)
        states = self._states(c["preview"][::steps])
        return not self._blocked(states[1:], observed)

    def _propose(self, trace, candidates, observed, rejected, axis):
        cfg = self.config
        chosen = None
        fallback = None
        for c in candidates:
            states = self._states(c["tips"])
            if self._blocked(states, observed):
                rejected["observed_connector_blocked"] += 1
                continue
            if self._preview_safe(c, observed):
                chosen = (c, states, False)
                break
            rejected["measured_preview_blocked"] += 1
            if fallback is None or c.get("w_end", 0) < fallback[0].get("w_end", 0):
                fallback = (c, states, True)
        chosen = chosen or fallback
        if chosen is None:
            return dict(trace, status="no_feasible_short_endpoint_motion", search=dict(rejections=dict(rejected))), None
        c, states, risky = chosen
        tips = c["tips"]
        spans = _span(tips)
        travel = np.linalg.norm(np.diff(tips, axis=0), axis=2).sum(axis=0)
        velocity = np.diff(tips, axis=0) / cfg.dt_s
        jump = None if self.previous_velocity is None else float(
            np.linalg.norm(velocity[0] - self.previous_velocity, axis=1).max())
        trace.update(status="proposed", decision=c["decision"], search=dict(rejections=dict(rejected)),
                     preview_blocked=risky, connected_state=asdict(states[-1]),
                     execution_dt_s=cfg.dt_s, execution_substeps=[asdict(s) for s in states[1:]],
                     bridge_preview_endpoints=tips.tolist(), paired_reference_world=c.get("reference", tips).tolist(),
                     commanded_span_m=float(spans[-1]), actual_progress_delta_m=float(c["progress"]),
                     actual_endpoint_travel_m=travel.tolist(), endpoint_travel_mismatch_m=float(abs(travel[1] - travel[0])),
                     endpoint_velocity_jump_m_s=jump, connected_tip_velocity=velocity[-1].tolist(),
                     endpoint_forward_offset_m=((tips[1:, 1] - tips[1:, 0]) @ axis).tolist(),
                     segment_span_m=dict(start=float(spans[0]), max=float(spans.max()), min=float(spans.min()),
                                         end=float(spans[-1])),
                     station_profile=c.get("profile"))
        return trace, states[-1]

    def _strides(self, requested):
        cfg = self.config
        cap = cfg.search.speed_m_s * cfg.period_s
        return sorted({round(min(requested * f, cap), 6) for f in (cfg.stride_growth, 1., .85, .7, .55, .4, .25)},
                      reverse=True)

    def _candidate(self, actual, width, w_end, direction, dist, dang, axis, decision, extra=None, nominal=.04):
        cfg = self.config
        tips = self._motion(actual, width, w_end, direction, dist, dang)
        # Fixed preview distance: the stride plus the travel needed to contract to the mechanism minimum.
        lookahead = nominal + max(0., width - cfg.min_outer_span_m) / cfg.search.span_rate_m_s * (nominal / cfg.period_s)
        periods = int(min(15, max(1 + cfg.preview_periods, 1 + np.ceil(max(0., lookahead - dist) / nominal))))
        preview = self._motion(actual, width, w_end, direction, dist, dang, periods=periods, nominal=nominal)
        return dict(tips=tips, preview=preview, decision=decision, w_end=float(w_end),
                    progress=float((tips[-1].mean(axis=0) - actual.mean(axis=0)) @ axis), **(extra or {}))

    def terminal(self, state, goal, observed, feedback_speed):
        cfg, g = self.config, self.geometry
        actual = g.pair_from_state(state, 1)
        width = float(_span(actual))
        delta = np.asarray(goal) - state.xy
        distance = float(np.linalg.norm(delta))
        axis = delta / distance
        requested, source = self._requested_stride(feedback_speed)
        rejected = Counter()
        candidates = []
        for dist in self._strides(requested):
            dist = min(dist, distance)
            c = self._candidate(actual, width, width, axis, dist, 0., axis, "terminal_hold_approach",
                                nominal=max(dist, 1e-3))
            bad = bridge_violations(g, c["tips"], cfg.dt_s, cfg)
            if bad:
                rejected.update(bad)
                continue
            candidates.append(c)
        trace = dict(seed=dict(status="terminal_approach", goal_distance_m=distance), speed_reference_source=source,
                     requested_distance_m=float(requested))
        trace, target = self._propose(trace, candidates, observed, rejected, axis)
        trace["failure_stage"] = None if target is not None else "collision_measured" if rejected else "rate"
        return trace, target

    def plan(self, state, field, observed=None, *, goal, feedback_speed=None, **kwargs):
        trace, target = super().plan(state, field, observed, goal=goal, feedback_speed=feedback_speed, **kwargs)
        if target is None and trace.get("failure_stage") == "seed" and \
                np.linalg.norm(np.asarray(goal) - state.xy) <= self.config.terminal_approach_m:
            terminal, target = self.terminal(state, goal, observed, feedback_speed)
            terminal["first_section"] = trace
            return terminal, target
        return trace, target

    def _station_reference(self, path, axis):
        # Hook (chord-flow study 2026-12-04): subclasses may truncate the station-paired reference.
        return common_station_reference(path, axis)

    def _plan_from_seed(self, state, seed, selection, field, observed, goal, feedback_speed):
        cfg, g = self.config, self.geometry
        trace = dict(seed=selection)
        path, stop = self._integrate(seed, field)
        trace.update(raw_endpoints_world=path.tolist(), raw_stop=stop, arm_integration=self._arm_stops,
                     injection_span_m=float(_span(seed)), integration=dict(
                         method="CoFL-S normalized Euler", num_steps=cfg.num_steps, policy_dt=cfg.policy_dt,
                         time_scale_bias=cfg.time_scale_bias, time_scale_power=cfg.time_scale_power,
                         boundary="each arm stops at its last depth-supported point; no extrapolation"))
        if len(path) < 2:
            return dict(trace, status="insufficient_flow_support"), None
        delta = np.asarray(goal) - state.xy
        goal_distance = float(np.linalg.norm(delta))
        axis = delta / goal_distance
        ref = self._station_reference(path, axis)
        if len(ref) < 2:
            return dict(trace, status="insufficient_flow_support", station_pairs=len(ref)), None
        stations = (ref.mean(axis=1) - state.xy) @ axis
        widths = _span(ref)
        mids = ref.mean(axis=1)
        actual = g.pair_from_state(state, 1)
        width = float(_span(actual))
        requested, source = self._requested_stride(feedback_speed)
        trace.update(speed_reference_source=source, requested_distance_m=float(requested))
        target_station = min(stations[0] + cfg.pursuit_lookahead_m, stations[-1])
        if cfg.pursuit_mode == "bottleneck":
            relevant_ahead = (stations <= goal_distance - cfg.terminal_sink_ignore_m) & (stations > 0.)
            if relevant_ahead.any():
                narrowest = np.flatnonzero(relevant_ahead)[np.argmin(widths[relevant_ahead])]
                if widths[narrowest] < width - 1e-3 and stations[narrowest] > target_station:
                    target_station = float(stations[narrowest])
        pursuit = np.array([np.interp(target_station, stations, mids[:, k]) for k in (0, 1)])
        direction = pursuit - state.xy
        if np.linalg.norm(direction) < 1e-6:
            return dict(trace, status="no_feasible_short_endpoint_motion", failure_stage="no_forward_progress"), None
        direction /= np.linalg.norm(direction)
        c0 = (actual[1] - actual[0]) / width
        perp = np.array([-direction[1], direction[0]])
        if perp @ c0 < 0:
            perp = -perp
        dang_full = wrap_angle(np.arctan2(perp[1], perp[0]) - np.arctan2(c0[1], c0[0]))
        rate = cfg.search.span_rate_m_s * cfg.contraction_rate_fraction
        relevant = stations <= goal_distance - cfg.terminal_sink_ignore_m
        rejected = Counter()
        candidates = []
        for dist in self._strides(requested):
            s_end = dist * float(direction @ axis)
            ahead = relevant & (stations > s_end)
            speed = max(dist / cfg.period_s, 1e-3)
            allowed = widths[ahead] + rate * (stations[ahead] - s_end) / speed
            w_target = min(width, float(allowed.min())) if ahead.any() else width
            below_minimum = w_target < cfg.min_outer_span_m - 1e-9
            if below_minimum and getattr(cfg, "clamp_to_min_span", False):
                # Two point streamlines can converge below the mechanism minimum without the opening being
                # that narrow; contract to the minimum, keep moving and reselect next period. Measured
                # safety and the truth veto still decide whether the motion is allowed.
                w_target = cfg.min_outer_span_m
            elif below_minimum:
                rejected["inverse_q_limit"] += 1
                continue
            step = cfg.search.span_rate_m_s * cfg.period_s * .999
            cap = max(w_target, width - step)
            options = sorted({round(w, 6) for w in [cap] + [width - f * step for f in (.25, .5, .75, 1.)]
                              if w <= cap + 1e-9 and w >= cfg.min_outer_span_m - 1e-9}, reverse=True)
            nominal = min(max(requested, cfg.restart_stride_m), cfg.search.speed_m_s * cfg.period_s)
            for w_end, fraction in [(w, f) for w in options for f in (1., .5, 0.)]:
                decision = "hold_station" if w_end >= width - 1e-9 else "contract_station"
                dang = float(np.clip(dang_full * fraction, -cfg.search.yaw_rate_rad_s * cfg.period_s * .95,
                                     cfg.search.yaw_rate_rad_s * cfg.period_s * .95))
                c = self._candidate(actual, width, w_end, direction, dist, dang, axis, decision, dict(
                    profile=dict(first_station_m=float(stations[0]), last_station_m=float(stations[-1]),
                                 min_ahead_width_m=float(widths[ahead].min()) if ahead.any() else None,
                                 station_span_cap_m=float(w_target), pursuit_point=pursuit.tolist())), nominal)
                bad = bridge_violations(g, c["tips"], cfg.dt_s, cfg)
                if bad:
                    rejected.update(bad)
                    continue
                if c["progress"] < .00025:
                    rejected["no_forward_progress"] += 1
                    continue
                candidates.append(c)
        # Least contraction first, then most progress, then full chord alignment.
        candidates.sort(key=lambda c: (-round(c["w_end"], 4), -c["progress"]))
        return self._propose(trace, candidates, observed, rejected, axis)


def _accept(self, trace):
    self.previous_velocity = np.asarray(trace["connected_tip_velocity"])
    points = trace.get("seed", {}).get("points_world")
    self.previous_seed = None if points is None else np.asarray(points)


StationTrackingPlanner.accept = _accept


# ---------------------------------------------------------------------------------------------
# Variant (2026-12-03 15:00 JST, user design): twin-goal endpoint fields.
#   1. Each 0.2 s period, from the current COG draw the COG->goal line; at the goal, along the
#      perpendicular of that line, offset +/- twin_offset_m (0.4 m) to get one tracking goal per
#      Arm2/4 tip (ordered so the -normal goal belongs to the tip on the -normal side).
#   2. Query the same frozen network twice (numeric goal g_left, g_right).
#   3. Scan perpendiculars of the COG->goal line; the farthest one holding a pair spaced at
#      twin_seed_width_m (0.8 m, fixed), each end supported in its own goal's field, gives the seed
#      (ties on that line: midpoint closest to the COG->goal line).
#   4. Each seed end is integrated with CoFL-S normalized Euler in its own goal's field.
#   5. The two curves are only a reference: displacements are transported onto the measured tips and
#      tracked at the measured span with the unchanged hold-first / least-contraction tracker.
# ---------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class TwinGoalConfig(DualTrackConfig):
    twin_offset_m: float = .40
    twin_seed_width_m: float = .80
    # "nearest" (user decision 15:30): the first perpendicular holding an 80 cm pair. "farthest" is the
    # 15:00 rule, kept for record: with the goal in view it selects the twin goals themselves (zero flow).
    twin_scan: str = "nearest"
    # >0 (user decision 16:15): each seed end must also be supported at 8 points on a circle of this radius,
    # so the first qualifying perpendicular no longer puts an end exactly on the cone edge or an occlusion
    # boundary (where its first CoFL-S step leaves the supported domain). 0 reproduces twin_station(_clamp).
    seed_support_margin_m: float = 0.


def twin_goals(state, goal, actual_tips):
    """Goals for (tip 0, tip 1) offset along the perpendicular of the COG->goal line at the goal."""
    to_goal = np.asarray(goal, float) - state.xy
    length = np.linalg.norm(to_goal)
    if length < 1e-9:
        return None, None, None
    axis = to_goal / length
    normal = np.array([-axis[1], axis[0]])
    if (actual_tips[1] - actual_tips[0]) @ normal < 0:
        normal = -normal
    return axis, normal, length


class TwinGoalTrackingPlanner(DualEndpointTrackingPlanner):
    """``field`` passed to :meth:`plan` is goal-conditioned: ``field(goal_xy) -> sampler``."""

    def __init__(self, geometry, config=TwinGoalConfig()):
        super().__init__(geometry, config)

    def qualifying_sections(self, state, goal, field):
        cfg, g = self.config, self.geometry
        actual = g.pair_from_state(state, 1)
        axis, normal, length = twin_goals(state, goal, actual)
        if axis is None:
            return
        f0, f1 = self._fields
        heading = g.camera_pose(state)["heading_rad"]
        width = cfg.twin_seed_width_m
        scan_end = min(length, cfg.sector_radius_m)
        stations = np.r_[np.arange(0, scan_end, cfg.section_step_m), scan_end]
        offsets = np.arange(cfg.offset_step_m, cfg.sector_radius_m, cfg.offset_step_m)
        offsets = np.r_[0., np.column_stack((-offsets, offsets)).ravel()]
        # Farthest qualifying perpendicular first; nearer ones only for the later_sections diagnostic.
        order = range(len(stations) - 1, -1, -1) if cfg.twin_scan == "farthest" else range(len(stations))
        for index in order:
            station = stations[index]
            centers = state.xy + station * axis + offsets[:, None] * normal
            pairs = centers[:, None, :] + np.array([-.5, .5])[None, :, None] * width * normal
            cone = _cone(pairs, state.xy, heading, cfg.sector_radius_m).all(axis=-1)
            if not cone.any():
                continue
            inside = pairs[cone]
            ok = np.isfinite(f0(inside[:, 0])).all(axis=1) & np.isfinite(f1(inside[:, 1])).all(axis=1)
            if cfg.seed_support_margin_m > 0 and ok.any():
                angles = np.arange(8) * np.pi / 4
                ring = cfg.seed_support_margin_m * np.stack((np.cos(angles), np.sin(angles)), axis=1)
                rows = np.flatnonzero(ok)
                for arm, f in ((0, f0), (1, f1)):
                    around = (inside[rows, arm][:, None, :] + ring[None]).reshape(-1, 2)
                    good = np.isfinite(f(around)).all(axis=1).reshape(len(rows), -1).all(axis=1)
                    ok[rows[~good]] = False
                    rows = rows[good]
                    if not len(rows):
                        break
            observed = getattr(self, "_observed", None)
            if cfg.seed_measured_clearance_m > 0 and observed is not None:
                ok &= (observed.point_clearance(inside.reshape(-1, 2)) >= cfg.seed_measured_clearance_m
                       ).reshape(-1, 2).all(axis=1)
            if ok.any():
                k = np.flatnonzero(cone)[np.flatnonzero(ok)[0]]
                pair = pairs[k]
                yield pair, dict(status="selected", section_index=int(index), distance_m=float(station),
                                 midpoint_offset_m=float(offsets[k]), width_m=float(_span(pair)),
                                 requested_width_m=float(width),
                                 measured_span_m=float(g.outer_spans(state.q)[1]), points_world=pair.tolist(),
                                 endpoint_support=[True, True], qualifying_pairs_on_line=int(ok.sum()),
                                 scan=cfg.twin_scan, twin_goals_world=self._goals.tolist())

    def _arm_paths(self, seed, field):
        cfg = self.config
        progress = np.linspace(0., 1., cfg.num_steps)
        steps = cfg.policy_dt / ((1. - progress) + cfg.time_scale_bias * progress ** cfg.time_scale_power)
        out = []
        for arm, f in enumerate(self._fields):
            path, stop = [np.asarray(seed[arm], float)], None
            for step in steps:
                v = np.asarray(f(path[-1][None]))[0]
                if not np.isfinite(v).all():
                    stop = "field_support_missing"; break
                if np.linalg.norm(v) <= 1e-8:
                    stop = "field_zero"; break
                point = path[-1] + step * v
                if not np.isfinite(f(point[None])).all():
                    stop = "next_point_unsupported"; break
                path.append(point)
            out.append((np.array(path), stop or "normalized_horizon"))
        return out

    def plan(self, state, field, observed=None, *, goal, feedback_speed=None, **kwargs):
        actual = self.geometry.pair_from_state(state, 1)
        axis, normal, length = twin_goals(state, goal, actual)
        if axis is None:
            return dict(seed=dict(status="goal_coincident"), status="goal_coincident", failure_stage="seed"), None
        goal = np.asarray(goal, float)
        self._goals = np.array([goal - self.config.twin_offset_m * normal, goal + self.config.twin_offset_m * normal])
        self._fields = (field(self._goals[0]), field(self._goals[1]))
        trace, target = super().plan(state, self._fields[0], observed, goal=goal, feedback_speed=feedback_speed)
        trace["twin_goals_world"] = self._goals.tolist()
        return trace, target


# Twin-goal fields + nearest 80 cm perpendicular + station-indexed contraction (user decision 15:30 JST).
# The two curves give a width profile W(s) over COG->goal stations; the measured span is held while every
# narrowing ahead can still be reached at the span-rate limit, otherwise reduced by the least amount.
@dataclass(frozen=True)
class TwinStationConfig(TwinGoalConfig, StationTrackConfig):
    # Twin curves end 80 cm apart at the goals and do not converge, so no goal-sink stations are ignored.
    terminal_sink_ignore_m: float = 0.
    # 0: contract toward the narrowest twin-curve width ahead as soon as it is seen ("find 80, then contract").
    # The 80 cm pair sits >= 0.4 m ahead in the 90-degree view, so a narrowing leaves the curves when the
    # COG is ~0.4 m from it; just-in-time contraction (0.8, station variant) then never sees it in time.
    contraction_rate_fraction: float = 0.
    # False reproduces the 15:14 dev run (stop when the curves ask for < 60 cm).
    clamp_to_min_span: bool = False


class TwinStationPlanner(TwinGoalTrackingPlanner, StationTrackingPlanner):
    def __init__(self, geometry, config=TwinStationConfig()):
        DualEndpointTrackingPlanner.__init__(self, geometry, config)


# ---------------------------------------------------------------------------------------------
# Variant (user design, 2026-12-03 16:40 JST): history-frame tip seeding.
# The Arm2/4 tips lie ~90 deg off the camera axis and are never in the current query cone. Each
# period, the frozen network is also evaluated on the last ``history_frames`` single RGB-D frames
# (each with its own pose, same twin goals); the trained cross-frame consistency is what makes
# those world-frame fields comparable. Each arm is seeded at the supported point nearest to its
# measured tip (within ``tip_seed_radius_m``) in the union of current and history support, and
# integrated with CoFL-S through that union (current frame first, then the most recent history
# frame supporting the point) into the current view. The tips then track the two curves with the
# station-indexed tracker. Without such a seed (e.g. no history yet) the period falls back to the
# current-frame 80 cm perpendicular scan of twin_station_clamp, recorded as such.
# ---------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class TwinHistoryConfig(TwinStationConfig):
    clamp_to_min_span: bool = True
    history_frames: int = 10
    tip_seed_radius_m: float = .10
    seed_ring_step_m: float = .01
    # Start-up history (user decision 17:05): before the first period, render this many frames at poses
    # behind the start along the goal->COG direction, preroll_step_m apart (0.2 m/s x 0.2 s), same yaw and
    # q, stopping at the first pose whose truth full-body clearance is < 2 cm. Only the field history uses
    # them; the measured safety map does not. 0 = no start-up history.
    preroll_frames: int = 0
    preroll_step_m: float = .04


def union_sampler(samplers):
    """First finite answer among samplers (current frame first), plus which source answered."""
    def sample(points, sources=None):
        points = np.atleast_2d(points)
        out = np.full((len(points), 2), np.nan)
        source = np.full(len(points), -1)
        for k, f in enumerate(samplers):
            todo = source < 0
            if not todo.any():
                break
            v = np.asarray(f(points[todo]))
            good = np.isfinite(v).all(axis=1)
            idx = np.flatnonzero(todo)[good]
            out[idx] = v[good]
            source[idx] = k
        if sources is not None:
            sources.append(source)
        return out
    return sample


class TwinHistoryPlanner(TwinStationPlanner):
    """``field(goal)`` gives the current-frame sampler; ``history(goal)`` the history samplers, newest first."""

    def __init__(self, geometry, config=TwinHistoryConfig()):
        super().__init__(geometry, config)

    def _tip_seed(self, tip, sampler):
        cfg = self.config
        radii = np.arange(0., cfg.tip_seed_radius_m + 1e-9, cfg.seed_ring_step_m)
        for r in radii:
            n = 1 if r == 0 else max(8, int(np.ceil(2 * np.pi * r / cfg.seed_ring_step_m)))
            ang = np.arange(n) * 2 * np.pi / n
            pts = tip + r * np.stack((np.cos(ang), np.sin(ang)), axis=1)
            sources = []
            ok = np.isfinite(sampler(pts, sources)).all(axis=1)
            if ok.any():
                k = np.flatnonzero(ok)[0]
                return pts[k], float(r), int(sources[0][k])
        return None, None, None

    def qualifying_sections(self, state, goal, field):
        g = self.geometry
        tips = g.pair_from_state(state, 1)
        seeds = [self._tip_seed(tips[arm], self._fields[arm]) for arm in (0, 1)]
        if all(s[0] is not None for s in seeds):
            pair = np.array([s[0] for s in seeds])
            axis = np.asarray(goal, float) - state.xy
            axis /= np.linalg.norm(axis)
            normal = np.array([-axis[1], axis[0]])
            yield pair, dict(status="selected", scheme="history_tip", section_index=-1,
                             distance_m=float((pair.mean(axis=0) - state.xy) @ axis),
                             midpoint_offset_m=float((pair.mean(axis=0) - state.xy) @ normal),
                             width_m=float(_span(pair)), requested_width_m=float(g.outer_spans(state.q)[1]),
                             points_world=pair.tolist(), endpoint_support=[True, True],
                             tip_seed_distance_m=[s[1] for s in seeds],
                             tip_seed_source_frame=[s[2] for s in seeds],   # 0 current, k = k-th newest history
                             history_frames_available=self._history_count,
                             twin_goals_world=self._goals.tolist())
            return
        # Fallback: the current-frame-only 80 cm perpendicular scan.
        union = self._fields
        self._fields = self._current_fields
        try:
            for pair, record in super().qualifying_sections(state, goal, field):
                yield pair, dict(record, scheme="fallback_current_perpendicular",
                                 tip_seed_distance_m=[s[1] for s in seeds], history_frames_available=self._history_count)
        finally:
            self._fields = union

    def _arm_paths(self, seed, field):
        out = super()._arm_paths(seed, field)
        # Record which frame supported each integrated point (diagnostic only).
        self._path_sources = []
        for arm, (path, _) in enumerate(out):
            sources = []
            self._union[arm](path, sources)
            self._path_sources.append(np.bincount(sources[0] + 1, minlength=2 + self._history_count).tolist())
        return out

    def plan(self, state, field, observed=None, *, goal, feedback_speed=None, history=None, **kwargs):
        actual = self.geometry.pair_from_state(state, 1)
        axis, normal, length = twin_goals(state, goal, actual)
        if axis is None:
            return dict(seed=dict(status="goal_coincident"), status="goal_coincident", failure_stage="seed"), None
        goal = np.asarray(goal, float)
        self._goals = np.array([goal - self.config.twin_offset_m * normal, goal + self.config.twin_offset_m * normal])
        current = [field(g) for g in self._goals]
        past = [history(g) if history is not None else [] for g in self._goals]
        self._history_count = len(past[0])
        self._current_fields = tuple(current)
        self._union = tuple(union_sampler([c] + list(h)) for c, h in zip(current, past))
        self._fields = self._union
        self._path_sources = None
        trace, target = StationTrackingPlanner.plan(self, state, self._fields[0], observed, goal=goal,
                                                    feedback_speed=feedback_speed)
        trace["twin_goals_world"] = self._goals.tolist()
        trace["history_frames_used"] = self._history_count
        if self._path_sources is not None:
            trace["integration_point_sources"] = self._path_sources   # counts: [-1 unsupported, current, h1, h2, ...]
        return trace, target
