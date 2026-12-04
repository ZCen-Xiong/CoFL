"""Contiguous forward section search for dual-endpoint tracking (user rule, 2026-12-03 23:00 JST).

Each 0.2 s period:
  1. query support = current frame U last N history frames (field: current first, then newest history);
  2. starting at the section of the measured Arm2/4 tips, step 1 cm along the COG->goal line; on each
     perpendicular look for a pair spaced at the measured span W with both ends supported; among the
     qualifying pairs take the one whose midpoint is closest to the previous section's midpoint;
  3. the search must be contiguous: the first perpendicular without a qualifying pair ends it, and the last
     qualifying perpendicular is the integration start (a narrowing ahead blocks the search, so it never
     jumps past an opening into the wide space behind it);
  4. integrate both ends from there with CoFL-S normalized Euler (twin goals or a single goal);
  5. track with the station tracker: the body keeps its span until the integrated curves narrow, then
     contracts at the rate limit (to at least the 60 cm mechanism minimum, then keeps moving).

Implementation choices (named, recorded in every trace):
  * ``max_midpoint_shift_per_step_m``: the midpoint may move at most this much between consecutive 1 cm
    perpendiculars, so the chain of sections stays connected (cannot jump across an obstacle).
  * If the tips' own section is unsupported, the chain starts at the first qualifying perpendicular ahead
    whose midpoint is within ``start_search_offset_m`` of the tips' midpoint (recorded as start_gap_m).
  * Near the goal (<= terminal_approach_m) a failed period falls back to the straight hold-span approach.
  * ``integration_backoff``: the chain's last section is by construction where the pair only just fits, so
    its ends sit on the support boundary; the integration start walks back along the chain (2 cm steps, at
    most ``max_backoff_m``) to the first section whose two ends both integrate >= ``min_integration_steps``.
  * ``chain_hold_approach``: when the chain reaches the goal section, nothing ahead is narrower than the
    current span in view, so the body keeps its span and pursues the chain midline (no integration).
  * ``scan_axis="cog_streamline"`` (named variant, dev evidence 23:30 JST): the scan line is not the straight
    COG->goal line but the direction from the COG to the end of the COG's own CoFL-S streamline in the
    single-goal field (current frame U history). On routes whose straight goal line runs into furniture or a
    wall corner, the network field routes around it; the section chain, curve pairing and pursuit then follow
    that direction. The twin goals stay at the user goal. Within terminal_approach_m of the goal, or when the
    streamline is shorter than ``scan_axis_min_m``, the straight goal line is used.
"""

from collections import Counter
from dataclasses import asdict
from dataclasses import dataclass

import numpy as np

from cofl.planning.dual_endpoint_tracking import (StationTrackingPlanner, TwinHistoryConfig, TwinHistoryPlanner,
                                                  union_sampler)
from cofl.planning.forward_endpoint_flow import _span


@dataclass(frozen=True)
class ContiguousConfig(TwinHistoryConfig):
    twin: bool = True
    # User design (restated 2026-12-04 21:30 JST): the twin goals sit on the goal perpendicular at half the
    # *current* Arm2/4 outer span on each side ("arm length" = actual arm length), not at a fixed twin_offset_m.
    twin_offset_from_span: bool = False
    # User authorization for this study: contact at 0 distance allowed, no penetration.
    measured_clearance_m: float = 0.
    contact_clearance_m: float = 0.
    # Implementation choice (overnight-20261205, B1): once the measured clearance of the current pose is below
    # measured_clearance_m, every sweep starting there is below the margin too, so all motions (even ones moving
    # away) were refused: the "graze deadlock".  With the hysteresis a motion is admissible when its sweep stays
    # >= min(margin, c0) - margin_hysteresis_tol_m (never below contact_clearance_m) and its end pose is no closer
    # than min(margin, c0); c0 is the measured clearance of the current pose.
    margin_hysteresis: bool = False
    margin_hysteresis_tol_m: float = .001
    # Implementation choice (overnight-20261205, B4): when every forward candidate is measured-blocked, try the
    # same short stride turned by repair_angles_deg off the goal axis (both sides) combined with a yaw change of
    # repair_yaw_deg and a held or contracting span; the most forward-progressing measured-safe one is executed.
    clearance_repair: bool = False
    # Implementation choice (overnight-20261205, B5): evaluator-side measured map that also requires every body
    # point to lie in known-free space (camera frustum before the first hit, or an occupied body footprint).
    known_free: bool = False
    # B6: with known_free, keep every observed depth hit (no 18-frame window).
    persistent_map: bool = False
    # B16: the start look-around frames also enter the field history (network/teacher fields of those frames).
    lookaround_history: bool = False
    # B17: see ChordFlowPlanner.qualifying_sections.
    corridor_min_width_retry: bool = False
    # B18: start look-around offsets (deg); B5-B17 used (45, -45, 90, -90).  Smaller offsets help confined starts
    # where the larger in-place rotations are not truth-safe.
    lookaround_offsets_deg: tuple = (45., -45., 90., -90.)
    repair_angles_deg: tuple = (0., 10., 20., 35., 50., 70.)
    repair_yaw_deg: tuple = (0., 2., 4., 8.)
    # B7: failure stages after which the clearance repair is tried (B4-B6: measured collision only).
    repair_on: tuple = ("collision_measured",)
    # B8: also offer a widening Arm2/4 span (shortens Arm1/3 through the coupling) and cap the stride list.
    repair_widen: bool = False
    # B11: also try the clearance repair when the terminal approach (within terminal_approach_m) is blocked.
    repair_terminal: bool = False
    # B13: rank repair candidates by progress toward the reference midline point repair_axis_lookahead_m ahead
    # (the chord-flow corridor + streamline reference of this period) instead of the straight goal axis.
    repair_axis: str = "goal"
    repair_axis_lookahead_m: float = .30
    repair_stride_fractions: tuple = ()
    start_align: bool = True
    history_frames: int = 8
    preroll_frames: int = 8
    contiguous_step_m: float = .01
    max_midpoint_shift_per_step_m: float = .02
    start_search_offset_m: float = .30
    # Contract on sight of a narrowing in the integrated curves (rule 6).
    contraction_rate_fraction: float = 0.
    clamp_to_min_span: bool = True
    pursuit_mode: str = "bottleneck"
    max_backoff_m: float = .30
    backoff_step_m: float = .02
    min_integration_steps: int = 10
    scan_axis: str = "goal_line"
    # Named variant (dev evidence 00:00 JST): a section is a pair whose chord between the two ends does not cross
    # a measured depth surface (the two ends must not straddle a post or a wall end).
    chord_free: bool = False
    # Named optional variant "lateral yielding" (dev evidence 00:20 JST): when no forward motion is feasible,
    # move diagonally forward or sideways (span held or contracted), keeping the same side while yielding.
    lateral_yield: bool = False
    yield_angles_deg: tuple = (30., 60., 90.)
    chord_sample_m: float = .025
    scan_axis_min_m: float = .30
    scan_axis_start_search_m: float = .30


def union_support(samplers):
    """Support mask of the union of samplers; uses ``query_supported`` when a sampler exposes it."""
    def supported(points):
        points = np.atleast_2d(points)
        ok = np.zeros(len(points), bool)
        for f in samplers:
            todo = ~ok
            if not todo.any():
                break
            probe = getattr(f, "query_supported", None)
            if probe is not None:
                ok[todo] = np.asarray(probe(points[todo]), bool)
            else:
                ok[todo] = np.isfinite(np.asarray(f(points[todo]))).all(axis=1)
        return ok
    return supported


class ContiguousSectionPlanner(TwinHistoryPlanner):
    """``field(goal)``: current-frame sampler; ``history(goal)``: history samplers, newest first."""

    def __init__(self, geometry, config=ContiguousConfig()):
        # Single-goal curves converge on the goal: configure terminal_sink_ignore_m=.35 for twin=False.
        super().__init__(geometry, config)

    def qualifying_sections(self, state, goal, field):
        cfg, g = self.config, self.geometry
        tips = g.pair_from_state(state, 1)
        width = float(_span(tips))
        axis = np.asarray(goal, float) - state.xy
        length = float(np.linalg.norm(axis))
        axis /= length
        normal = np.array([-axis[1], axis[0]])
        if (tips[1] - tips[0]) @ normal < 0:
            normal = -normal
        s0 = float((tips.mean(axis=0) - state.xy) @ axis)
        m0 = float((tips.mean(axis=0) - state.xy) @ normal)
        end = min(length, cfg.sector_radius_m)
        stations = np.arange(s0, end + 1e-9, cfg.contiguous_step_m)
        sup0, sup1 = self._supports
        half = .5 * width * normal

        observed = getattr(self, "_observed", None)
        chord = np.linspace(-.5, .5, max(2, int(np.ceil(width / cfg.chord_sample_m)) + 1))

        def best(station, centre, span_offsets):
            mids = state.xy + station * axis + (centre + span_offsets)[:, None] * normal
            ok = sup0(mids - half) & sup1(mids + half)
            if cfg.chord_free and observed is not None and ok.any():
                idx = np.flatnonzero(ok)
                pts = mids[idx, None, :] + chord[None, :, None] * (width * normal)[None, None, :]
                free = (observed.point_clearance(pts.reshape(-1, 2)).reshape(len(idx), -1) > 0.).all(axis=1)
                ok[idx[~free]] = False
            if not ok.any():
                return None
            k = np.flatnonzero(ok)[np.argmin(np.abs(span_offsets[ok]))]
            return centre + span_offsets[k]

        shift = np.arange(-cfg.max_midpoint_shift_per_step_m, cfg.max_midpoint_shift_per_step_m + 1e-9,
                          cfg.offset_step_m)
        wide = np.arange(-cfg.start_search_offset_m, cfg.start_search_offset_m + 1e-9, cfg.offset_step_m)
        start_index, mid = None, None
        for index, station in enumerate(stations):
            found = best(station, m0, wide if index else np.array([0.]))
            if found is not None:
                start_index, mid = index, found
                break
        if start_index is None:
            return
        last_index, last_mid, stop = start_index, mid, "goal_or_range_reached"
        chain = [(float(stations[start_index]), float(mid))]
        for index in range(start_index + 1, len(stations)):
            found = best(stations[index], last_mid, shift)
            if found is None:
                stop = "no_qualifying_pair"
                break
            last_index, last_mid = index, found
            chain.append((float(stations[index]), float(found)))
        self._chain = dict(axis=axis, normal=normal, points=np.array(chain), stop=stop)
        # Integration start: walk back from the chain end until both ends integrate enough supported steps.
        points = np.array(chain)
        backoff, tried = 0., []
        choice = None
        while backoff <= cfg.max_backoff_m + 1e-9:
            target = points[-1, 0] - backoff
            if target < points[0, 0] - 1e-9:
                break
            k = int(np.argmin(np.abs(points[:, 0] - target)))
            station, last_mid = points[k]
            centre = state.xy + station * axis + last_mid * normal
            pair = np.array([centre - half, centre + half])
            steps = [len(path) - 1 for path, _ in TwinHistoryPlanner._arm_paths(self, pair, None)]
            tried.append(dict(station_m=float(station), supported_steps=steps))
            if min(steps) >= cfg.min_integration_steps:
                choice = (station, last_mid, pair, backoff)
                break
            backoff += cfg.backoff_step_m
        if choice is None:
            station, last_mid = points[-1]
            centre = state.xy + station * axis + last_mid * normal
            pair = np.array([centre - half, centre + half])
            backoff = None
        else:
            station, last_mid, pair, backoff = choice
        yield pair, dict(status="selected", scheme="contiguous_section", section_index=int(last_index),
                         chain_end_station_m=float(points[-1, 0]), integration_backoff_m=backoff,
                         backoff_attempts=tried,
                         distance_m=float(station), midpoint_offset_m=float(last_mid), width_m=float(_span(pair)),
                         requested_width_m=width, points_world=pair.tolist(), endpoint_support=[True, True],
                         chain_start_station_m=float(stations[start_index]), start_gap_m=float(stations[start_index] - s0),
                         contiguous_length_m=float(station - stations[start_index]), chain_stop=stop,
                         tips_station_m=s0, history_frames_available=self._history_count,
                         goals_world=self._goals.tolist(), twin=cfg.twin)

    def _blocked(self, states, observed):
        cfg = self.config
        if not cfg.margin_hysteresis or observed is None or len(states) < 2:
            return super()._blocked(states, observed)
        g = self.geometry
        static = lambda x: float(observed.swept_lower_bounds(g, x, [x])[0])
        c0 = static(states[0])
        if c0 >= cfg.measured_clearance_m:
            return super()._blocked(states, observed)
        floor = max(cfg.contact_clearance_m, min(cfg.measured_clearance_m, c0) - cfg.margin_hysteresis_tol_m)
        if any(observed.swept_lower_bounds(g, a, [b])[0] < floor for a, b in zip(states, states[1:])):
            return True
        return static(states[-1]) < min(cfg.measured_clearance_m, c0)

    def plan(self, state, field, observed=None, *, goal, feedback_speed=None, history=None, **kwargs):
        cfg = self.config
        goal = np.asarray(goal, float)
        actual = self.geometry.pair_from_state(state, 1)
        delta = goal - state.xy
        if np.linalg.norm(delta) < 1e-9:
            return dict(seed=dict(status="goal_coincident"), status="goal_coincident", failure_stage="seed"), None
        axis = delta / np.linalg.norm(delta)
        normal = np.array([-axis[1], axis[0]])
        if (actual[1] - actual[0]) @ normal < 0:
            normal = -normal
        offset = self.geometry.outer_spans(state.q)[1] / 2 if cfg.twin_offset_from_span else cfg.twin_offset_m
        self._twin_offset = float(offset)
        self._goals = (np.array([goal - offset * normal, goal + offset * normal])
                       if cfg.twin else np.array([goal, goal]))
        current = [field(g) for g in self._goals] if cfg.twin else [field(goal)] * 2
        past = ([history(g) if history is not None else [] for g in self._goals] if cfg.twin
                else [history(goal) if history is not None else []] * 2)
        self._history_count = len(past[0])
        self._current_fields = tuple(current)
        self._union = tuple(union_sampler([c] + list(h)) for c, h in zip(current, past))
        self._supports = tuple(union_support([c] + list(h)) for c, h in zip(current, past))
        self._fields = self._union
        self._path_sources = None
        self._chain = None
        self._observed = observed
        self._ref_mids = None
        scan_goal, scan_info = goal, None
        if cfg.scan_axis == "cog_streamline" and np.linalg.norm(delta) > cfg.terminal_approach_m:
            scan_goal, scan_info = self._streamline_scan_goal(state, goal, field, history)
        trace, target = StationTrackingPlanner.plan(self, state, self._fields[0], observed, goal=scan_goal,
                                                    feedback_speed=feedback_speed)
        if self._chain is not None and self._chain["stop"] == "goal_or_range_reached" and \
                np.linalg.norm(delta) > cfg.terminal_approach_m:
            seed = trace.get("seed")
            trace, target = self._chain_approach(state, goal, observed, feedback_speed)
            trace["seed"] = seed
        if target is None and cfg.lateral_yield and np.linalg.norm(delta) > cfg.terminal_approach_m and \
                trace.get("failure_stage") in ("collision_measured", "no_forward_progress", "integration_support",
                                               None):
            yielded, ytarget = self._lateral_yield(state, goal, observed, feedback_speed)
            yielded["forward_attempt"] = {k: trace.get(k) for k in ("status", "failure_stage", "seed", "search")}
            if ytarget is not None:
                trace, target = yielded, ytarget
            else:
                trace["lateral_yield"] = yielded.get("search")
        if target is None and cfg.clearance_repair and np.linalg.norm(delta) > cfg.terminal_approach_m and \
                trace.get("failure_stage") in cfg.repair_on:
            repaired, rtarget = self._clearance_repair(state, goal, observed, feedback_speed)
            repaired["forward_attempt"] = {k: trace.get(k) for k in ("status", "failure_stage", "seed", "search")}
            if rtarget is not None:
                trace, target = repaired, rtarget
            else:
                trace["clearance_repair"] = repaired.get("search")
        if target is None or trace.get("decision") != "lateral_yield":
            self._yield_side = None
        if target is None and trace.get("failure_stage") != "seed" and \
                np.linalg.norm(delta) <= cfg.terminal_approach_m:
            terminal, target = self.terminal(state, goal, observed, feedback_speed)
            terminal["first_section"] = trace
            trace = terminal
            if target is None and cfg.clearance_repair and cfg.repair_terminal:
                repaired, rtarget = self._clearance_repair(state, goal, observed, feedback_speed)
                if rtarget is not None:
                    repaired["terminal_attempt"] = {k: trace.get(k) for k in ("status", "failure_stage", "search")}
                    trace, target = repaired, rtarget
        if scan_info is not None:
            trace["scan_axis"] = scan_info
        trace["goals_world"] = self._goals.tolist()
        trace["twin_offset_m"] = self._twin_offset
        trace["history_frames_used"] = self._history_count
        if self._path_sources is not None:
            trace["integration_point_sources"] = self._path_sources
        return trace, target

    def _streamline_scan_goal(self, state, goal, field, history):
        """Virtual goal at the user-goal distance along COG -> end of the COG's CoFL-S streamline."""
        cfg = self.config
        delta = goal - state.xy
        length = float(np.linalg.norm(delta))
        axis = delta / length
        sampler = union_sampler([field(goal)] + list(history(goal) if history is not None else []))
        start = None
        for s in np.arange(0., cfg.scan_axis_start_search_m + 1e-9, cfg.contiguous_step_m):
            point = state.xy + s * axis
            if np.isfinite(np.asarray(sampler(point[None]))).all():
                start = point
                break
        info = dict(mode="cog_streamline", start_offset_m=None if start is None else float(s), used=False)
        if start is None:
            return goal, dict(info, reason="no_supported_start")
        progress = np.linspace(0., 1., cfg.num_steps)
        steps = cfg.policy_dt / ((1. - progress) + cfg.time_scale_bias * progress ** cfg.time_scale_power)
        path, stop = [start], "normalized_horizon"
        for step in steps:
            v = np.asarray(sampler(path[-1][None]))[0]
            if not np.isfinite(v).all() or np.linalg.norm(v) <= 1e-8:
                stop = "field_support_missing" if not np.isfinite(v).all() else "field_zero"
                break
            point = path[-1] + step * v
            if not np.isfinite(np.asarray(sampler(point[None]))).all():
                stop = "next_point_unsupported"
                break
            path.append(point)
        path = np.array(path)
        arc = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum()) if len(path) > 1 else 0.
        direction = path[-1] - state.xy
        info.update(streamline_arc_m=arc, streamline_stop=stop, streamline_end=path[-1].tolist())
        if arc < cfg.scan_axis_min_m or np.linalg.norm(direction) < 1e-6:
            return goal, dict(info, reason="streamline_too_short")
        direction /= np.linalg.norm(direction)
        info.update(used=True, angle_to_goal_line_deg=float(np.degrees(np.arctan2(
            axis[0] * direction[1] - axis[1] * direction[0], axis @ direction))))
        return state.xy + length * direction, info

    def _clearance_repair(self, state, goal, observed, feedback_speed):
        trace, target = self._clearance_repair_once(state, goal, observed, feedback_speed)
        if target is None and self.config.repair_axis == "goal_then_reference":
            self._repair_axis_override = "reference"
            try:
                second, target = self._clearance_repair_once(state, goal, observed, feedback_speed)
            finally:
                self._repair_axis_override = None
            second["goal_axis_attempt"] = trace.get("search")
            trace = second
        return trace, target

    def _clearance_repair_once(self, state, goal, observed, feedback_speed):
        cfg, g = self.config, self.geometry
        from cofl.planning.dual_endpoint_tracking import bridge_violations
        actual = g.pair_from_state(state, 1)
        width = float(_span(actual))
        axis = (goal - state.xy) / np.linalg.norm(goal - state.xy)
        axis_source = "goal"
        mids = getattr(self, "_ref_mids", None)
        if (cfg.repair_axis == "reference" or getattr(self, "_repair_axis_override", None) == "reference") \
                and mids is not None and len(mids) >= 2:
            centre = actual.mean(axis=0)
            arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(mids, axis=0), axis=1))]
            arc = arc + float(np.linalg.norm(mids[0] - centre))
            target = np.array([np.interp(cfg.repair_axis_lookahead_m, arc, mids[:, k]) for k in (0, 1)])
            if np.linalg.norm(target - centre) > .05:
                axis, axis_source = (target - centre) / np.linalg.norm(target - centre), "reference"
        normal = np.array([-axis[1], axis[0]])
        requested, source = self._requested_stride(feedback_speed)
        step = cfg.search.span_rate_m_s * cfg.period_s * .999
        widths = {width, max(cfg.min_outer_span_m, width - step)}
        if cfg.repair_widen:
            widths.add(min(float(g.outer_spans(-g.q_limit_m)[1]) - 1e-3, width + step))
        widths = sorted(widths, reverse=True)
        nominal = max(min(max(requested, cfg.restart_stride_m), cfg.search.speed_m_s * cfg.period_s), 1e-3)
        strides = self._strides(requested)
        if cfg.repair_stride_fractions:
            cap = cfg.search.speed_m_s * cfg.period_s
            strides = sorted({round(min(max(requested, cfg.restart_stride_m) * f, cap), 6)
                              for f in cfg.repair_stride_fractions}, reverse=True)
        rejected, scored = Counter(), []
        for angle in cfg.repair_angles_deg:
            for side in ((1.,) if angle == 0 else (1., -1.)):
                a = np.radians(angle) * side
                direction = np.cos(a) * axis + np.sin(a) * normal
                for yaw in cfg.repair_yaw_deg:
                    for yside in ((1.,) if yaw == 0 else (1., -1.)):
                        dang = np.radians(yaw) * yside
                        for dist in strides:
                            for w_end in widths:
                                c = self._candidate(actual, width, w_end, direction, dist, dang, axis,
                                                    "clearance_repair",
                                                    dict(profile=dict(repair_angle_deg=float(angle * side),
                                                                      repair_yaw_deg=float(yaw * yside))),
                                                    nominal=nominal)
                                bad = bridge_violations(g, c["tips"], cfg.dt_s, cfg)
                                if bad:
                                    rejected.update(bad)
                                    continue
                                scored.append((-round(c["progress"], 4), angle, yaw, -w_end, c))
        scored.sort(key=lambda x: x[:4])
        trace = dict(speed_reference_source=source, requested_distance_m=float(requested), repair_axis=axis_source)
        trace, target = self._propose(trace, [x[-1] for x in scored], observed, rejected, axis)
        trace["failure_stage"] = None if target is not None else "collision_measured"
        return trace, target

    def _lateral_yield(self, state, goal, observed, feedback_speed):
        cfg, g = self.config, self.geometry
        from cofl.planning.dual_endpoint_tracking import bridge_violations
        actual = g.pair_from_state(state, 1)
        width = float(_span(actual))
        axis = (goal - state.xy) / np.linalg.norm(goal - state.xy)
        normal = np.array([-axis[1], axis[0]])
        requested, source = self._requested_stride(feedback_speed)
        step = cfg.search.span_rate_m_s * cfg.period_s * .999
        widths = sorted({width, max(cfg.min_outer_span_m, width - step)}, reverse=True)
        sides = (getattr(self, "_yield_side", None),) if getattr(self, "_yield_side", None) else (1., -1.)
        rejected, scored = Counter(), []
        for side in sides:
            for angle in cfg.yield_angles_deg:
                a = np.radians(angle) * side
                direction = np.cos(a) * axis + np.sin(a) * normal
                for dist in self._strides(requested):
                    for w_end in widths:
                        c = self._candidate(actual, width, w_end, direction, dist, 0., axis, "lateral_yield",
                                            dict(profile=dict(yield_angle_deg=float(angle * side))),
                                            nominal=max(min(max(requested, cfg.restart_stride_m),
                                                            cfg.search.speed_m_s * cfg.period_s), 1e-3))
                        bad = bridge_violations(g, c["tips"], cfg.dt_s, cfg)
                        if bad:
                            rejected.update(bad)
                            continue
                        c["side"] = side
                        scored.append((angle, -dist, -w_end, c))
        scored.sort(key=lambda x: x[:3])
        trace = dict(speed_reference_source=source, requested_distance_m=float(requested))
        trace, target = self._propose(trace, [x[-1] for x in scored], observed, rejected, axis)
        if target is not None and trace.get("preview_blocked"):
            # A yield only helps if it can continue; blocked previews are refused here.
            target = None
            trace["status"] = "no_feasible_short_endpoint_motion"
        if target is not None:
            chosen = next(x[-1] for x in scored if x[-1]["decision"] == "lateral_yield" and
                          float(x[-1]["profile"]["yield_angle_deg"]) == trace["station_profile"]["yield_angle_deg"])
            self._yield_side = chosen["side"]
        trace["failure_stage"] = None if target is not None else "collision_measured"
        return trace, target

    def _chain_approach(self, state, goal, observed, feedback_speed):
        """Hold the span and pursue the chain midline; used when no narrowing is in view."""
        cfg, g = self.config, self.geometry
        chain = self._chain
        actual = g.pair_from_state(state, 1)
        width = float(_span(actual))
        stations, offsets = chain["points"][:, 0], chain["points"][:, 1]
        target_station = min(stations[0] + cfg.pursuit_lookahead_m, stations[-1])
        offset = float(np.interp(target_station, stations, offsets))
        pursuit = state.xy + target_station * chain["axis"] + offset * chain["normal"]
        direction = pursuit - actual.mean(axis=0)
        if np.linalg.norm(direction) < 1e-6:
            direction = chain["axis"]
        direction = direction / np.linalg.norm(direction)
        requested, source = self._requested_stride(feedback_speed)
        rejected, candidates = Counter(), []
        for dist in self._strides(requested):
            c = self._candidate(actual, width, width, direction, dist, 0., chain["axis"], "chain_hold_approach",
                                dict(profile=dict(pursuit_point=pursuit.tolist(), chain_length_m=float(stations[-1]))),
                                nominal=max(min(max(requested, cfg.restart_stride_m), cfg.search.speed_m_s * cfg.period_s), 1e-3))
            from cofl.planning.dual_endpoint_tracking import bridge_violations
            bad = bridge_violations(g, c["tips"], cfg.dt_s, cfg)
            if bad:
                rejected.update(bad)
                continue
            if c["progress"] < .00025:
                rejected["no_forward_progress"] += 1
                continue
            candidates.append(c)
        trace = dict(speed_reference_source=source, requested_distance_m=float(requested))
        trace, target = self._propose(trace, candidates, observed, rejected, chain["axis"])
        trace["failure_stage"] = None if target is not None else self._classify(trace)
        return trace, target
