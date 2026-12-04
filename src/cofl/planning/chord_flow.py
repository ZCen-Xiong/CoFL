"""Chord-flow section search (user route, 2026-12-04 11:30 JST; study chord-flow-20261204).

Each 0.2 s period (everything not listed is inherited from the contiguous-section planner):
  1. twin terminal goals g_L = g - 0.40 n, g_R = g + 0.40 n (n: normal of the COG->goal line); the left tip
     uses only the L field (goal g_L), the right tip only the R field (goal g_R);
  2. open look-back: a point "has flow" when the current frame or any earlier frame of this episode (start-up
     frames included) sees it (inside the camera cone and in front of that frame's depth); the field value
     comes from the current frame first, then the newest frame that sees it; points never seen have no flow;
  3. contiguous 1 cm forward section search at the measured span W: the left end has L flow, the right end
     has R flow, and every 1 cm point of the chord between them has flow (no break); the search stops at the
     first section without such a pair (stop kind recorded: endpoint without flow / chord break);
  4. from the last section, each end is integrated in its own field until it reaches its terminal goal or
     the next point has no flow (no fixed step count; no extrapolation);
  5. the two curves are paired by goal-axis station; every paired chord must also have flow at every 1 cm
     point; the reference ends before the first broken chord ("curve split" when it breaks);
  6. station tracking (contract on sight, clamp at 60 cm), per-sub-step inverse, measured sweep at 0 contact.

Implementation choices (named, recorded in each trace):
  * ``arc_step_m``: integration steps of fixed arc length along the field direction (default 1 cm);
    ``integrate_to_goal=False`` restores the CoFL-S 100-step normalized Euler (control group).
  * ``max_arc_factor``: safety cap on the integrated arc, factor x straight distance to the terminal goal + 1 m.
  * a chord point "has flow" when either goal's union support holds it (the support is the frame visibility,
    the same for both goals).
"""

from dataclasses import dataclass

import numpy as np

from cofl.planning.contiguous_section import ContiguousConfig, ContiguousSectionPlanner
from collections import Counter

from cofl.planning.dual_endpoint_tracking import StationTrackingPlanner, TwinHistoryPlanner, bridge_violations
from cofl.simulation.amb import wrap_angle
from cofl.planning.forward_endpoint_flow import _span
from cofl.planning.transverse_span_fit import common_station_reference


@dataclass(frozen=True)
class ChordFlowConfig(ContiguousConfig):
    history_frames: int = 100000     # open look-back: all frames of the episode
    chord_support: bool = True
    chord_step_m: float = .01
    curve_chord_check: bool = True
    integrate_to_goal: bool = True
    arc_step_m: float = .01
    max_arc_factor: float = 3.
    min_integration_steps: int = 10
    # Named variant (dev evidence 11:45 JST): pair the two curves by equal arc length (both integrated in
    # 1 cm arc steps) instead of goal-axis station, index the midline by its own arc length, and measure the
    # progress of a candidate along the pursuit direction. Goal-axis station pairing ends a curve at its first
    # non-forward step, so a tip that the field sends sideways (along a wall toward a side door) ends the
    # reference after one pair.
    arc_pairing: bool = False
    # Named variant (dev evidence 11:55 JST): connected-corridor search. The greedy chain keeps the midpoint
    # nearest the previous one and stops as soon as one end touches a post / wall end, although a W-wide
    # corridor bends around it. Here flow support is rasterised on a 1 cm grid; every (station, offset) section
    # is valid when both ends and every 1 cm chord point have flow; reachability propagates with a midpoint
    # shift <= max_midpoint_shift_per_step_m per 1 cm station; the chain ends at the farthest reachable station
    # (midpoint nearest the COG->goal line there) and is backtracked. The tracking reference is the chain from
    # the tips to the integration start, then the arc-paired L/R curves (implies arc_pairing).
    corridor_search: bool = False
    corridor_half_range_m: float = .80
    corridor_max_stations_m: float = 3.5
    # Named variant (dev evidence 12:05 JST): corridor sections need flow corridor_margin_m beyond each chord end.
    corridor_margin_m: float = 0.
    # Named variant (dev evidence 12:05 JST): the AMB is a cross; a corridor section also needs flow along the Arm1/3
    # line through its midpoint, +/- (e0 + q + rotor_13) for the current span (only stations ahead of the tips).
    corridor_cross: bool = False
    # Named variant (12:20 JST, train+validation / dev evidence): the remaining truth vetoes are rotor_2 / rotor_4 hitting
    # obstacles that no frame saw (or the measured map missed). A candidate is rejected when an Arm2/4 outer tip moves
    # onto a point that no frame has seen free (no flow support) and that no earlier tip position covered.
    seen_tips: bool = False
    seen_tip_tolerance_m: float = .03
    # Named variant B20 (overnight-20261205, implementation choice): span recovery. Station tracking only ever
    # contracted Arm2/4; after a narrow gap the AMB kept the 0.60 m span and therefore the ~0.97 m Arm1/3 axis
    # (coupling), which then hit wall ends when the route turns. When a chord one rate-limited step wider
    # (capped at span_recovery_max_m), centred on every reference pair within span_recovery_look_m ahead of the
    # stride, has flow support at both ends and along its length (the corridor-search evidence), also offer that
    # widening. Measured check and truth veto are unchanged.
    span_recovery: bool = False
    span_recovery_max_m: float = .80
    span_recovery_look_m: float = .60


class ChordFlowPlanner(ContiguousSectionPlanner):

    def __init__(self, geometry, config=ChordFlowConfig()):
        super().__init__(geometry, config)

    # ----- flow along a chord -----
    def _has_flow(self, points):
        sup0, sup1 = self._supports
        points = np.atleast_2d(points)
        return sup0(points) | sup1(points)

    def _chord_points(self, a, b):
        n = max(2, int(np.ceil(np.linalg.norm(b - a) / self.config.chord_step_m)) + 1)
        t = np.linspace(0., 1., n)
        return a + t[:, None] * (b - a)

    def _chords_ok(self, lefts, rights):
        """Vectorised: for each pair (left_i, right_i), every 1 cm chord point has flow."""
        cfg = self.config
        if not len(lefts):
            return np.zeros(0, bool)
        n = max(2, int(np.ceil(np.max(np.linalg.norm(rights - lefts, axis=1)) / cfg.chord_step_m)) + 1)
        t = np.linspace(0., 1., n)[1:-1]
        if not len(t):
            return np.ones(len(lefts), bool)
        pts = lefts[:, None, :] + t[None, :, None] * (rights - lefts)[:, None, :]
        return self._has_flow(pts.reshape(-1, 2)).reshape(len(lefts), -1).all(axis=1)

    # ----- step 3: contiguous section search -----
    def qualifying_sections(self, state, goal, field):
        if self.config.corridor_search:
            found = list(self._corridor_sections(state, goal))
            # B17 (implementation choice): if no corridor row fits the current Arm2/4 span, search again at the
            # mechanism minimum span; tracking then contracts toward the narrower seed pair.
            if not found and getattr(self.config, "corridor_min_width_retry", False):
                self._corridor_width_override = self.config.min_outer_span_m
                try:
                    found = list(self._corridor_sections(state, goal))
                finally:
                    self._corridor_width_override = None
                for _, record in found:
                    record["corridor_width_retry"] = True
            yield from found
            return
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
        last_fail = {}

        def best(station, centre, span_offsets):
            mids = state.xy + station * axis + (centre + span_offsets)[:, None] * normal
            ends_ok = sup0(mids - half) & sup1(mids + half)
            ok = ends_ok.copy()
            if cfg.chord_support and ok.any():
                idx = np.flatnonzero(ok)
                ok[idx[~self._chords_ok(mids[idx] - half, mids[idx] + half)]] = False
            if not ok.any():
                last_fail["kind"] = "chord_break" if ends_ok.any() else "endpoint_without_flow"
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
            self._section_fail = last_fail.get("kind")
            return
        last_index, last_mid, stop, stop_kind = start_index, mid, "goal_or_range_reached", None
        chain = [(float(stations[start_index]), float(mid))]
        for index in range(start_index + 1, len(stations)):
            found = best(stations[index], last_mid, shift)
            if found is None:
                stop, stop_kind = "no_qualifying_pair", last_fail.get("kind")
                break
            last_index, last_mid = index, found
            chain.append((float(stations[index]), float(found)))
        self._chain = dict(axis=axis, normal=normal, points=np.array(chain), stop=stop)
        points = np.array(chain)
        backoff, tried, choice = 0., [], None
        while backoff <= cfg.max_backoff_m + 1e-9:
            target = points[-1, 0] - backoff
            if target < points[0, 0] - 1e-9:
                break
            k = int(np.argmin(np.abs(points[:, 0] - target)))
            station, m = points[k]
            centre = state.xy + station * axis + m * normal
            pair = np.array([centre - half, centre + half])
            steps = [len(path) - 1 for path, _ in self._arm_paths(pair, None, max_steps=cfg.min_integration_steps)]
            tried.append(dict(station_m=float(station), supported_steps=steps))
            if min(steps) >= cfg.min_integration_steps:
                choice = (station, m, pair, backoff)
                break
            backoff += cfg.backoff_step_m
        if choice is None:
            station, m = points[-1]
            centre = state.xy + station * axis + m * normal
            pair = np.array([centre - half, centre + half])
            backoff = None
        else:
            station, m, pair, backoff = choice
        yield pair, dict(status="selected", scheme="chord_flow_section", section_index=int(last_index),
                         chain_end_station_m=float(points[-1, 0]), integration_backoff_m=backoff,
                         backoff_attempts=tried, distance_m=float(station), midpoint_offset_m=float(m),
                         width_m=float(_span(pair)), requested_width_m=width, points_world=pair.tolist(),
                         endpoint_support=[True, True], chain_start_station_m=float(stations[start_index]),
                         start_gap_m=float(stations[start_index] - s0),
                         contiguous_length_m=float(station - stations[start_index]), chain_stop=stop,
                         chain_stop_kind=stop_kind, tips_station_m=s0,
                         history_frames_available=self._history_count, goals_world=self._goals.tolist(),
                         twin=cfg.twin, chord_support=cfg.chord_support)

    # ----- named variant: connected-corridor search -----
    def _support_raster(self, lo, hi, step):
        xs = np.arange(lo[0], hi[0] + step, step)
        ys = np.arange(lo[1], hi[1] + step, step)
        gx, gy = np.meshgrid(xs, ys, indexing="ij")
        ok = self._has_flow(np.column_stack((gx.ravel(), gy.ravel()))).reshape(gx.shape)
        def lookup(points):
            i = np.rint((points[..., 0] - lo[0]) / step).astype(int)
            j = np.rint((points[..., 1] - lo[1]) / step).astype(int)
            inside = (i >= 0) & (i < len(xs)) & (j >= 0) & (j < len(ys))
            out = np.zeros(points.shape[:-1], bool)
            out[inside] = ok[i[inside], j[inside]]
            return out
        return lookup

    def _corridor_sections(self, state, goal):
        cfg, g = self.config, self.geometry
        tips = g.pair_from_state(state, 1)
        width = float(_span(tips))
        if getattr(self, "_corridor_width_override", None) is not None:
            width = min(width, float(self._corridor_width_override))
        axis = np.asarray(goal, float) - state.xy
        length = float(np.linalg.norm(axis))
        axis /= length
        normal = np.array([-axis[1], axis[0]])
        if (tips[1] - tips[0]) @ normal < 0:
            normal = -normal
        s0 = float((tips.mean(axis=0) - state.xy) @ axis)
        m0 = float((tips.mean(axis=0) - state.xy) @ normal)
        step = cfg.contiguous_step_m
        end = min(length, cfg.sector_radius_m, s0 + cfg.corridor_max_stations_m)
        stations = np.arange(s0, end + 1e-9, step)
        offsets = m0 + np.arange(-cfg.corridor_half_range_m, cfg.corridor_half_range_m + 1e-9, cfg.offset_step_m)
        ext = (.8 if cfg.corridor_cross else 0.)
        corners = np.array([state.xy + s * axis + o * normal for s in (stations[0] - ext, stations[-1] + ext)
                            for o in (offsets[0] - width - cfg.corridor_margin_m, offsets[-1] + width + cfg.corridor_margin_m)])
        look = self._support_raster(corners.min(axis=0) - .02, corners.max(axis=0) + .02, cfg.chord_step_m)
        mids = (state.xy[None, None, :] + stations[:, None, None] * axis + offsets[None, :, None] * normal)
        reach_w = width + 2 * cfg.corridor_margin_m
        t = np.linspace(-.5, .5, max(2, int(np.ceil(reach_w / cfg.chord_step_m)) + 1))
        valid = np.ones(mids.shape[:2], bool)
        for k, tk in enumerate(t):
            valid &= look(mids + tk * reach_w * normal)
        cross_reach = None
        if cfg.corridor_cross:
            q = g.e0_m + g.rotor_radius_24_m - .5 * width     # outer span W = 2 (e0 - q + r24)
            cross_reach = g.e0_m + q + g.rotor_radius_13_m
            for k in np.arange(-cross_reach, cross_reach + 1e-9, cfg.chord_step_m):
                ahead = (stations + k) >= s0 - 1e-9
                valid[ahead] &= look(mids[ahead] + k * axis)
        shift = int(round(cfg.max_midpoint_shift_per_step_m / cfg.offset_step_m))
        j0 = int(np.argmin(np.abs(offsets - m0)))
        wide = int(round(cfg.start_search_offset_m / cfg.offset_step_m))
        reach = np.zeros_like(valid)
        start_index = None
        for i in range(len(stations)):
            if i == 0:
                cand = np.zeros(len(offsets), bool); cand[j0] = True
            else:
                cand = np.zeros(len(offsets), bool); cand[max(0, j0 - wide):j0 + wide + 1] = True
            if (valid[i] & cand).any():
                start_index = i
                reach[i] = valid[i] & cand
                break
        if start_index is None:
            self._section_fail = "endpoint_or_chord_without_flow"
            return
        last = start_index
        for i in range(start_index + 1, len(stations)):
            prev = reach[i - 1]
            grown = prev.copy()
            for d in range(1, shift + 1):
                grown[d:] |= prev[:-d]
                grown[:-d] |= prev[d:]
            reach[i] = grown & valid[i]
            if not reach[i].any():
                break
            last = i
        stop = "goal_or_range_reached" if last == len(stations) - 1 else "no_connected_section"
        idx = np.flatnonzero(reach[last])
        j = int(idx[np.argmin(np.abs(offsets[idx]))])
        path = [j]
        for i in range(last - 1, start_index - 1, -1):
            cand = np.flatnonzero(reach[i][max(0, j - shift):j + shift + 1]) + max(0, j - shift)
            j = int(cand[np.argmin(np.abs(cand - j) + 1e-3 * np.abs(offsets[cand]))])
            path.append(j)
        path = path[::-1]
        chain = np.column_stack((stations[start_index:last + 1], offsets[path]))
        self._chain = dict(axis=axis, normal=normal, points=chain, stop="corridor_" + stop)
        half = .5 * width * normal
        # Integration start: walk back from the chain end (same rule as the greedy chain).
        backoff, tried, choice = 0., [], None
        if stop == "no_connected_section":
            while backoff <= cfg.max_backoff_m + 1e-9:
                k = int(np.argmin(np.abs(chain[:, 0] - (chain[-1, 0] - backoff))))
                centre = state.xy + chain[k, 0] * axis + chain[k, 1] * normal
                pair = np.array([centre - half, centre + half])
                steps = [len(p) - 1 for p, _ in self._arm_paths(pair, None, max_steps=cfg.min_integration_steps)]
                tried.append(dict(station_m=float(chain[k, 0]), supported_steps=steps))
                if min(steps) >= cfg.min_integration_steps:
                    choice = (k, backoff)
                    break
                backoff += cfg.backoff_step_m
                if chain[-1, 0] - backoff < chain[0, 0] - 1e-9:
                    break
        k, backoff = choice if choice is not None else (len(chain) - 1, None)
        self._chain_upto = k
        centre = state.xy + chain[k, 0] * axis + chain[k, 1] * normal
        pair = np.array([centre - half, centre + half])
        yield pair, dict(status="selected", scheme="chord_flow_corridor", section_index=int(last),
                         chain_end_station_m=float(chain[-1, 0]), integration_backoff_m=backoff,
                         backoff_attempts=tried, distance_m=float(chain[k, 0]), midpoint_offset_m=float(chain[k, 1]),
                         width_m=float(_span(pair)), requested_width_m=width, points_world=pair.tolist(),
                         endpoint_support=[True, True], chain_start_station_m=float(stations[start_index]),
                         start_gap_m=float(stations[start_index] - s0), chain_stop=stop,
                         chain_max_lateral_shift_m=float(np.ptp(chain[:, 1])), tips_station_m=s0,
                         valid_sections=int(valid.sum()), cross_reach_m=cross_reach, history_frames_available=self._history_count,
                         goals_world=self._goals.tolist(), twin=cfg.twin, chord_support=True)

    # ----- step 4: integration to the terminal goal -----
    def _arm_paths(self, seed, field, max_steps=None):
        cfg = self.config
        if not cfg.integrate_to_goal:
            out = TwinHistoryPlanner._arm_paths(self, seed, field)
            return out if max_steps is None else [(p[:max_steps + 1], s) for p, s in out]
        out, sources = [], []
        for arm, f in enumerate(self._fields):
            goal = self._goals[arm]
            path = [np.asarray(seed[arm], float)]
            cap = int(np.ceil((cfg.max_arc_factor * np.linalg.norm(goal - path[0]) + 1.) / cfg.arc_step_m))
            n = cap if max_steps is None else min(cap, max_steps)
            v = np.asarray(f(path[-1][None]))[0]
            stop = None
            for _ in range(n):
                remaining = np.linalg.norm(goal - path[-1])
                if remaining <= .5 * cfg.arc_step_m:
                    stop = "terminal_goal"; break
                if not np.isfinite(v).all():
                    stop = "field_support_missing"; break
                nv = np.linalg.norm(v)
                if nv <= 1e-8:
                    stop = "field_zero"; break
                point = path[-1] + min(cfg.arc_step_m, remaining) * v / nv
                v = np.asarray(f(point[None]))[0]
                if not np.isfinite(v).all():
                    stop = "next_point_unsupported"; break
                path.append(point)
            out.append((np.array(path), stop or ("check_horizon" if max_steps is not None else "arc_cap")))
        if max_steps is None:
            self._path_sources = []
            for arm, (path, _) in enumerate(out):
                src = []
                self._union[arm](path, src)
                self._path_sources.append(np.bincount(src[0] + 1).tolist())
        return out

    def _integrate(self, seed, field):
        arms = self._arm_paths(seed, field)
        n = min(len(a[0]) for a in arms)
        path = np.stack([a[0][:n] for a in arms], axis=1)
        self._arm_stops = dict(stops=[a[1] for a in arms], supported_steps=[len(a[0]) - 1 for a in arms],
                               arc_m=[float(np.linalg.norm(np.diff(a[0], axis=0), axis=1).sum()) for a in arms],
                               common_steps=n - 1, terminal_goal_distance_m=[
                                   float(np.linalg.norm(a[0][-1] - g)) for a, g in zip(arms, self._goals)],
                               method="equal arc length" if self.config.integrate_to_goal else "CoFL-S normalized Euler")
        # Pair by arc length only up to the shorter arm; keep the longer arm's points by station pairing:
        # resample both arms on the shorter arm's arc so that station pairing sees each arm's full length.
        self._full_arms = [a[0] for a in arms]
        return path, "+".join(a[1] for a in arms)

    # ----- step 5: paired-curve chords -----
    def _station_reference(self, path, axis):
        cfg = self.config
        arms = getattr(self, "_full_arms", None)
        if arms is not None and cfg.integrate_to_goal and min(len(a) for a in arms) >= 2:
            # Station pairing over each arm's full curve (arms of different length are paired by goal-axis
            # station, not by step index).
            m = max(len(a) for a in arms)
            padded = np.stack([np.concatenate([a, np.repeat(a[-1:], m - len(a), axis=0)]) for a in arms], axis=1)
            ref = common_station_reference(padded, axis)
        else:
            ref = common_station_reference(path, axis)
        self._curve_chord = dict(pairs=int(len(ref)), checked=False)
        if cfg.curve_chord_check and len(ref) >= 2:
            ok = self._chords_ok(ref[:, 0], ref[:, 1])
            bad = np.flatnonzero(~ok)
            cut = int(bad[0]) if len(bad) else len(ref)
            stations = (ref.mean(axis=1) - ref[0].mean(axis=0)) @ axis
            self._curve_chord = dict(pairs=int(len(ref)), checked=True, broken=bool(len(bad)),
                                     kept_pairs=cut, kept_station_m=float(stations[max(cut - 1, 0)]),
                                     full_station_m=float(stations[-1]))
            ref = ref[:cut]
        return ref

    def _plan_from_seed(self, state, seed, selection, field, observed, goal, feedback_speed):
        if not (self.config.arc_pairing or self.config.corridor_search):
            return StationTrackingPlanner._plan_from_seed(self, state, seed, selection, field, observed, goal,
                                                          feedback_speed)
        cfg, g = self.config, self.geometry
        trace = dict(seed=selection)
        corridor_goal = cfg.corridor_search and selection.get("chain_stop") == "goal_or_range_reached"
        if corridor_goal:
            # The connected corridor reaches the goal section: no narrowing in view, track the chain only.
            path, stop = np.asarray(seed, float)[None], "corridor_reaches_goal"
            self._arm_stops = None
        else:
            path, stop = self._integrate(seed, field)
        trace.update(raw_endpoints_world=path.tolist(), raw_stop=stop, arm_integration=self._arm_stops,
                     injection_span_m=float(_span(seed)),
                     integration=dict(method="equal arc length" if cfg.integrate_to_goal else "CoFL-S normalized Euler",
                                      arc_step_m=cfg.arc_step_m, pairing="equal arc length",
                                      boundary="each arm stops at its last supported point; no extrapolation"))
        if len(path) < 2 and not cfg.corridor_search:
            return dict(trace, status="insufficient_flow_support"), None
        ref = path
        self._curve_chord = dict(pairs=int(len(ref)), checked=False)
        if cfg.curve_chord_check:
            ok = self._chords_ok(ref[:, 0], ref[:, 1])
            bad = np.flatnonzero(~ok)
            cut = int(bad[0]) if len(bad) else len(ref)
            ref = ref[:cut] if cut > 0 else ref[:1]
        curve_kept = len(ref)
        if cfg.corridor_search and self._chain is not None:
            chain = self._chain["points"][:self._chain_upto]
            if len(chain):
                axis_c, normal_c = self._chain["axis"], self._chain["normal"]
                w = float(_span(np.asarray(seed, float)))
                centres = state.xy + chain[:, :1] * axis_c + chain[:, 1:] * normal_c
                prefix = np.stack((centres - .5 * w * normal_c, centres + .5 * w * normal_c), axis=1)
                ref = np.concatenate([prefix, ref]) if len(ref) else prefix
            trace["corridor_reference"] = dict(chain_sections=int(len(chain)), curve_pairs=int(len(ref) - len(chain)))
        mids = ref.mean(axis=1) if len(ref) else np.zeros((0, 2))
        arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(mids, axis=0), axis=1))] if len(ref) else np.zeros(0)
        self._ref_mids = mids
        if self._curve_chord is not None and cfg.curve_chord_check:
            full = path.mean(axis=1)
            kept_mids = path[:curve_kept].mean(axis=1)
            self._curve_chord.update(checked=True, broken=bool(curve_kept < len(path)), kept_pairs=int(curve_kept),
                                     kept_station_m=float(np.linalg.norm(np.diff(kept_mids, axis=0), axis=1).sum()),
                                     full_station_m=float(np.linalg.norm(np.diff(full, axis=0), axis=1).sum()))
        if len(ref) < 2 or arc[-1] < 1e-4:
            return dict(trace, status="insufficient_flow_support", station_pairs=len(ref)), None
        actual = g.pair_from_state(state, 1)
        width = float(_span(actual))
        stations = float(np.linalg.norm(mids[0] - actual.mean(axis=0))) + arc
        widths = _span(ref)
        delta = np.asarray(goal) - state.xy
        goal_axis = delta / np.linalg.norm(delta)
        requested, source = self._requested_stride(feedback_speed)
        trace.update(speed_reference_source=source, requested_distance_m=float(requested))
        target_station = min(stations[0] + cfg.pursuit_lookahead_m, stations[-1])
        relevant = stations <= stations[-1] - cfg.terminal_sink_ignore_m + 1e-9
        if cfg.pursuit_mode == "bottleneck":
            relevant_ahead = relevant & (stations > 0.)
            if relevant_ahead.any():
                narrowest = np.flatnonzero(relevant_ahead)[np.argmin(widths[relevant_ahead])]
                if widths[narrowest] < width - 1e-3 and stations[narrowest] > target_station:
                    target_station = float(stations[narrowest])
        pursuit = np.array([np.interp(target_station, stations, mids[:, k]) for k in (0, 1)])
        direction = pursuit - actual.mean(axis=0)
        if np.linalg.norm(direction) < 1e-6:
            return dict(trace, status="no_feasible_short_endpoint_motion", failure_stage="no_forward_progress"), None
        direction /= np.linalg.norm(direction)
        c0 = (actual[1] - actual[0]) / width
        perp = np.array([-direction[1], direction[0]])
        if perp @ c0 < 0:
            perp = -perp
        dang_full = wrap_angle(np.arctan2(perp[1], perp[0]) - np.arctan2(c0[1], c0[0]))
        rate = cfg.search.span_rate_m_s * cfg.contraction_rate_fraction
        rejected = Counter()
        candidates = []
        for dist in self._strides(requested):
            ahead = relevant & (stations > dist)
            speed = max(dist / cfg.period_s, 1e-3)
            allowed = widths[ahead] + rate * (stations[ahead] - dist) / speed
            w_target = min(width, float(allowed.min())) if ahead.any() else width
            if w_target < cfg.min_outer_span_m - 1e-9:
                w_target = cfg.min_outer_span_m      # clamp at the mechanism minimum (rule 6)
            step = cfg.search.span_rate_m_s * cfg.period_s * .999
            cap = max(w_target, width - step)
            options = sorted({round(w, 6) for w in [cap] + [width - f * step for f in (.25, .5, .75, 1.)]
                              if w <= cap + 1e-9 and w >= cfg.min_outer_span_m - 1e-9}, reverse=True)
            if getattr(cfg, "span_recovery", False) and width < cfg.span_recovery_max_m - 1e-3:
                look = (stations > 0.) & (stations <= dist + cfg.span_recovery_look_m)
                up = min(width + step, cfg.span_recovery_max_m)
                if look.any() and self._wide_supported(ref[look], up):
                    options = sorted(set(options) | {round(up, 6), round(.5 * (width + up), 6)}, reverse=True)
            nominal = min(max(requested, cfg.restart_stride_m), cfg.search.speed_m_s * cfg.period_s)
            for w_end, fraction in [(w, f) for w in options for f in (1., .5, 0.)]:
                decision = ("widen_station" if w_end > width + 1e-9 else
                            "hold_station" if w_end >= width - 1e-9 else "contract_station")
                dang = float(np.clip(dang_full * fraction, -cfg.search.yaw_rate_rad_s * cfg.period_s * .95,
                                     cfg.search.yaw_rate_rad_s * cfg.period_s * .95))
                c = self._candidate(actual, width, w_end, direction, dist, dang, direction, decision, dict(
                    profile=dict(first_station_m=float(stations[0]), last_station_m=float(stations[-1]),
                                 min_ahead_width_m=float(widths[ahead].min()) if ahead.any() else None,
                                 station_span_cap_m=float(w_target), pursuit_point=pursuit.tolist(),
                                 pairing="equal arc length",
                                 goal_axis_progress_m=float(dist * (direction @ goal_axis)))), nominal)
                bad = bridge_violations(g, c["tips"], cfg.dt_s, cfg)
                if bad:
                    rejected.update(bad)
                    continue
                if c["progress"] < .00025:
                    rejected["no_forward_progress"] += 1
                    continue
                candidates.append(c)
        candidates.sort(key=lambda c: (-round(c["w_end"], 4), -c["progress"]))
        return self._propose(trace, candidates, observed, rejected, goal_axis)

    def _wide_supported(self, pairs, width):
        """B20: both ends of a width-wide chord centred on each reference pair, along that pair's direction,
        and every chord_step_m point between them, have flow support (same evidence as the corridor search)."""
        pairs = np.asarray(pairs, float)
        u = pairs[:, 1] - pairs[:, 0]
        u /= np.maximum(np.linalg.norm(u, axis=1, keepdims=True), 1e-9)
        mid = pairs.mean(axis=1)
        t = np.linspace(-.5, .5, max(2, int(np.ceil(width / self.config.chord_step_m)) + 1))
        pts = mid[:, None, :] + (t[None, :, None] * width) * u[:, None, :]
        return bool(np.all(self._has_flow(pts.reshape(-1, 2))))

    def _blocked(self, states, observed):
        if super()._blocked(states, observed):
            return True
        if not self.config.seen_tips or getattr(self, "_supports", None) is None:
            return False
        tips = np.array([self.geometry.pair_from_state(x, 1) for x in states[1:]]).reshape(-1, 2)
        if not len(tips):
            return False
        unseen = ~self._has_flow(tips)
        if unseen.any() and len(self._visited):
            visited = np.asarray(self._visited)
            d = np.linalg.norm(tips[unseen, None, :] - visited[None], axis=2).min(axis=1)
            unseen[np.flatnonzero(unseen)[d <= self.config.seen_tip_tolerance_m]] = False
        if unseen.any():
            self._unseen_rejections = getattr(self, "_unseen_rejections", 0) + 1
            return True
        return False

    def plan(self, state, field, observed=None, *, goal, feedback_speed=None, history=None, **kwargs):
        if not hasattr(self, "_visited"):
            self._visited = []
        self._visited.extend(self.geometry.pair_from_state(state, 1).tolist())
        self._unseen_rejections = 0
        self._full_arms = None
        self._curve_chord = None
        self._section_fail = None
        trace, target = super().plan(state, field, observed, goal=goal, feedback_speed=feedback_speed,
                                     history=history, **kwargs)
        if self._curve_chord is not None:
            trace["curve_chord"] = self._curve_chord
        if self._section_fail is not None:
            trace["section_fail"] = self._section_fail
        if self.config.seen_tips:
            trace["unseen_tip_rejections"] = self._unseen_rejections
        return trace, target
