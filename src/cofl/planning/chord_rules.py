"""Chord tracker with the user's 2026-12-09 rules (docs/tasks/cofm-chordrules-20261209.md).

Every 0.2 s period, from the actual feedback state and the current frame only (no clearance / sweep / body check):
  R1 scan direction u = normalize((1 - t) h + t g), h = Arm1 heading, g = unit(COG -> goal), t = clip(1 - d / d0, 0, 1)
     (d = current, d0 = start goal distance). Stations every 1 cm along u from the COG up to d; the chord is the
     perpendicular of u through COG + s u + m n (n = left normal of u), length = actual Arm2/4 span W. Twin goals
     are unchanged (goal +/- W/2 along the COG->goal normal).
  R2 a pair qualifies when both end points have current-frame support and a defined field AND every 1 cm sample of
     the chord has current-frame support (visible, not occluded). Per station m = 0 first; otherwise the chord is
     shifted parallel, 1 cm at a time, AWAY from the side holding the unsupported samples (offset-weighted centroid),
     |m| <= 1 m; first qualifying chord wins; only if none, the other direction (recorded "fallback").
  R3 if the angle between an end point's field vector and the chord line is < a_min (60 deg), the chord is turned
     about its midpoint in 1 deg steps (left end smaller -> clockwise, right end smaller -> counter-clockwise; left
     is relative to u) until the triggering end's angle > a_target (80 deg) with the chord still qualifying (R2);
     max 90 deg, else the qualifying angle with the largest triggering-end angle ("incomplete").
  R4 execution "track": each actual tip follows the path [tip -> its chord point] + [streamline of the chord point
     in its own field, normalized Euler, 1 cm steps]; the period target is the point at arc d = speed * 0.2 s.
     ("transfer" = the old displacement transfer, kept for the ablation.)
The tip pair is converted to (COG, yaw, q) as before (q saturates at the mechanism travel). The history fallback
(no qualifying chord in the current frame) is inherited unchanged from cofl.planning.pure_flow.

User rules of 2026-12-10 (docs/tasks/cofm-cornerturn-20261210.md), switched on by rotate_rule="pivot" and
track_point="corner":
  K  tracking point = front-outer vertex of each Arm2/4 rotor's circumscribed square (square aligned with the body;
     vertex = rotor centre + r * outward arm axis + r * Arm1 heading). The two vertices are W apart, so the chord
     length is unchanged; the R1 scan starts at their midpoint (COG + r * heading; implementation choice). R4
     tracking, the history fallback and the inverse to (COG, yaw, q) all use these vertices.
  P  replaces R3. Per period, on the selected chord: inward angle beta_i = angle between end i's field vector and the
     chord direction pointing to the other end (0..180 deg; an outward-pointing vector is never small); pair angle
     gamma = angle between the two end vectors. Trigger 1: some beta_i < inward_min (20 deg) -> pivot = that end
     (the smaller if both). Trigger 2: gamma > pair_max (30 deg) -> pivot = the end with the smaller beta. Then the
     body stops advancing and turns in place about the pivot end's tracking point (q held): left end (Arm2 side)
     clockwise, right end (Arm4 side) counter-clockwise, i.e. away from the squeezed side,
     one rate-limited step per period, re-measured every period on that period's chord, until beta_pivot >
     release_inward (70 deg) AND gamma < pair_max. Implementation choices (recorded): at most spin_max (90 deg)
     per turn, then tracking resumes ("incomplete") and no new turn starts until the COG has moved spin_cooldown
     (0.10 m); a period without a qualifying chord continues a turn already started.

User rules of 2026-12-11 (docs/tasks/cofm-layered-20261211.md), each switched on separately:
  L  layered planning (layered=True). Level 0 = the basic forward search (R1, centred chord m = 0) followed by pure
     tracking (R4). Level 1 = the added search criteria: the R2 parallel shift and the P criteria. When level 1 is
     needed the body does not move for it (no in-place turn, no lateral push, no backing up): the planner re-selects
     the chord in planning only and the body then pure-tracks (R4) the final chord in the same period. P re-selection
     turns the chord about its offending end (left end clockwise, right end counter-clockwise, 1 deg steps, at most
     spin_max) until beta_pivot > release_inward and gamma < pair_max with the chord still qualifying (R2).
     Implementation choices (recorded): candidate chord ends may not lie behind their tracking points along Arm1
     (no_back); reselect_ahead_m continues the re-selection on centred chords further ahead along the scan axis
     (the nearest chord ahead without a P trigger, else turned about its own offending end); if nothing completes,
     reselect_incomplete="stop" stops safely (failure "reselect_incomplete": the body never moves on an unfinished
     re-selection; the scene and the history do not change while it stands) and the named variant "track" tracks
     the level-0 chord. Per period: level, rules, complete.
  S  span keep (span_keep=True). If the level-0 chord lies closer than span_keep_m (default: the period arc) ahead,
     tracking would leave the chord and follow the two streamlines, which converge in a doorway and shrink the span.
     If every centred chord from that station up to span_keep_m qualifies (R2), the chord at span_keep_m is used
     instead, so both tracking points move straight and the span is kept; otherwise the normal chord is tracked.
     Named variant span_keep_mode="project": the R4 targets are computed as usual; if they are closer than the span,
     they are spread symmetrically about their midpoint along their own direction back to the span, provided that
     W-wide pair qualifies as a chord (R2); otherwise the shrink is executed. Flow steering (midpoint, direction) is
     kept; growth of the span is never blocked.
     span_keep_mode="width" (user rule S of 2026-12-11 evening, replaces the above): the R4 targets are computed as
     usual; if they are closer than the span W and, in the current fields, a W-wide chord that qualifies (R2, any
     lateral offset |m| <= offset_range) can still be found along the scan direction u, from the station of the moved
     midpoint up to span_keep_m further (None = up to the goal distance), the pair does not converge: it is spread
     symmetrically about its midpoint along its own direction back to W. Otherwise the shrink is executed.
     span_keep_mode="fwfs" (定宽前搜, user rule of 2026-12-11 night, replaces "width"): the R4 targets are computed as
     usual; if they are closer than W, both streamlines are integrated on from the targets (normalized Euler, equal
     arc steps). The convergence zone is where their gap is below W; it ends at the first step where the gap is back
     to W - fwfs_end_tol_m. If at every step from the targets to that end a W-wide chord centred on the streamline
     midpoint, along the line joining the two streamline points, qualifies (R2), the pair does not converge (spread
     back to W about its midpoint, as "width"); if a streamline stops first, the two cross, or the zone does not end before the goal
     distance + 0.5 m of arc, or any chord fails, the shrink is executed. Priority: lower than turning; in a period
     where P triggers, 定宽前搜 is skipped. Implementation choices: centred chords on the streamline midpoint (no
     lateral offset), arc step = arc_step_m, end tolerance fwfs_end_tol_m.

Each rule can be switched off (blend / chord_clear / rotate / execution) for the declared ablation G1-G4.
"""
from dataclasses import asdict, dataclass
import math

import numpy as np

from cofl.planning.pure_flow import PureFlowConfig, PureFlowTracker
from cofl.simulation.amb import AmbState, wrap_angle


@dataclass(frozen=True)
class ChordRulesConfig(PureFlowConfig):
    blend: bool = True
    chord_clear: bool = True
    rotate: bool = True
    a_min_deg: float = 60.
    a_target_deg: float = 80.
    rotate_step_deg: float = 1.
    rotate_max_deg: float = 90.
    chord_sample_m: float = .01
    execution: str = "track"
    # named diagnostic variant (not a user rule): "end" turns about the non-triggering end point instead of the midpoint
    pivot: str = "mid"
    # R3 version: "midpoint" = 12-09 chord turn; "pivot" = 12-10 stop-and-turn about the offending end (see module doc)
    rotate_rule: str = "midpoint"
    inward_min_deg: float = 20.
    pair_max_deg: float = 30.
    release_inward_deg: float = 70.
    spin_max_deg: float = 90.
    spin_cooldown_m: float = .10
    yaw_rate_rad_s: float = .8          # mirrors cofl.simulation.amb.advance
    # tracking point: "tip" = rotor outer edge on the Arm2/4 axis (12-09); "corner" = square vertex (12-10)
    track_point: str = "tip"
    # 12-11 rules (module doc): L layered planning, S span keep
    layered: bool = False
    no_back: bool = True
    reselect_ahead_m: float = 0.
    reselect_incomplete: str = "stop"   # "stop": safe stop (the body moves only after a completed re-selection); "track"
    span_keep: bool = False
    span_keep_m: float | None = None    # None -> the period arc speed * period
    span_keep_mode: str = "ahead"       # "ahead": straight to the chord span_keep_m ahead; "project": see project_span;
                                        # "width": see width_keep (user rule of 2026-12-11 evening)
                                        # "fwfs": 定宽前搜 fixed-width forward search, see fwfs_keep (user rule, 12-11 night)
    fwfs_end_tol_m: float = .01         # fwfs: the convergence zone ends where the streamline gap is back to W - tol
    # improve-20261212 named variant (default "blend" = R1 unchanged): "flow" takes the R1 scan direction from the
    # fields: u = unit(midpoint of the two tracking points' own streamline points at arc scan_look_m - their midpoint);
    # if either streamline cannot be integrated that far the R1 blend is used (recorded scan_source)
    scan_mode: str = "blend"
    scan_look_m: float = .5


def _rot(v, ang):
    c, s = math.cos(ang), math.sin(ang)
    return np.stack((c * v[..., 0] - s * v[..., 1], s * v[..., 0] + c * v[..., 1]), -1)


def _valid(v):
    return np.isfinite(v).all(-1) & (np.linalg.norm(np.nan_to_num(v), axis=-1) > 1e-9)


def _angle(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    c = a @ b / max(np.linalg.norm(a) * np.linalg.norm(b), 1e-12)
    return math.degrees(math.acos(float(np.clip(c, -1, 1))))


class ChordRulesTracker(PureFlowTracker):
    def __init__(self, geometry, config=ChordRulesConfig()):
        super().__init__(geometry, config)
        self.d0 = None
        self.spin = None
        self.cooldown_xy = None

    def reset(self, start_distance):
        self.d0 = float(start_distance)
        self.spin = None
        self.cooldown_xy = None

    # ----- K: tracking points -----
    def frame(self, state, goal):
        fr = super().frame(state, goal)
        h = self.geometry.arm_axes(state)[0]
        off = self.geometry.rotor_radius_24_m if self.config.track_point == "corner" else 0.
        fr.update(heading=h, track=fr["tips"] + off * h, origin=state.xy + off * h)
        return fr

    def state_from_track(self, pts, previous_yaw):
        pts = np.asarray(pts, float)
        if self.config.track_point == "corner":
            d = pts[1] - pts[0]                     # tips[0] = Arm4 side, tips[1] = Arm2 side: d runs along Arm2
            a2 = d / max(np.linalg.norm(d), 1e-12)
            h = np.array([a2[1], -a2[0]])           # Arm1 = Arm2 turned by -90 deg
            pts = pts - self.geometry.rotor_radius_24_m * h
        return self.state_from_tips(pts, previous_yaw)

    def _finish(self, state, fr, moved, rec):
        pts = fr["track"] + moved
        target, saturated, width = self.state_from_track(pts, state.yaw)
        rec.update(tip_displacement=moved.tolist(), moved_tips=pts.tolist(), moved_span_m=width,
                   span_saturated=bool(saturated), target_state=asdict(target), track_points=fr["track"].tolist())
        return target, rec

    # ----- R1 -----
    def scan(self, state, fr, fields=None):
        g = fr["axis"]
        h = self.geometry.arm_axes(state)[0]
        t = 1.
        if self.config.blend:
            d0 = self.d0 if self.d0 else fr["length"]
            t = float(np.clip(1 - fr["length"] / max(d0, 1e-9), 0, 1))
        u = (1 - t) * h + t * g
        if np.linalg.norm(u) < 1e-6:
            u = g
        u = u / np.linalg.norm(u)
        fr["scan_source"] = "blend"
        if self.config.scan_mode == "flow" and fields is not None:
            ends = []
            for i in range(2):
                path, ok = self.integrate(fr["track"][i], fields[i], self.config.scan_look_m)
                if ok and np.linalg.norm(path[-1] - path[0]) > .5 * self.config.scan_look_m:
                    ends.append(path[-1])
            if len(ends) == 2:
                v = (ends[0] + ends[1]) / 2 - fr["track"].mean(0)
                if np.linalg.norm(v) > 1e-6:
                    u = v / np.linalg.norm(v)
                    fr["scan_source"] = "flow"
        n = np.array([-u[1], u[0]])
        side = np.sign((fr["track"] - fr["origin"]) @ n)
        if side[0] == side[1]:
            side = fr["sigma"].copy()
        return u, n, side, t

    # ----- R2 -----
    def chord_samples(self, p0, p1):
        k = max(2, int(math.ceil(np.linalg.norm(p1 - p0) / self.config.chord_sample_m)) + 1)
        f = np.linspace(0, 1, k)
        return p0[..., None, :] + f[:, None] * (p1 - p0)[..., None, :]

    def qualifies(self, pts, fields, supported):
        """pts [K,2,2] -> bool [K]: both ends supported with a defined field and the whole chord supported."""
        K = len(pts)
        if K == 0:
            return np.zeros(0, bool)
        ok = supported(pts[:, 0]) & supported(pts[:, 1])
        if self.config.chord_clear and ok.any():
            idx = np.flatnonzero(ok)
            smp = self.chord_samples(pts[idx, 0], pts[idx, 1])
            ok[idx] = supported(smp.reshape(-1, 2)).reshape(smp.shape[:2]).all(1)
        if ok.any():
            idx = np.flatnonzero(ok)
            ok[idx] = _valid(fields[0](pts[idx, 0])) & _valid(fields[1](pts[idx, 1]))
        return ok

    def seed(self, state, fr, fields, supported):
        cfg = self.config
        u, n, side, t = self.scan(state, fr, fields)
        fr.update(scan_axis=u, scan_normal=n, scan_side=side, blend_t=t)
        half = fr["width"] / 2
        stations = np.arange(0., fr["length"] + 1e-9, cfg.station_step_m)
        k = int(round(cfg.offset_range_m / cfg.offset_step_m))
        steps = np.arange(-k, k + 1) * cfg.offset_step_m
        S, M = np.meshgrid(stations, steps, indexing="ij")
        centres = fr["origin"] + S[..., None] * u + M[..., None] * n
        ends = [centres + side[i] * half * n for i in range(2)]
        ends_ok = supported(ends[0].reshape(-1, 2)).reshape(S.shape) & supported(ends[1].reshape(-1, 2)).reshape(S.shape)
        checked = 0
        for si, s in enumerate(stations):
            if not cfg.chord_clear:          # old rule: nearest |m| among end-supported pairs with a defined field
                cand = np.flatnonzero(ends_ok[si])
                if len(cand) == 0:
                    continue
                cand = cand[np.argsort(np.abs(steps[cand]), kind="stable")]
                pts = np.stack((ends[0][si, cand], ends[1][si, cand]), 1)
                ok = self.qualifies(pts, fields, supported)
                checked += len(cand)
                if ok.any():
                    j = int(np.flatnonzero(ok)[0])
                    return dict(station_m=float(s), offset_m=float(steps[cand[j]]), points=pts[j],
                                candidates_checked=checked, shift="nearest")
                continue
            # R2: m = 0 first, then parallel shift away from the unsupported side
            c0 = fr["origin"] + s * u
            p0 = np.stack((c0 + side[0] * half * n, c0 + side[1] * half * n))[None]
            if self.qualifies(p0, fields, supported)[0]:
                return dict(station_m=float(s), offset_m=0., points=p0[0], candidates_checked=checked + 1, shift="none")
            checked += 1
            if not ends_ok[si].any():
                continue
            smp = self.chord_samples(p0[0, 0], p0[0, 1])
            lam = (smp - c0) @ n
            bad = ~supported(smp)
            for i in range(2):          # an end point with no defined field counts as blocked on its side
                if supported(p0[:, i])[0] and not _valid(fields[i](p0[:, i]))[0]:
                    bad[0 if i == 0 else -1] = True
            centroid = float(lam[bad].mean()) if bad.any() else 0.
            first = -np.sign(centroid) if centroid != 0 else 1.
            for direction, tag in ((first, "away"), (-first, "fallback")):
                cand = np.flatnonzero(ends_ok[si] & (np.sign(steps) == direction))
                cand = cand[np.argsort(np.abs(steps[cand]), kind="stable")]
                if len(cand) == 0:
                    continue
                pts = np.stack((ends[0][si, cand], ends[1][si, cand]), 1)
                ok = self.qualifies(pts, fields, supported)
                checked += len(cand)
                if ok.any():
                    j = int(np.flatnonzero(ok)[0])
                    return dict(station_m=float(s), offset_m=float(steps[cand[j]]), points=pts[j], candidates_checked=checked,
                                shift=tag, blocked_centroid_m=centroid)
        return None

    # ----- R3 -----
    @staticmethod
    def angles(pts, vecs):
        c = pts[1] - pts[0]
        c = c / max(np.linalg.norm(c), 1e-12)
        v = vecs / np.maximum(np.linalg.norm(vecs, axis=1, keepdims=True), 1e-12)
        return np.degrees(np.arccos(np.clip(np.abs(v @ c), 0, 1)))

    def turn(self, seed, fr, fields, supported):
        cfg = self.config
        pts = np.asarray(seed["points"], float)
        vec = np.stack((fields[0](pts[:1])[0], fields[1](pts[1:])[0]))
        alpha = self.angles(pts, vec)
        n = fr["scan_normal"]
        mid = pts.mean(0)
        left = int(np.argmax((pts - mid) @ n))
        info = dict(alpha_deg=alpha.tolist(), left_index=left, triggered=False)
        if alpha.min() >= cfg.a_min_deg:
            return pts, info
        trig = int(np.argmin(alpha))
        sign = -1. if trig == left else 1.          # left end smaller -> clockwise (negative), right -> ccw
        angs = np.arange(cfg.rotate_step_deg, cfg.rotate_max_deg + 1e-9, cfg.rotate_step_deg)
        pivot = mid if cfg.pivot == "mid" else pts[1 - trig]
        cand = np.stack([pivot + _rot(pts - pivot, math.radians(sign * a)) for a in angs])      # [K,2,2]
        ok = self.qualifies(cand, fields, supported)
        best, best_alpha, chosen = 0., alpha[trig], None
        for k in np.flatnonzero(ok):
            v = np.stack((fields[0](cand[k, :1])[0], fields[1](cand[k, 1:])[0]))
            a = self.angles(cand[k], v)
            if a[trig] > cfg.a_target_deg:
                chosen = (k, a)
                break
            if a[trig] > best_alpha:
                best, best_alpha, chosen_inc = float(angs[k]), a[trig], (k, a)
        info.update(triggered=True, trigger_index=trig, direction="cw" if sign < 0 else "ccw")
        if chosen is not None:
            k, a = chosen
            info.update(angle_deg=float(sign * angs[k]), alpha_after_deg=a.tolist(), complete=True)
            return cand[k], info
        if best > 0:
            k, a = chosen_inc
            info.update(angle_deg=float(sign * angs[k]), alpha_after_deg=a.tolist(), complete=False)
            return cand[k], info
        info.update(angle_deg=0., complete=False)
        return pts, info

    # ----- P: 12-10 stop-and-turn about the offending end -----
    @staticmethod
    def end_angles(pts, vecs):
        """Inward angle of each end (field vector vs chord direction toward the other end, 0..180 deg) and the angle
        between the two end vectors."""
        c = np.asarray(pts[1], float) - np.asarray(pts[0], float)
        return [_angle(vecs[0], c), _angle(vecs[1], -c)], _angle(vecs[0], vecs[1])

    def _spin_target(self, state, fr, rec):
        cfg, sp = self.config, self.spin
        pivot = fr["track"][sp["end"]]
        radius = float(np.linalg.norm(state.xy - pivot))
        step = cfg.yaw_rate_rad_s * cfg.period_s
        if radius > 1e-9:                     # the COG moves on a circle about the pivot: keep that chord within speed
            step = min(step, 2 * math.asin(min(1., cfg.speed_m_s * cfg.period_s / (2 * radius))))
        step = min(step, math.radians(max(cfg.spin_max_deg - sp["turned_deg"], 0.)))
        ang = sp["direction"] * step
        xy = pivot + _rot(state.xy - pivot, ang)
        target = AmbState(float(xy[0]), float(xy[1]), wrap_angle(state.yaw + ang), state.q)
        sp["turned_deg"] += math.degrees(step)
        rec.update(event="turn", end=sp["end"], criterion=sp["criterion"], direction="cw" if ang < 0 else "ccw",
                   step_deg=math.degrees(step), turned_deg=sp["turned_deg"], pivot=pivot.tolist())
        return target

    def spin_check(self, state, fr, pts, vecs):
        """-> (target state or None, record). None: no turn this period (track as usual)."""
        cfg = self.config
        rec = {}
        if pts is not None:
            inward, pair = self.end_angles(pts, vecs)
            rec.update(inward_deg=inward, pair_deg=pair)
        if self.spin is not None:
            sp = self.spin
            if pts is not None and inward[sp["end"]] > cfg.release_inward_deg and pair < cfg.pair_max_deg:
                rec.update(event="release", complete=True, end=sp["end"], turned_deg=sp["turned_deg"])
                self.spin = None
                return None, rec
            if sp["turned_deg"] >= cfg.spin_max_deg - 1e-9:
                rec.update(event="release", complete=False, end=sp["end"], turned_deg=sp["turned_deg"])
                self.spin, self.cooldown_xy = None, state.xy.copy()
                return None, rec
            return self._spin_target(state, fr, rec), rec
        if pts is None:
            return None, rec
        low = [i for i in (0, 1) if inward[i] < cfg.inward_min_deg]
        if not low and not pair > cfg.pair_max_deg:
            return None, rec
        if self.cooldown_xy is not None and np.linalg.norm(state.xy - self.cooldown_xy) < cfg.spin_cooldown_m:
            rec.update(event="cooldown")
            return None, rec
        self.cooldown_xy = None
        end = min(low, key=lambda i: inward[i]) if low else int(np.argmin(inward))
        # user rule: left end (Arm2 side, index 1, left of Arm1) -> clockwise, right end (Arm4) -> counter-clockwise,
        # i.e. turn away from the side whose vector is squeezed (opens beta for a forward-pointing vector)
        direction = -1. if end == 1 else 1.
        self.spin = dict(end=end, direction=direction, turned_deg=0., criterion=1 if low else 2)
        rec.update(trigger=True)
        return self._spin_target(state, fr, rec), rec

    # ----- R4 -----
    def track_target(self, tip, point, field, d):
        seg = point - tip
        L = float(np.linalg.norm(seg))
        if L >= d:
            return tip + seg / L * d, L
        path, _ = self.integrate(point, field, d - L)
        return path[-1], L

    # ----- S: span keep -----
    def centred(self, fr, s):
        c = fr["origin"] + s * fr["scan_axis"]
        half = fr["width"] / 2
        return np.stack((c + fr["scan_side"][0] * half * fr["scan_normal"], c + fr["scan_side"][1] * half * fr["scan_normal"]))

    def span_keep_chord(self, fr, seed, fields, supported):
        """-> (chord points, record) or (None, record): centred chord at span_keep_m if every centred chord from the
        selected station up to it qualifies."""
        cfg = self.config
        far = cfg.span_keep_m if cfg.span_keep_m is not None else cfg.speed_m_s * cfg.period_s
        s0 = float(seed["station_m"])
        if seed.get("shift", "none") != "none" or s0 >= far - 1e-9:
            return None, None
        st = np.arange(s0 + cfg.station_step_m, far + 1e-9, cfg.station_step_m)
        if len(st) == 0 or abs(st[-1] - far) > 1e-9:
            st = np.append(st, far)
        cand = np.stack([self.centred(fr, s) for s in st])
        ok = self.qualifies(cand, fields, supported)
        rec = dict(from_station_m=s0, to_station_m=float(far), kept=bool(ok.all()))
        if not ok.all():
            rec["first_failing_station_m"] = float(st[int(np.argmin(ok))])
            return None, rec
        return cand[-1], rec

    def project_span(self, fr, moved, fields, supported):
        pts = fr["track"] + moved
        dv = pts[1] - pts[0]
        raw = float(np.linalg.norm(dv))
        W = fr["width"]
        if raw >= W - 1e-4 or raw < 1e-9:
            return moved, None
        mid = pts.mean(0)
        kept = np.stack((mid - dv / raw * W / 2, mid + dv / raw * W / 2))
        ok = bool(self.qualifies(kept[None], fields, supported)[0])
        return (kept - fr["track"] if ok else moved), dict(mode="project", raw_span_m=raw, kept=ok)

    def width_keep(self, fr, moved, fields, supported):
        pts = fr["track"] + moved
        dv = pts[1] - pts[0]
        raw = float(np.linalg.norm(dv))
        W = fr["width"]
        if raw >= W - 1e-4 or raw < 1e-9:
            return moved, None
        cfg = self.config
        u, n, side = fr["scan_axis"], fr["scan_normal"], fr["scan_side"]
        s0 = max(0., float((pts.mean(0) - fr["origin"]) @ u))
        s1 = fr["length"] if cfg.span_keep_m is None else min(fr["length"], s0 + cfg.span_keep_m)
        k = int(round(cfg.offset_range_m / cfg.offset_step_m))
        steps = np.arange(-k, k + 1) * cfg.offset_step_m
        steps = steps[np.argsort(np.abs(steps), kind="stable")]
        found = None
        for s in np.arange(s0, s1 + 1e-9, cfg.station_step_m):
            c = fr["origin"] + s * u + steps[:, None] * n
            cand = np.stack((c + side[0] * W / 2 * n, c + side[1] * W / 2 * n), 1)
            pre = supported(cand[:, 0]) & supported(cand[:, 1])
            if not pre.any():
                continue
            idx = np.flatnonzero(pre)
            ok = self.qualifies(cand[idx], fields, supported)
            if ok.any():
                found = (float(s), float(steps[idx[int(np.flatnonzero(ok)[0])]]))
                break
        rec = dict(mode="width", raw_span_m=raw, kept=found is not None, search_from_m=s0, search_to_m=float(s1))
        if found is None:
            return moved, rec
        rec.update(found_station_m=found[0], found_offset_m=found[1])
        mid = pts.mean(0)
        kept = np.stack((mid - dv / raw * W / 2, mid + dv / raw * W / 2))
        return kept - fr["track"], rec

    def fwfs_keep(self, fr, moved, fields, supported):
        pts = fr["track"] + moved
        dv = pts[1] - pts[0]
        raw = float(np.linalg.norm(dv))
        W = fr["width"]
        if raw >= W - 1e-4 or raw < 1e-9:
            return moved, None
        cfg = self.config
        horizon = fr["length"] + .5
        paths = [self.integrate(pts[i], fields[i], horizon)[0] for i in range(2)]
        K = min(len(paths[0]), len(paths[1]))
        A, B = paths[0][:K], paths[1][:K]
        gap = np.linalg.norm(B - A, axis=1)
        crossed = np.flatnonzero(((B - A) @ (dv / raw)) <= 0)        # the two streamlines swapped sides
        back = np.flatnonzero(gap >= W - cfg.fwfs_end_tol_m)
        if len(crossed):
            back = back[back < crossed[0]]
        rec = dict(mode="fwfs", raw_span_m=raw, steps=int(K), min_gap_m=float(gap.min()))
        if len(back) == 0:
            full = int(round(horizon / cfg.arc_step_m)) + 1
            rec.update(kept=False, reason="crossed" if len(crossed) else "zone_not_ended" if K >= full else "stream_stopped")
            return moved, rec
        end = int(back[0])
        mid = (A[:end + 1] + B[:end + 1]) / 2
        e = B[:end + 1] - A[:end + 1]
        e = e / np.maximum(np.linalg.norm(e, axis=1, keepdims=True), 1e-12)
        cand = np.stack((mid - e * W / 2, mid + e * W / 2), 1)
        ok = self.qualifies(cand, fields, supported)
        w = int(np.argmin(gap[:end + 1]))
        rec.update(zone_end_arc_m=float(end * cfg.arc_step_m), kept=bool(ok.all()), waist_arc_m=float(w * cfg.arc_step_m),
                   waist_chord=np.round(cand[w], 4).tolist(), zone_chords=np.round(cand[::5], 4).tolist())   # diagnostics
        if not ok.all():
            rec.update(reason="chord_failed", first_fail_arc_m=float(int(np.argmin(ok)) * cfg.arc_step_m))
            return moved, rec
        m0 = pts.mean(0)
        kept = np.stack((m0 - dv / raw * W / 2, m0 + dv / raw * W / 2))
        return kept - fr["track"], rec

    # ----- L: planning-only re-selection -----
    def _forward_ok(self, cand, fr):
        if not self.config.no_back:
            return np.ones(len(cand), bool)
        h = fr["heading"]
        return (((cand - fr["track"][None]) @ h) >= -1e-9).all(1)

    def _vecs(self, cand, fields):
        return np.stack((fields[0](cand[:, 0]), fields[1](cand[:, 1])), 1)

    def p_trigger(self, inward, pair):
        cfg = self.config
        low = [i for i in (0, 1) if inward[i] < cfg.inward_min_deg]
        if low:
            return min(low, key=lambda i: inward[i]), 1
        if pair > cfg.pair_max_deg:
            return int(np.argmin(inward)), 2
        return None, None

    def reselect(self, pts, end, fr, fields, supported):
        """Turn the chord about its end `end` in planning only (left end index 1 clockwise, right end ccw) -> first
        qualifying, forward candidate with beta_end > release and gamma < pair_max; None if none."""
        cfg = self.config
        sign = -1. if end == 1 else 1.
        angs = np.arange(cfg.rotate_step_deg, cfg.spin_max_deg + 1e-9, cfg.rotate_step_deg)
        pivot = pts[end]
        cand = np.stack([pivot + _rot(pts - pivot, math.radians(sign * a)) for a in angs])
        idx = np.flatnonzero(self._forward_ok(cand, fr))
        idx = idx[self.qualifies(cand[idx], fields, supported)]
        if len(idx) == 0:
            return None, dict(candidates=0)
        vec = self._vecs(cand[idx], fields)
        best = None
        for j, k in enumerate(idx):
            inward, pair = self.end_angles(cand[k], vec[j])
            if inward[end] > cfg.release_inward_deg and pair < cfg.pair_max_deg:
                return cand[k], dict(candidates=len(idx), angle_deg=float(sign * angs[k]), inward_deg=inward, pair_deg=pair)
            if best is None or inward[end] > best[1]:
                best = (k, inward[end], pair)
        return None, dict(candidates=len(idx), best_angle_deg=float(sign * angs[best[0]]), best_inward_deg=best[1],
                          best_pair_deg=best[2])

    def plan_layered(self, state, goal, fields, supported, history=None):
        cfg = self.config
        fr = self.frame(state, goal)
        d = cfg.speed_m_s * cfg.period_s
        rec = dict(width_m=fr["width"], twins=fr["twins"].tolist(), goal_distance_m=fr["length"], arc_m=d,
                   track_points=fr["track"].tolist())
        seed = self.seed(state, fr, fields, supported)
        rec.update(scan_axis=fr["scan_axis"].tolist(), blend_t=fr["blend_t"], scan_source=fr.get("scan_source"))
        if seed is not None:
            pts = np.asarray(seed["points"], float)
            seed_rec = dict(seed, points=seed["points"].tolist())
            layer = dict(level=0, rules=[], body_still=False, complete=None)
            if seed.get("shift", "none") != "none":
                layer.update(level=1, rules=["shift_" + seed["shift"]], complete=True, body_still=True)
            if cfg.span_keep and cfg.span_keep_mode == "ahead":
                kept, srec = self.span_keep_chord(fr, seed, fields, supported)
                if srec is not None:
                    rec["span_keep"] = srec
                if kept is not None:
                    pts = kept
                    layer["rules"].append("span_keep")
            if cfg.rotate and cfg.rotate_rule == "pivot":
                vecs = self._vecs(pts[None], fields)[0]
                inward, pair = self.end_angles(pts, vecs)
                end, crit = self.p_trigger(inward, pair)
                layer.update(inward_deg=inward, pair_deg=pair)
                if end is not None:
                    new, info = self.reselect(pts, end, fr, fields, supported)
                    stage = "pivot"
                    if new is None and cfg.reselect_ahead_m > 0:
                        s0 = float(seed["station_m"])
                        for s in np.arange(s0 + cfg.station_step_m, s0 + cfg.reselect_ahead_m + 1e-9, cfg.station_step_m):
                            c = self.centred(fr, s)
                            if not (self._forward_ok(c[None], fr)[0] and self.qualifies(c[None], fields, supported)[0]):
                                continue
                            inw, pr = self.end_angles(c, self._vecs(c[None], fields)[0])
                            e2, _ = self.p_trigger(inw, pr)
                            if e2 is None:
                                new, info, stage = c, dict(station_m=float(s), inward_deg=inw, pair_deg=pr), "ahead"
                                break
                            new, info2 = self.reselect(c, e2, fr, fields, supported)
                            if new is not None:
                                info, stage = dict(info2, station_m=float(s), end=e2), "ahead_pivot"
                                break
                    layer.update(level=1, body_still=True, complete=new is not None)
                    layer["rules"].append(f"P{crit}")
                    rec["reselect"] = dict(info, end=end, criterion=crit, stage=stage if new is not None else None)
                    if new is not None:
                        pts = new
                    elif cfg.reselect_incomplete == "stop":
                        rec.update(layer=layer, mode="none", failure="reselect_incomplete", seed=seed_rec, chord=pts.tolist())
                        return None, rec
            rec["layer"] = layer
            previews = [self.integrate(pts[i], fields[i], cfg.preview_arc_m)[0].tolist() for i in range(2)]
            moved, gaps = [], []
            for i in range(2):
                target, gap = self.track_target(fr["track"][i], pts[i], fields[i], d)
                moved.append(target - fr["track"][i]); gaps.append(gap)
            moved = np.array(moved)
            turning = any(r.startswith("P") for r in layer["rules"])
            if cfg.span_keep and cfg.span_keep_mode == "fwfs" and turning:
                rec["span_keep"] = dict(mode="fwfs", skipped="turning")
            elif cfg.span_keep and cfg.span_keep_mode in ("project", "width", "fwfs"):
                keep = dict(project=self.project_span, width=self.width_keep, fwfs=self.fwfs_keep)[cfg.span_keep_mode]
                moved, srec = keep(fr, moved, fields, supported)
                if srec is not None:
                    rec["span_keep"] = srec
                    if srec["kept"]:
                        layer["rules"].append("span_keep")
            rec.update(mode="current", seed=seed_rec, chord=pts.tolist(), preview=previews, tip_to_chord_m=gaps)
            return self._finish(state, fr, moved, rec)
        if cfg.history_fallback and history is not None:
            moved = []
            for i in range(2):
                field = history(i)
                if field is None:
                    break
                path, ok = self.integrate(fr["track"][i], field, d)
                if not ok:
                    break
                moved.append(path[-1] - path[0])
            if len(moved) == 2:
                rec.update(mode="history", layer=dict(level=0, rules=["history"], body_still=False, complete=None))
                return self._finish(state, fr, np.array(moved), rec)
        rec.update(mode="none", failure="no_seed")
        return None, rec

    def plan(self, state, goal, fields, supported, history=None):
        cfg = self.config
        if cfg.layered:
            return self.plan_layered(state, goal, fields, supported, history)
        fr = self.frame(state, goal)
        d = cfg.speed_m_s * cfg.period_s
        rec = dict(width_m=fr["width"], twins=fr["twins"].tolist(), goal_distance_m=fr["length"], arc_m=d,
                   track_points=fr["track"].tolist())
        seed = self.seed(state, fr, fields, supported)
        rec.update(scan_axis=fr["scan_axis"].tolist(), blend_t=fr["blend_t"])
        spin_rule = cfg.rotate and cfg.rotate_rule == "pivot"
        if seed is not None:
            pts = np.asarray(seed["points"], float)
            if cfg.span_keep and cfg.span_keep_mode == "ahead":
                kept, srec = self.span_keep_chord(fr, seed, fields, supported)
                if srec is not None:
                    rec["span_keep"] = srec
                if kept is not None:
                    pts = kept
            if cfg.rotate and cfg.rotate_rule == "midpoint":
                pts, rot = self.turn(seed, fr, fields, supported)
                rec["rotation"] = rot
            previews = [self.integrate(pts[i], fields[i], cfg.preview_arc_m)[0].tolist() for i in range(2)]
            seed_rec = dict(seed, points=seed["points"].tolist())
            if spin_rule:
                vecs = [fields[0](pts[:1])[0], fields[1](pts[1:])[0]]
                target, sp = self.spin_check(state, fr, pts, vecs)
                rec["spin"] = sp
                if target is not None:
                    rec.update(mode="spin", seed=seed_rec, chord=pts.tolist(), preview=previews)
                    return target, rec
            moved, gaps = [], []
            for i in range(2):
                if cfg.execution == "track":
                    target, gap = self.track_target(fr["track"][i], pts[i], fields[i], d)
                    moved.append(target - fr["track"][i]); gaps.append(gap)
                else:
                    path, ok = self.integrate(pts[i], fields[i], d)
                    if not ok:
                        break
                    moved.append(path[-1] - path[0])
            if len(moved) == 2:
                moved = np.array(moved)
                if cfg.span_keep and cfg.span_keep_mode in ("project", "width"):
                    keep = self.project_span if cfg.span_keep_mode == "project" else self.width_keep
                    moved, srec = keep(fr, moved, fields, supported)
                    if srec is not None:
                        rec["span_keep"] = srec
                rec.update(mode="current", seed=seed_rec, chord=pts.tolist(), preview=previews, tip_to_chord_m=gaps or None)
                return self._finish(state, fr, moved, rec)
            rec["seed_integration_failed"] = True
        elif spin_rule and self.spin is not None:
            target, sp = self.spin_check(state, fr, None, None)
            rec["spin"] = sp
            if target is not None:
                rec.update(mode="spin")
                return target, rec
        if cfg.history_fallback and history is not None:
            moved = []
            for i in range(2):
                field = history(i)
                if field is None:
                    break
                path, ok = self.integrate(fr["track"][i], field, d)
                if not ok:
                    break
                moved.append(path[-1] - path[0])
            if len(moved) == 2:
                rec.update(mode="history")
                return self._finish(state, fr, np.array(moved), rec)
        rec.update(mode="none", failure="no_seed" if seed is None else "integration_failed")
        return None, rec
