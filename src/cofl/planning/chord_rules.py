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
    def scan(self, state, fr):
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
        u, n, side, t = self.scan(state, fr)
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

    def plan(self, state, goal, fields, supported, history=None):
        cfg = self.config
        fr = self.frame(state, goal)
        d = cfg.speed_m_s * cfg.period_s
        rec = dict(width_m=fr["width"], twins=fr["twins"].tolist(), goal_distance_m=fr["length"], arc_m=d,
                   track_points=fr["track"].tolist())
        seed = self.seed(state, fr, fields, supported)
        rec.update(scan_axis=fr["scan_axis"].tolist(), blend_t=fr["blend_t"])
        spin_rule = cfg.rotate and cfg.rotate_rule == "pivot"
        if seed is not None:
            pts = np.asarray(seed["points"], float)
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
                rec.update(mode="current", seed=seed_rec, chord=pts.tolist(), preview=previews, tip_to_chord_m=gaps or None)
                return self._finish(state, fr, np.array(moved), rec)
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
