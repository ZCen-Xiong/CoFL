"""Pure flow-following chord tracker (flowturn-20261207; user rule, no morphology-specific checks).

Every 0.2 s period, from the actual feedback state only:
  1. twin goals g_i = g + sigma_i * (W / 2) * n, W = actual Arm2/4 outer span, n = normal of the COG->goal line,
     sigma_i = side of tip i (user rule);
  2. seed (user rule): scan perpendiculars of the COG->goal line forward from the COG in 1 cm stations up to the goal;
     on each perpendicular, candidate pairs are centre +/- (W / 2) n with the centre offset m in 1 cm steps; a pair
     qualifies when both points have flow in the CURRENT frame (inside the query support and a finite field value
     toward its own twin goal); the first perpendicular with a qualifying pair is used, and on it the pair whose
     midpoint is nearest the COG->goal line;
  3. each seed point is integrated in its own field (unit direction, fixed 1 cm arc steps) for the period arc length
     d = speed * 0.2 s, stopping early at the last point with flow (CoFL-S boundary rule); the resulting displacement of each seed point is applied to the matching actual tip
     (displacement transfer, the recorded main-experiment implementation choice);
  4. the moved tip pair is converted geometrically to (COG, yaw, q): midpoint, chord direction, span (only
     body-related input: the pair spacing equals the actual Arm2/4 span; q saturates at the mechanism travel);
  5. the simulator applies the actuator rate limits (cofl.simulation.amb.advance).
No collision, clearance, sweep or body-shape check is used for any decision. Contact is measured by the evaluator.

Named implementation choices (recorded per period):
  * history_fallback: when the current frame yields no qualifying pair, each actual tip is integrated directly in
    the newest earlier frame of this episode that supports it ("open look-back"; needed in the last ~0.4 m where
    the camera cone cannot hold a W-wide pair ahead of the COG before the goal). Off -> stop "no_seed".
"""
from dataclasses import dataclass, asdict
import math

import numpy as np

from cofl.simulation.amb import AmbState, wrap_angle


@dataclass(frozen=True)
class PureFlowConfig:
    station_step_m: float = .01
    offset_step_m: float = .01
    offset_range_m: float = 1.0
    arc_step_m: float = .01
    speed_m_s: float = .2
    period_s: float = .2
    preview_arc_m: float = .30
    history_fallback: bool = True
    history_frames: int = 25
    # Named diagnostic variant: "tip_local" integrates each ACTUAL tip in the newest frame (current first) whose
    # support holds it, and uses the seed-displacement transfer only for a tip no frame supports.
    execution: str = "transfer"


def _unit(v):
    n = np.linalg.norm(v, axis=-1, keepdims=True)
    return v / np.maximum(n, 1e-12), n[..., 0]


class PureFlowTracker:
    def __init__(self, geometry, config=PureFlowConfig()):
        self.geometry, self.config = geometry, config

    # ----- geometry helpers (no clearance) -----
    def frame(self, state, goal):
        g = self.geometry
        tips = g.pair_from_state(state, 1)
        width = float(np.linalg.norm(tips[1] - tips[0]))
        axis = np.asarray(goal, float) - state.xy
        length = float(np.linalg.norm(axis))
        axis = axis / max(length, 1e-12)
        normal = np.array([-axis[1], axis[0]])
        sigma = np.sign((tips - state.xy) @ normal)
        if sigma[0] == sigma[1]:          # degenerate (tips on the line): fix an order
            sigma = np.array([-1., 1.])
        twins = np.asarray(goal, float)[None] + sigma[:, None] * (width / 2) * normal[None]
        return dict(tips=tips, width=width, axis=axis, normal=normal, length=length, sigma=sigma, twins=twins)

    def state_from_tips(self, tips, previous_yaw):
        """Midpoint / chord direction / span -> AMB state; q saturates at the mechanism travel (recorded)."""
        g = self.geometry
        d = tips[1] - tips[0]
        width = float(np.linalg.norm(d))
        q = -(width / 2 - g.rotor_radius_24_m - g.e0_m)
        saturated = abs(q) > g.q_limit_m
        q = float(np.clip(q, -g.q_limit_m, g.q_limit_m))
        yaw = math.atan2(d[1], d[0]) - g.arm1_axis_offset_rad - math.pi / 2
        yaw = previous_yaw + .5 * wrap_angle(2 * (yaw - previous_yaw))
        c = tips.mean(axis=0)
        return AmbState(float(c[0]), float(c[1]), wrap_angle(yaw), q), saturated, width

    # ----- step 2: seed on the first qualifying perpendicular -----
    def seed(self, state, fr, fields, supported):
        cfg = self.config
        stations = np.arange(0., fr["length"] + 1e-9, cfg.station_step_m)
        offsets = np.arange(-cfg.offset_range_m, cfg.offset_range_m + 1e-9, cfg.offset_step_m)
        offsets = offsets[np.argsort(np.abs(offsets), kind="stable")]
        S, M = np.meshgrid(stations, offsets, indexing="ij")
        centres = state.xy + S[..., None] * fr["axis"] + M[..., None] * fr["normal"]
        half = (fr["width"] / 2) * fr["normal"]
        pts = [centres + fr["sigma"][i] * half for i in range(2)]
        ok = supported(pts[0].reshape(-1, 2)).reshape(S.shape) & supported(pts[1].reshape(-1, 2)).reshape(S.shape)
        checked = 0
        for si in np.flatnonzero(ok.any(axis=1)):
            cand = np.flatnonzero(ok[si])                       # already ordered by |m|
            p0, p1 = pts[0][si, cand], pts[1][si, cand]
            v0, v1 = fields[0](p0), fields[1](p1)
            checked += len(cand)
            good = np.isfinite(v0).all(1) & np.isfinite(v1).all(1) & \
                (np.linalg.norm(v0, axis=1) > 1e-9) & (np.linalg.norm(v1, axis=1) > 1e-9)
            if good.any():
                k = int(np.flatnonzero(good)[0])
                return dict(station_m=float(stations[si]), offset_m=float(offsets[cand[k]]),
                            points=np.stack((p0[k], p1[k])), candidates_checked=checked)
        return None

    # ----- step 3: integrate a point in one field -----
    def integrate(self, start, field, arc):
        """Fixed arc steps along the unit field direction; stops at the last point with flow (no extrapolation,
        CoFL-S boundary rule). Returns the path and whether at least one step was taken."""
        cfg = self.config
        p = np.asarray(start, float).copy()
        path = [p.copy()]
        done = 0.
        while done < arc - 1e-12:
            v = field(p[None])[0]
            if not np.isfinite(v).all() or np.linalg.norm(v) <= 1e-9:
                break
            step = min(cfg.arc_step_m, arc - done)
            p = p + v / np.linalg.norm(v) * step
            done += step
            path.append(p.copy())
        return np.array(path), len(path) > 1

    def plan(self, state, goal, fields, supported, history=None):
        """fields: [field toward twin 0, field toward twin 1] of the current frame (callables on [N,2]);
        supported: current-frame query support; history: callable(i) -> history field toward twin i or None."""
        cfg = self.config
        fr = self.frame(state, goal)
        d = cfg.speed_m_s * cfg.period_s
        rec = dict(width_m=fr["width"], twins=fr["twins"].tolist(), goal_distance_m=fr["length"], arc_m=d)
        seed = self.seed(state, fr, fields, supported)
        if cfg.execution == "tip_local" and history is not None:
            moved, sources = [], []
            for i in range(2):
                path, ok = self.integrate(fr["tips"][i], history(i), d)
                if ok:
                    moved.append(path[-1] - path[0]); sources.append("tip")
                    continue
                if seed is None:
                    break
                path, ok = self.integrate(seed["points"][i], fields[i], d)
                if not ok:
                    break
                moved.append(path[-1] - path[0]); sources.append("transfer")
            if len(moved) == 2:
                rec.update(mode="tip_local", tip_sources=sources,
                           seed=None if seed is None else dict(seed, points=seed["points"].tolist()))
                return self._finish(state, fr, np.array(moved), rec)
            rec.update(mode="none", failure="no_seed" if seed is None else "integration_failed")
            return None, rec
        if seed is not None:
            moved, previews = [], []
            for i in range(2):
                path, ok = self.integrate(seed["points"][i], fields[i], d)
                if not ok:
                    break
                moved.append(path[-1] - path[0])
                prev, _ = self.integrate(seed["points"][i], fields[i], cfg.preview_arc_m)
                previews.append(prev.tolist())
            if len(moved) == 2:
                rec.update(mode="current", seed=dict(seed, points=seed["points"].tolist()), preview=previews)
                return self._finish(state, fr, np.array(moved), rec)
            rec["seed_integration_failed"] = True
        if cfg.history_fallback and history is not None:
            moved = []
            for i in range(2):
                field = history(i)
                if field is None:
                    break
                path, ok = self.integrate(fr["tips"][i], field, d)
                if not ok:
                    break
                moved.append(path[-1] - path[0])
            if len(moved) == 2:
                rec.update(mode="history")
                return self._finish(state, fr, np.array(moved), rec)
        rec.update(mode="none", failure="no_seed" if seed is None else "integration_failed")
        return None, rec

    def _finish(self, state, fr, moved, rec):
        tips = fr["tips"] + moved
        target, saturated, width = self.state_from_tips(tips, state.yaw)
        rec.update(tip_displacement=moved.tolist(), moved_tips=tips.tolist(), moved_span_m=width,
                   span_saturated=bool(saturated), target_state=asdict(target))
        return target, rec
