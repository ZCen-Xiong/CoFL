"""Known-free space for the measured planner check (overnight-20261205, B5; implementation choice).

The measured map (ObservedSurfaces) only stores depth hits, so space the camera never looked at counts as
free. Dev evidence 2026-12-04 23:15 JST: 6/7 truth vetoes were an Arm2/4 rotor touching a surface at about
90 deg to the camera axis that was never inside the +/-45 deg view. Here a body point may only be in space
that is known to be free: either inside a camera frustum in front of the first 15-25 cm depth hit of its
column, or inside the body footprint of an occupied pose (start, pre-roll approach, executed sub-steps).
Truth is not used.
"""
import numpy as np

from cofl.planning.wide_streamline_guidance import ObservedSurfaces
from cofl.simulation.amb import AmbState


class KnownFreeSurfaces(ObservedSurfaces):
    def __init__(self, max_frames=18, *, origin, cell=.01, extent_m=12., ray_margin_m=.01):
        super().__init__(max_frames)
        self.cell = float(cell)
        self.n = int(round(2 * extent_m / cell))
        self.origin = np.asarray(origin, float) - extent_m
        self.free = np.zeros((self.n, self.n), bool)
        self.ray_margin_m = float(ray_margin_m)

    def _cells(self, points):
        ij = np.floor((np.asarray(points, float) - self.origin) / self.cell).astype(int)
        inside = ((ij >= 0) & (ij < self.n)).all(axis=1)
        return ij, inside

    def _mark(self, points):
        ij, inside = self._cells(points)
        self.free[ij[inside, 0], ij[inside, 1]] = True

    def known(self, points):
        ij, inside = self._cells(points)
        out = np.zeros(len(ij), bool)
        out[inside] = self.free[ij[inside, 0], ij[inside, 1]]
        return out

    def update(self, depth, valid, xy, heading, cell=.025):
        count = super().update(depth, valid, xy, heading, cell)
        self.observe_free(depth, valid, xy, heading)
        return count

    def observe_free(self, depth, valid, xy, heading):
        h, w = depth.shape
        ok = valid & np.isfinite(depth) & (depth > .05)
        rows = np.arange(h)[:, None]
        from cofl.planning.wide_streamline_guidance import SENSING
        z = SENSING['camera_height_m'] - (rows + .5 - h / 2) * np.where(ok, depth, 0.) / (w / 2)
        band = ok & (depth < 4.) & (z >= SENSING['band_min_m']) & (z <= SENSING['band_max_m'])
        hit = np.where(band, depth, np.inf).min(axis=0)
        # No band hit in a column: the horizon row (exactly the 20 cm plane) bounds the free range.
        horizon = depth[h // 2 - 1:h // 2 + 1]
        hok = ok[h // 2 - 1:h // 2 + 1]
        hz = np.where(hok, horizon, np.inf).min(axis=0)
        reach = np.where(np.isfinite(hit), hit, np.minimum(hz, 4.))
        reach = np.where(np.isfinite(reach), reach, 0.) - self.ray_margin_m
        u = np.arange(w)
        lateral = -(u + .5 - w / 2) / (w / 2)            # per unit forward distance
        c, s = np.cos(heading), np.sin(heading)
        steps = np.arange(0., 4.0 + 1e-9, self.cell / 2)
        for k in np.flatnonzero(reach > 0):
            f = steps[steps <= reach[k]]
            local = np.stack((f, f * lateral[k]), axis=1)
            norm = np.sqrt(1 + lateral[k] ** 2)
            local = local[np.linalg.norm(local, axis=1) <= reach[k] * norm]
            world = local @ np.array([[c, s], [-s, c]]) + xy
            self._mark(world)

    def mark_body(self, geometry, state):
        self._mark(body_points(geometry, state, fill=True))

    def swept_lower_bounds(self, geometry, start, targets):
        base = super().swept_lower_bounds(geometry, start, targets)
        out = np.array(base, float)
        for i, t in enumerate(targets):
            for fraction in np.linspace(0, 1, 5)[1:]:
                st = AmbState(start.x + fraction * (t.x - start.x), start.y + fraction * (t.y - start.y),
                              start.yaw + fraction * np.arctan2(np.sin(t.yaw - start.yaw), np.cos(t.yaw - start.yaw)),
                              start.q + fraction * (t.q - start.q))
                if not self.known(body_points(geometry, st)).all():
                    out[i] = min(out[i], -1.)
                    break
        return out


def body_points(geometry, state, fill=False):
    """Outline (or filled) samples of the hub, the four arms and the four rotor discs."""
    ang = state.yaw + geometry.arm1_axis_offset_rad + np.arange(4) * np.pi / 2
    arms = geometry.e0_m + state.q * np.array([1, -1, 1, -1])
    radii = [geometry.rotor_radius_13_m, geometry.rotor_radius_24_m] * 2
    xy = np.array([state.x, state.y])
    pts = []
    circle = np.linspace(0, 2 * np.pi, 72, endpoint=False)
    unit = np.stack((np.cos(circle), np.sin(circle)), axis=1)
    rings = np.linspace(0, 1, 13)[1:] if fill else (1.,)
    for k in range(4):
        d = np.array([np.cos(ang[k]), np.sin(ang[k])])
        n = np.array([-d[1], d[0]])
        end = xy + arms[k] * d
        line = xy + np.linspace(0, 1, 50)[:, None] * (end - xy)
        for off in ((-.025, -.0125, 0., .0125, .025) if fill else (-.025, .025)):
            pts.append(line + off * n)
        for r in rings:
            pts.append(end + r * radii[k] * unit)
        if fill:
            pts.append(end[None])
    for r in rings:
        pts.append(xy + r * geometry.body_radius_m * unit)
    pts.append(xy[None])
    return np.concatenate(pts)
