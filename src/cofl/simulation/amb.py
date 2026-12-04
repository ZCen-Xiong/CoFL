"""One-DoF AMREBA planar kinematics and explicit full-proxy collision checks.

Kinematic equations follow docs/repository-context.md section 9 (paper-derived,
not a calibrated CAD model). Body, arms and rotor housings are capsule/disc
proxies. No inertia, thrust allocation, roll, pitch or tilted rotors are modeled.
The obstacle callback must give a 1-Lipschitz signed clearance in metres at
the relevant height band. Ground navmesh alone is not a 3-D collision oracle.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
import math
from typing import Callable

import numpy as np


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class AmbState:
    x: float
    y: float
    yaw: float = 0.0
    q: float = 0.0

    def __post_init__(self):
        if not all(math.isfinite(v) for v in (self.x, self.y, self.yaw, self.q)):
            raise ValueError("AMB state must be finite")

    @property
    def xy(self):
        return np.array([self.x, self.y], dtype=float)


@dataclass(frozen=True)
class AmbGeometry:
    e0_m: float = .30
    q_limit_m: float = .10
    arm_radius_m: float = .025
    body_radius_m: float = .09
    # .77/.80m neutral outer spans reproduce the documented approximate values.
    rotor_radius_13_m: float = .085
    rotor_radius_24_m: float = .10
    arm1_axis_offset_rad: float = 0.0
    camera_body_yaw_rad: float = math.pi / 4
    camera_height_m: float = .20
    body_height_m: float = .10

    def __post_init__(self):
        if not all(math.isfinite(v) for v in asdict(self).values()):
            raise ValueError("Geometry values must be finite")
        positive = (self.e0_m, self.q_limit_m, self.arm_radius_m,
                    self.body_radius_m, self.rotor_radius_13_m,
                    self.rotor_radius_24_m, self.camera_height_m, self.body_height_m)
        if min(positive) <= 0 or self.q_limit_m >= self.e0_m:
            raise ValueError("Invalid positive dimensions or q limits")

    def validate(self, state: AmbState):
        if abs(state.q) > self.q_limit_m + 1e-10:
            raise ValueError("q exceeds the coupled mechanism travel")

    def lengths(self, q: float):
        self.validate(AmbState(0, 0, q=q))
        return self.e0_m + np.array([q, -q, q, -q])

    def arm_axes(self, state: AmbState):
        angles = state.yaw + self.arm1_axis_offset_rad + np.arange(4) * math.pi / 2
        return np.column_stack((np.cos(angles), np.sin(angles)))

    def rotor_centers(self, state: AmbState):
        return state.xy + self.arm_axes(state) * self.lengths(state.q)[:, None]

    def outer_spans(self, q: float):
        """Spans along Arm1/3 and Arm2/4, not an arbitrary-direction width."""
        self.lengths(q)
        return np.array([2*(self.e0_m+q+self.rotor_radius_13_m),
                         2*(self.e0_m-q+self.rotor_radius_24_m)])

    def widest_pair(self, state: AmbState):
        """Return the actual maximum-diameter opposite pair of this proxy.

        Equality occurs at q=.0075m with these default housing radii. Compressing
        a selected axis to .60m expands the orthogonal axis to .97m: selected
        narrow-axis endpoints are then NOT the widest body points.
        """
        spans = self.outer_spans(state.q)
        pair = int(np.argmax(spans))
        return dict(pair=pair, span_m=float(spans[pair]), spans_m=spans.tolist(),
                    endpoints=self.pair_from_state(state, pair).tolist(),
                    tied=bool(abs(spans[0]-spans[1]) < 1e-9))

    def directional_width(self, state: AmbState, direction):
        axis = np.asarray(direction, dtype=float)
        if axis.shape != (2,) or not np.isfinite(axis).all() or np.linalg.norm(axis) == 0:
            raise ValueError("Finite nonzero XY direction required")
        axis /= np.linalg.norm(axis)
        low, high = math.inf, -math.inf
        for _, a, b, radius in self.parts(state):
            support = np.array([a@axis, b@axis])
            low, high = min(low, support.min()-radius), max(high, support.max()+radius)
        return float(high-low)

    def parts(self, state: AmbState):
        """Every modeled solid as (name, capsule endpoint A, endpoint B, radius)."""
        centers = self.rotor_centers(state)
        result = [("central_body", state.xy, state.xy, self.body_radius_m)]
        for i, endpoint in enumerate(centers):
            result.append((f"arm_{i+1}", state.xy, endpoint, self.arm_radius_m))
            radius = self.rotor_radius_13_m if i % 2 == 0 else self.rotor_radius_24_m
            result.append((f"rotor_{i+1}", endpoint, endpoint, radius))
        return result

    def pair_from_state(self, state: AmbState, pair: int = 0):
        if pair not in (0, 1):
            raise ValueError("pair=0 is Arm1/3; pair=1 is Arm2/4")
        axis = self.arm_axes(state)[pair]
        half = self.outer_spans(state.q)[pair] / 2
        return np.array([state.xy - half*axis, state.xy + half*axis])

    def state_from_pair(self, endpoints, *, pair=0, previous_yaw=None):
        """Inverse geometry; the other arm pair is coupled, never independently set."""
        if pair not in (0, 1):
            raise ValueError("Invalid arm pair")
        points = np.asarray(endpoints, dtype=float)
        if points.shape != (2, 2) or not np.isfinite(points).all():
            raise ValueError("Expected two finite XY endpoints")
        direction = points[1] - points[0]
        width = float(np.linalg.norm(direction))
        if width <= 0:
            raise ValueError("Distinct endpoints required")
        radius = self.rotor_radius_13_m if pair == 0 else self.rotor_radius_24_m
        q = (width/2 - radius - self.e0_m) * (1 if pair == 0 else -1)
        yaw = math.atan2(direction[1], direction[0])-self.arm1_axis_offset_rad-pair*math.pi/2
        if previous_yaw is not None:
            # Opposite endpoints are symmetric; use the nearest equivalent yaw.
            yaw = previous_yaw + .5*wrap_angle(2*(yaw-previous_yaw))
        center = points.mean(axis=0)
        state = AmbState(*center, wrap_angle(yaw), q)
        self.validate(state)
        return state

    def camera_pose(self, state: AmbState):
        self.validate(state)
        return dict(position_xy=state.xy.tolist(), height_m=self.camera_height_m,
                    heading_rad=wrap_angle(state.yaw+self.camera_body_yaw_rad),
                    mount="body-fixed; yaw independent of q")

    def description(self):
        return dict(parameters=asdict(self),
            kinematics="e1=e3=e0+q; e2=e4=e0-q; arms translate on fixed axes",
            calibration="paper-derived equations; explicit uncalibrated capsule/disc proxy",
            camera_aligned_with_arm1=abs(wrap_angle(self.camera_body_yaw_rad-self.arm1_axis_offset_rad))<1e-9,
            excluded=["inertia", "aerodynamics", "rotor tilt", "contact tools", "CAD mesh",
                      "roll/pitch", "vertical obstacle validation without a height-band oracle"])


def clearance_report(geometry: AmbGeometry, state: AmbState,
                     point_clearance: Callable, spacing_m=.005):
    """Conservative Lipschitz clearance lower bounds for all 9 proxy parts.

    Centerline samples cover each segment with radius <= half sample spacing.
    Subtracting this covering radius and the capsule radius gives a lower bound.
    This does not certify unmodeled hardware or an inaccurate obstacle callback.
    """
    if not math.isfinite(spacing_m) or spacing_m <= 0:
        raise ValueError("Positive collision sampling spacing required")
    per_part, batches, metadata = {}, [], []
    for name, a, b, radius in geometry.parts(state):
        length = float(np.linalg.norm(b-a))
        intervals = max(1, math.ceil(length/spacing_m))
        points = np.linspace(a, b, intervals+1)
        batches.append(points)
        metadata.append((name, len(points), radius, length/(2*intervals)))
    points = np.concatenate(batches)
    values = np.asarray(point_clearance(points), dtype=float)
    if values.shape != (len(points),) or not np.isfinite(values).all():
        raise ValueError("Clearance callback must return finite [N] values")
    offset = 0
    for name, count, radius, covering_radius in metadata:
        per_part[name] = float(values[offset:offset+count].min()-radius-covering_radius)
        offset += count
    return dict(clearance_lower_bound_m=min(per_part.values()), parts=per_part,
                limiting_part=min(per_part, key=per_part.get), spacing_m=spacing_m,
                scope="all modeled planar solids; requires height-band obstacle oracle")


def advance(geometry: AmbGeometry, state: AmbState, target: AmbState, *, dt=.2,
            speed_m_s=.2, yaw_rate_rad_s=.8, q_rate_m_s=.125):
    """Rate-limited geometric execution only; no acceleration or physical dynamics."""
    geometry.validate(state)
    geometry.validate(target)
    if min(dt, speed_m_s, yaw_rate_rad_s, q_rate_m_s) <= 0:
        raise ValueError("Execution period and rate limits must be positive")
    offset = target.xy-state.xy
    length = float(np.linalg.norm(offset))
    position = state.xy+offset*min(1., speed_m_s*dt/max(length, 1e-15))
    yaw = wrap_angle(state.yaw+np.clip(wrap_angle(target.yaw-state.yaw),
                                     -yaw_rate_rad_s*dt, yaw_rate_rad_s*dt))
    q = state.q+float(np.clip(target.q-state.q, -q_rate_m_s*dt, q_rate_m_s*dt))
    return AmbState(*position, yaw, q)


def transition_clearance_report(geometry, start, end, point_clearance, *, spacing_m=.005):
    """Conservative transition check using a bound on each material point's motion."""
    geometry.validate(start)
    geometry.validate(end)
    dyaw = wrap_angle(end.yaw-start.yaw)
    max_radius = geometry.e0_m+geometry.q_limit_m+max(
        geometry.rotor_radius_13_m, geometry.rotor_radius_24_m)
    motion_bound = float(np.linalg.norm(end.xy-start.xy))+abs(end.q-start.q)+max_radius*abs(dyaw)
    count = max(1, math.ceil(motion_bound/spacing_m))
    reports = []
    for fraction in np.linspace(0, 1, count+1):
        xy = start.xy+fraction*(end.xy-start.xy)
        state = AmbState(*xy, start.yaw+fraction*dyaw, start.q+fraction*(end.q-start.q))
        reports.append(clearance_report(geometry, state, point_clearance, spacing_m))
    bound = min(r['clearance_lower_bound_m'] for r in reports)-motion_bound/(2*count)
    return dict(clearance_lower_bound_m=bound, samples=count+1,
                temporal_covering_radius_m=motion_bound/(2*count),
                limiting_sample=int(np.argmin([r['clearance_lower_bound_m'] for r in reports])))
