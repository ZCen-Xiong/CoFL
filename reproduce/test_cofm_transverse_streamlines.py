"""Synthetic checks for the transverse-section CoF-M controller."""

import math

import numpy as np
import pytest

from cofl.planning.transverse_endpoint_flow import TransverseConfig, TransverseEndpointPlanner
from cofl.planning.transverse_span_fit import common_station_reference
from cofl.simulation.amb import AmbGeometry, AmbState, transition_clearance_report, wrap_angle


GEOMETRY = AmbGeometry(arm1_axis_offset_rad=math.pi / 4)
START = AmbState(0., 0., -math.pi / 4, .03)
GOAL = np.array([2., 0.])


def forward_support(points):
    """Front 90-degree sector used for synthetic non-rendered fields."""
    x, y = points.T
    return (x > .05) & (abs(y) <= x + 1e-10) & (np.linalg.norm(points, axis=1) <= 5.)


def straight(points):
    return np.tile([.65, 0.], (len(points), 1))


def taper(points):
    x, y = points.T
    strength = .65 * np.clip((x - .35) / .20, 0., 1.)
    return np.stack((np.full(len(points), .65), -strength * y), axis=1)


def asymmetry(points):
    x, y = points.T
    strength = np.clip((x - .35) / .20, 0., 1.)
    return np.stack((.65 + .35 * y, strength * (.08 - .30 * y)), axis=1)


def goal_relative_support(geometry, state, points):
    pose = geometry.camera_pose(state)
    heading = pose["heading_rad"]
    rotation = np.array([[math.cos(heading), -math.sin(heading)],
                         [math.sin(heading), math.cos(heading)]])
    return forward_support((points - state.xy) @ rotation)


def static_obstacle_clearance(points):
    """Signed minimum distance to an asymmetric disk pair."""
    centers = np.array([[1.10, -.55], [1.28, .54]])
    distances = np.linalg.norm(points[:, None, :] - centers, axis=2)
    return np.min(distances - np.array([.18, .17]), axis=1)


def straight_aperture_clearance(points):
    """Signed distance to two jamb boxes separated by an 86 cm opening."""
    centers = np.array([[.85, -1.215], [.85, 1.215]])
    half_extents = np.array([.05, .785])
    offsets = abs(points[:, None, :] - centers) - half_extents
    outside = np.linalg.norm(np.maximum(offsets, 0.), axis=-1)
    inside = np.minimum(np.max(offsets, axis=-1), 0.)
    return np.min(outside + inside, axis=1)


def verify_physical_prefix(initial, states, *, period_s=.2,
                           clearance=lambda points: np.full(len(points), 5.)):
    assert states
    dt = period_s / len(states)
    prev = initial
    for state in states:
        GEOMETRY.validate(state)
        translate = np.linalg.norm(state.xy - prev.xy)
        dyaw = abs(wrap_angle(state.yaw - prev.yaw))
        dq = abs(state.q - prev.q)
        assert translate <= .2 * dt + 1e-8
        assert dyaw <= .8 * dt + 1e-8
        assert 2 * dq <= .25 * dt + 1e-8
        assert translate + dq + .50 * dyaw <= .50 * dt + 1e-8
        sweep = transition_clearance_report(GEOMETRY, prev, state, clearance)
        assert sweep["clearance_lower_bound_m"] >= .02
        prev = state


def mask(field, support):
    def sample(points):
        return np.where(support(points)[:, None], field(points), np.nan)

    return sample


def test_first_supported_section_precedes_later_better_centered_section():
    planner = TransverseEndpointPlanner(GEOMETRY)

    def support(points):
        x, y = points.T
        return (x >= .60 - 1e-10) & ((x >= .90 - 1e-10) | ((y >= -.2400000001) & (y <= .5800000001)))

    endpoints, seed = planner.select_seed(START, GOAL, mask(straight, support))
    assert endpoints is not None
    assert seed["distance_m"] == pytest.approx(.60)
    assert np.asarray(endpoints)[:, 0] == pytest.approx([seed["distance_m"]] * 2)
    assert abs(seed["midpoint_offset_m"]) == pytest.approx(.13)
    assert endpoints.mean(axis=0)[1] == pytest.approx(.13)
    assert seed["width_m"] == pytest.approx(.74, abs=1e-8)
    assert np.linalg.norm(endpoints[1] - endpoints[0]) == pytest.approx(.74)
    assert np.all(support(endpoints))
    assert np.all(forward_support(endpoints))


def test_seed_rejects_views_narrower_than_reported_arm_span():
    planner = TransverseEndpointPlanner(GEOMETRY)
    field = mask(straight, lambda points: abs(points[:, 1]) < .36)
    endpoints, _ = planner.select_seed(START, GOAL, field)
    assert endpoints is None


def test_straight_near_goal_can_exhaust_all_transverse_sections():
    planner = TransverseEndpointPlanner(GEOMETRY)
    near_goal = np.array([.30, 0.])
    endpoints, trace = planner.select_seed(START, near_goal, straight)
    assert endpoints is None
    assert trace["status"] == "no_supported_transverse_seed"
    extension = TransverseEndpointPlanner(GEOMETRY, TransverseConfig(terminal_scan_extension_m=.45))
    endpoints, trace = extension.select_seed(START, near_goal, straight)
    assert endpoints is not None
    assert trace["distance_m"] == pytest.approx(.37)


def test_same_station_pairing_preserves_intersections_when_progress_differs():
    path = np.array([[[0., -.37], [0., .37]],
                     [[.04, -.35], [.015, .35]],
                     [[.08, -.33], [.065, .33]]])
    paired = common_station_reference(path, np.array([1., 0.]))
    np.testing.assert_allclose(paired[:, 0, 0], paired[:, 1, 0], atol=1e-12)
    np.testing.assert_allclose(paired[-1], [[.065, -.3375], [.065, .33]], atol=1e-12)


def test_valid_first_section_with_zero_field_stops_instead_of_trying_a_later_section():
    planner = TransverseEndpointPlanner(GEOMETRY)

    def field(points):
        return np.where((points[:, 0] > .65)[:, None], straight(points), 0.)

    trace, target = planner.plan(START, field, goal=GOAL)
    assert target is None
    assert trace["seed"]["distance_m"] == pytest.approx(.37)
    assert trace["seed"]["endpoint_support"] == [True, True]
    assert trace["raw_stop"] == "field_zero"
    assert trace["status"] == "insufficient_flow_support"


def test_straight_normalized_ground_curves_execute_only_rate_bounded_prefix():
    planner = TransverseEndpointPlanner(GEOMETRY)
    trace, target = planner.plan(START, straight, goal=GOAL)
    assert target is not None, trace
    raw = np.asarray(trace["raw_endpoints_world"])
    assert len(raw) > 2
    assert np.isfinite(raw[:3]).all()
    assert np.all(np.diff(raw[:3, :, 0], axis=0) > 0)
    np.testing.assert_allclose(raw[:3, :, 1], np.broadcast_to(raw[0, :, 1], (3, 2)))
    assert raw[0, 0, 0] == pytest.approx(raw[0, 1, 0])
    assert raw[0, 0, 0] >= .37 - 1e-8
    assert raw[1, 0, 0] - raw[0, 0, 0] == pytest.approx(.0065, abs=1e-6)
    states = [AmbState(**s) for s in trace["execution_substeps"]]
    verify_physical_prefix(START, states)
    assert 0 < target.x <= .04 + 1e-8
    assert target.y == pytest.approx(0., abs=1e-8)
    assert GEOMETRY.outer_spans(target.q)[1] == pytest.approx(.74, abs=.005)


def test_complete_amb_proxy_clears_a_centered_86cm_aperture():
    planner = TransverseEndpointPlanner(GEOMETRY)
    state = START
    speed = None
    for _ in range(45):
        sample = mask(straight, lambda points: goal_relative_support(GEOMETRY, state, points))
        trace, target = planner.plan(state, sample, goal=GOAL, feedback_speed=speed)
        assert target is not None, trace
        states = [AmbState(**s) for s in trace["execution_substeps"]]
        verify_physical_prefix(state, states, clearance=straight_aperture_clearance)
        assert GEOMETRY.outer_spans(target.q)[1] == pytest.approx(.74, abs=1e-8)
        speed = np.linalg.norm(target.xy-state.xy) / .2
        planner.accept(trace)
        state = target
        leftmost = min(min(p[0], q[0])-radius for _, p, q, radius in GEOMETRY.parts(state))
        if leftmost >= .92:
            break
    assert leftmost >= .92


@pytest.mark.parametrize("field,clearance", [(taper, None), (asymmetry, static_obstacle_clearance)])
def test_fresh_reference_never_widens_executed_prefix_in_taper_and_asymmetric_flow(field, clearance):
    planner = TransverseEndpointPlanner(GEOMETRY)
    current = START
    previous_speed = None
    planned = 0
    for _ in range(8):
        sample = mask(field, lambda points: goal_relative_support(GEOMETRY, current, points))
        trace, target = planner.plan(current, sample, goal=GOAL, feedback_speed=previous_speed)
        if target is None:
            assert trace.get("status") or trace.get("reason")
            break
        states = [AmbState(**s) for s in trace["execution_substeps"]]
        verify_physical_prefix(current, states, **({"clearance": clearance} if clearance else {}))
        prior_width = GEOMETRY.outer_spans(current.q)[1]
        assert max(GEOMETRY.outer_spans(s.q)[1] for s in states) <= prior_width + .005 + 1e-8
        if field is taper:
            assert target.y == pytest.approx(0., abs=.01)
        previous_speed = np.linalg.norm(target.xy - current.xy) / .2
        planner.accept(trace)
        current = target
        planned += 1
    assert planned == 8
    assert current.x >= .10
