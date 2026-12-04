"""Synthetic checks for the 2026-12-03 first-transverse dual-endpoint tracking rule."""

import math

import numpy as np
import pytest

from cofl.planning.dual_endpoint_tracking import DualEndpointTrackingPlanner, DualTrackConfig
from cofl.planning.forward_endpoint_flow import _span
from cofl.simulation.amb import AmbGeometry, AmbState, transition_clearance_report, wrap_angle


GEOMETRY = AmbGeometry(arm1_axis_offset_rad=math.pi / 4)
START = AmbState(0., 0., -math.pi / 4, .03)   # camera (Arm1) looks along +x, span 74 cm
GOAL = np.array([2.2, 0.])


def support_for(state):
    heading = GEOMETRY.camera_pose(state)["heading_rad"]
    c, s = math.cos(heading), math.sin(heading)

    def ok(points):
        local = (points - state.xy) @ np.array([[c, -s], [s, c]])
        x, y = local.T
        return (x > .05) & (abs(y) <= x + 1e-10) & (np.linalg.norm(local, axis=1) <= 5.)
    return ok


def masked(field, state):
    ok = support_for(state)

    def sample(points):
        points = np.atleast_2d(points)
        return np.where(ok(points)[:, None], field(points), np.nan)
    return sample


def straight(points):
    return np.tile([.4, 0.], (len(points), 1))


def taper(points):
    # Symmetric contraction toward y=0 that starts 0.5 m ahead.
    x, y = points.T
    k = .9 * np.clip((x - .5) / .3, 0., 1.)
    return np.stack((np.full(len(points), .4), -k * y), axis=1)


def asymmetric(points):
    # Flow bends left around an obstacle on the right.
    x, y = points.T
    k = np.clip((x - .4) / .3, 0., 1.)
    return np.stack((np.full(len(points), .4), k * (.12 - .6 * (y - .1))), axis=1)


def aperture_clearance(points):
    """Two jamb boxes at x=1.1 m leaving a 70 cm opening around y=0."""
    centers = np.array([[1.1, -1.15], [1.1, 1.15]])
    half = np.array([.05, .80])
    offsets = abs(points[:, None, :] - centers) - half
    outside = np.linalg.norm(np.maximum(offsets, 0.), axis=-1)
    inside = np.minimum(np.max(offsets, axis=-1), 0.)
    return np.min(outside + inside, axis=1)


def open_clearance(points):
    return np.full(len(points), 5.)


class AnalyticSurfaces:
    """Stand-in for measured surfaces: exact analytic sweep clearance."""

    def __init__(self, clearance):
        self.clearance = clearance

    def swept_lower_bounds(self, geometry, start, targets):
        return np.array([transition_clearance_report(geometry, start, t, self.clearance)["clearance_lower_bound_m"]
                         for t in targets])


def rollout(field, clearance, periods=40, config=DualTrackConfig()):
    planner = DualEndpointTrackingPlanner(GEOMETRY, config)
    state, speed = START, None
    traces = []
    for _ in range(periods):
        trace, target = planner.plan(state, masked(field, state), AnalyticSurfaces(clearance),
                                     goal=GOAL, feedback_speed=speed)
        traces.append(trace)
        if target is None:
            break
        sub = [AmbState(**s) for s in trace["execution_substeps"]]
        prev = state
        for s in sub:
            GEOMETRY.validate(s)
            assert np.linalg.norm(s.xy - prev.xy) <= .2 * .04 + 1e-8
            assert abs(wrap_angle(s.yaw - prev.yaw)) <= .8 * .04 + 1e-8
            assert 2 * abs(s.q - prev.q) <= .25 * .04 + 1e-8
            assert transition_clearance_report(GEOMETRY, prev, s, clearance)["clearance_lower_bound_m"] >= .02
            prev = s
        # The whole executed segment never opens wider than the measured span at its start.
        seg = trace["segment_span_m"]
        assert seg["max"] <= seg["start"] + 1e-6
        speed = float(np.linalg.norm(target.xy - state.xy) / .2)
        planner.accept(trace)
        state = target
        if np.linalg.norm(GOAL - state.xy) < .3:
            break
    return state, traces


def test_first_section_is_nearest_qualifying_perpendicular_and_centred():
    planner = DualEndpointTrackingPlanner(GEOMETRY)
    width = GEOMETRY.outer_spans(START.q)[1]
    pair, record = next(planner.qualifying_sections(START, GOAL, masked(straight, START)))
    # In a 90-degree sector a pair of width w first fits at distance w/2.
    assert record["distance_m"] == pytest.approx(width / 2, abs=.011)
    assert record["midpoint_offset_m"] == pytest.approx(0., abs=1e-9)
    assert _span(pair) == pytest.approx(width, abs=1e-9)


def test_off_centre_support_prefers_the_pair_closest_to_the_centre_line():
    planner = DualEndpointTrackingPlanner(GEOMETRY)
    base = masked(straight, START)

    def holed(points):
        out = base(points)
        out[np.linalg.norm(points - [.45, .37], axis=1) < .03] = np.nan
        return out
    pairs = planner.qualifying_sections(START, GOAL, holed)
    pair, record = next(pairs)
    assert abs(record["midpoint_offset_m"]) <= .03 + 1e-9


def test_straight_field_holds_span_and_advances():
    state, traces = rollout(straight, open_clearance, periods=12)
    assert all(t["status"] == "proposed" for t in traces)
    assert {t["decision"] for t in traces} == {"hold_projected"}
    assert state.x > .3
    assert GEOMETRY.outer_spans(state.q)[1] == pytest.approx(GEOMETRY.outer_spans(START.q)[1], abs=1e-6)


def test_symmetric_contraction_holds_then_contracts_before_the_aperture():
    state, traces = rollout(taper, aperture_clearance, periods=60)
    decisions = [t.get("decision") for t in traces if t["status"] == "proposed"]
    assert "hold_projected" in decisions and "contract" in decisions
    assert decisions.index("contract") > decisions.index("hold_projected")
    spans = [t["segment_span_m"]["end"] for t in traces if t["status"] == "proposed"]
    assert min(spans) < .74


def test_asymmetric_flow_switches_sections_without_widening():
    state, traces = rollout(asymmetric, open_clearance, periods=25)
    proposed = [t for t in traces if t["status"] == "proposed"]
    assert len(proposed) >= 10
    # Fresh perpendicular each period; executed tip velocity stays rate bounded across switches.
    jumps = [t["endpoint_velocity_jump_m_s"] for t in proposed[1:]]
    assert max(jumps) <= .5
    assert state.y > 0.


def test_unintegrable_first_pair_is_attributed_to_integration_support():
    planner = DualEndpointTrackingPlanner(GEOMETRY)
    base = masked(straight, START)

    def wall(points):
        out = base(points)
        out[(points[:, 1] < -.36) & (points[:, 0] > .371)] = np.nan
        return out
    trace, target = planner.plan(START, wall, None, goal=GOAL)
    assert target is None
    assert trace["failure_stage"] == "integration_support"
    assert trace["arm_integration"]["supported_steps"][0] < trace["arm_integration"]["supported_steps"][1]
    later = DualEndpointTrackingPlanner(GEOMETRY, DualTrackConfig(later_sections=40))
    trace, target = later.plan(START, wall, AnalyticSurfaces(open_clearance), goal=GOAL)
    assert target is not None and trace["later_section_used"]
    assert trace["section_attempts"][0]["failure_stage"] == "integration_support"


def test_contraction_below_mechanism_limit_is_an_inverse_failure():
    narrow = AmbState(0., 0., -math.pi / 4, .0999)   # already at 60 cm

    def squeeze(points):
        x, y = points.T
        return np.stack((np.full(len(points), .4), -3. * y), axis=1)
    planner = DualEndpointTrackingPlanner(GEOMETRY)
    blocked = AnalyticSurfaces(lambda p: np.full(len(p), .0))
    trace, target = planner.plan(narrow, masked(squeeze, narrow), blocked, goal=GOAL)
    assert target is None
    assert trace["failure_stage"] in ("inverse", "collision_measured")
    assert "inverse_q_limit" in trace["search"]["rejections"]


def station_rollout(field, clearance, periods=90):
    from cofl.planning.dual_endpoint_tracking import StationTrackingPlanner
    planner = StationTrackingPlanner(GEOMETRY)
    state, speed, traces = START, None, []
    for _ in range(periods):
        trace, target = planner.plan(state, masked(field, state), AnalyticSurfaces(clearance), goal=GOAL,
                                     feedback_speed=speed)
        traces.append(trace)
        if target is None:
            break
        prev = state
        for s in [AmbState(**x) for x in trace["execution_substeps"]]:
            assert transition_clearance_report(GEOMETRY, prev, s, clearance)["clearance_lower_bound_m"] >= .02
            prev = s
        assert trace["segment_span_m"]["max"] <= trace["segment_span_m"]["start"] + 1e-6
        speed = float(np.linalg.norm(target.xy - state.xy) / .2)
        planner.accept(trace)
        state = target
        if np.linalg.norm(GOAL - state.xy) <= .10:
            break
    return state, traces


def test_station_variant_reaches_goal_with_terminal_hold_approach():
    state, traces = station_rollout(straight, open_clearance)
    assert np.linalg.norm(GOAL - state.xy) <= .10
    assert traces[-1]["decision"] == "terminal_hold_approach"


def test_station_variant_contracts_through_a_70cm_aperture_and_arrives():
    state, traces = station_rollout(taper, aperture_clearance)
    assert np.linalg.norm(GOAL - state.xy) <= .10
    assert any(t.get("decision") == "contract_station" for t in traces)
    assert GEOMETRY.outer_spans(state.q)[1] < .66


# ---------- twin-goal variant (user design, 2026-12-03 15:00 JST) ----------
def toward(goal):
    goal = np.asarray(goal, float)

    def sample(points):
        d = goal - np.atleast_2d(points)
        n = np.linalg.norm(d, axis=1, keepdims=True)
        return np.where(n > 1e-9, .4 * d / np.maximum(n, 1e-9), 0.)
    return sample


def test_twin_goals_are_offset_on_the_goal_perpendicular_in_tip_order():
    from cofl.planning.dual_endpoint_tracking import TwinGoalTrackingPlanner
    planner = TwinGoalTrackingPlanner(GEOMETRY)
    trace, _ = planner.plan(START, lambda g: masked(toward(g), START), AnalyticSurfaces(open_clearance), goal=GOAL)
    goals = np.array(trace["twin_goals_world"])
    tips = GEOMETRY.pair_from_state(START, 1)
    assert np.linalg.norm(goals - GOAL, axis=1) == pytest.approx([.4, .4])
    assert (goals[1] - goals[0]) @ (GOAL - START.xy) == pytest.approx(0., abs=1e-9)
    assert (goals[1] - goals[0]) @ (tips[1] - tips[0]) > 0


def test_twin_farthest_perpendicular_is_the_goal_line_and_cannot_be_integrated():
    # With the goal in view, the farthest qualifying 80 cm pair is the twin-goal pair itself: zero flow.
    from cofl.planning.dual_endpoint_tracking import TwinGoalConfig, TwinGoalTrackingPlanner
    planner = TwinGoalTrackingPlanner(GEOMETRY, TwinGoalConfig(twin_scan="farthest"))
    trace, target = planner.plan(START, lambda g: masked(toward(g), START), AnalyticSurfaces(open_clearance), goal=GOAL)
    assert target is None and trace["failure_stage"] == "integration_support"
    assert trace["seed"]["distance_m"] == pytest.approx(np.linalg.norm(GOAL - START.xy))
    assert np.allclose(trace["seed"]["points_world"], trace["twin_goals_world"])
    assert trace["arm_integration"]["stops"] == ["field_zero", "field_zero"]


def test_twin_nearest_diagnostic_holds_span_and_tracks_each_goal_field():
    from cofl.planning.dual_endpoint_tracking import TwinGoalConfig, TwinGoalTrackingPlanner
    planner = TwinGoalTrackingPlanner(GEOMETRY, TwinGoalConfig(twin_scan="nearest"))
    state, speed = START, None
    for _ in range(8):
        trace, target = planner.plan(state, lambda g, s=state: masked(toward(g), s),
                                     AnalyticSurfaces(open_clearance), goal=GOAL, feedback_speed=speed)
        assert target is not None and trace["decision"] == "hold_projected"
        assert trace["seed"]["width_m"] == pytest.approx(.8)
        raw = np.array(trace["raw_endpoints_world"])
        # Each arm moves toward its own goal (curves stay apart instead of converging on one goal).
        assert _span(raw[-1]) > .79
        speed = float(np.linalg.norm(target.xy - state.xy) / .2)
        planner.accept(trace)
        state = target
    assert state.x > .25
    assert GEOMETRY.outer_spans(state.q)[1] == pytest.approx(GEOMETRY.outer_spans(START.q)[1], abs=1e-6)


def twin_doorway(goal):
    """Point-field stand-in for a 70 cm opening at x=1.1 m: before it, flow funnels into |y|<=0.30."""
    goal = np.asarray(goal, float)

    def sample(points):
        p = np.atleast_2d(points)
        target = np.tile(goal, (len(p), 1))
        before = p[:, 0] < 1.1
        target[before] = np.column_stack((np.full(before.sum(), 1.15), np.clip(p[before, 1], -.30, .30)))
        d = target - p
        n = np.linalg.norm(d, axis=1, keepdims=True)
        return np.where(n > 1e-9, .4 * d / np.maximum(n, 1e-9), 0.)
    return sample


def test_twin_station_contracts_on_sight_passes_70cm_opening_and_arrives():
    from cofl.planning.dual_endpoint_tracking import TwinStationPlanner
    planner = TwinStationPlanner(GEOMETRY)
    state, speed, traces = START, None, []
    for _ in range(90):
        trace, target = planner.plan(state, lambda g, s=state: masked(twin_doorway(g), s),
                                     AnalyticSurfaces(aperture_clearance), goal=GOAL, feedback_speed=speed)
        traces.append(trace)
        assert target is not None, trace.get("status")
        prev = state
        for s in [AmbState(**x) for x in trace["execution_substeps"]]:
            assert transition_clearance_report(GEOMETRY, prev, s, aperture_clearance)["clearance_lower_bound_m"] >= .02
            prev = s
        assert trace["segment_span_m"]["max"] <= trace["segment_span_m"]["start"] + 1e-6
        speed = float(np.linalg.norm(target.xy - state.xy) / .2)
        planner.accept(trace)
        state = target
        if np.linalg.norm(GOAL - state.xy) <= .10:
            break
    assert np.linalg.norm(GOAL - state.xy) <= .10
    # Contraction starts in the first period from the twin curves, not from a measured-preview fallback.
    assert traces[0]["decision"] == "contract_station"
    assert not any(t.get("preview_blocked") for t in traces)
    assert GEOMETRY.outer_spans(state.q)[1] < .62


def test_twin_history_seeds_at_tips_from_history_support_and_integrates_into_view():
    from cofl.planning.dual_endpoint_tracking import TwinHistoryPlanner
    planner = TwinHistoryPlanner(GEOMETRY)
    tips = GEOMETRY.pair_from_state(START, 1)
    # A past pose 0.6 m behind: its cone covers the current tips; the current cone does not.
    past = AmbState(-.6, 0., -math.pi / 4, .03)
    assert not support_for(START)(tips).any() and support_for(past)(tips).all()
    trace, target = planner.plan(START, lambda g: masked(toward(g), START), AnalyticSurfaces(open_clearance),
                                 goal=GOAL, history=lambda g: [masked(toward(g), past)])
    seed = trace["seed"]
    assert seed["scheme"] == "history_tip" and seed["tip_seed_distance_m"] == [0., 0.]
    assert seed["tip_seed_source_frame"] == [1, 1]
    assert np.allclose(seed["points_world"], tips)
    assert target is not None and trace["history_frames_used"] == 1
    # The curves run from the tips into the current view: both sources were used.
    sources = trace["integration_point_sources"]
    assert all(s[1] > 0 and s[2] > 0 for s in sources)


def test_twin_history_without_history_falls_back_to_the_perpendicular_scan():
    from cofl.planning.dual_endpoint_tracking import TwinHistoryPlanner
    planner = TwinHistoryPlanner(GEOMETRY)
    trace, target = planner.plan(START, lambda g: masked(toward(g), START), AnalyticSurfaces(open_clearance),
                                 goal=GOAL, history=lambda g: [])
    assert trace["seed"]["scheme"] == "fallback_current_perpendicular"
    assert trace["seed"]["width_m"] == pytest.approx(.8)
