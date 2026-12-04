"""Synthetic checks for the chord-flow route (user, 2026-12-04 11:30 JST)."""

import numpy as np
import pytest

from cofl.planning.chord_flow import ChordFlowConfig, ChordFlowPlanner
from cofl.planning.contiguous_section import ContiguousConfig, ContiguousSectionPlanner
from cofl.simulation.amb import AmbState, transition_clearance_report

from test_cofm_contiguous_section import GEOMETRY, GOAL, START, Surfaces, flow, jambs, open_clearance, preroll, sampler


def post(x=1.0, y=0., half=.05):
    """A lone 10 cm post in open space."""
    def clearance(points):
        d = np.maximum(abs(points - np.array([x, y])) - half, 0.)
        inside = np.minimum(np.max(abs(points - np.array([x, y])) - half, axis=1), 0.)
        return np.linalg.norm(d, axis=1) + inside
    return clearance


def plan_once(planner, clearance, centre_y=None):
    used = preroll(START)[::-1]
    return planner.plan(START, lambda g: sampler(flow(g, centre_y), START, clearance), Surfaces(clearance),
                        goal=GOAL, history=lambda g: [sampler(flow(g, centre_y), s, clearance) for s in used])


def rollout(clearance, centre_y=None, config=ChordFlowConfig(), periods=100):
    planner = ChordFlowPlanner(GEOMETRY, config)
    state, speed, traces = START, None, []
    past = preroll(START, config.preroll_frames)
    for _ in range(periods):
        used = past[::-1][:config.history_frames]

        def field(g, s=state):
            return sampler(flow(g, centre_y), s, clearance)

        def history(g, used=used):
            return [sampler(flow(g, centre_y), s, clearance) for s in used]
        trace, target = planner.plan(state, field, Surfaces(clearance), goal=GOAL, feedback_speed=speed,
                                     history=history)
        traces.append(trace)
        if target is None:
            break
        prev = state
        for s in [AmbState(**x) for x in trace["execution_substeps"]]:
            GEOMETRY.validate(s)
            assert transition_clearance_report(GEOMETRY, prev, s, clearance)["clearance_lower_bound_m"] >= 0.
            prev = s
        speed = float(np.linalg.norm(target.xy - state.xy) / .2)
        planner.accept(trace)
        past.append(state)
        state = target
        if np.linalg.norm(GOAL - state.xy) <= .10:
            break
    return state, traces


def test_section_chord_must_not_straddle_a_lone_post():
    old, _ = plan_once(ContiguousSectionPlanner(GEOMETRY), post())
    # Per-end support only: the chain runs past the post with its ends on either side.
    assert old["seed"]["chain_end_station_m"] > 1.2
    new, _ = plan_once(ChordFlowPlanner(GEOMETRY), post())
    seed = new["seed"]
    assert seed["chain_stop"] == "no_qualifying_pair" and seed["chain_stop_kind"] == "chord_break"
    assert .85 <= seed["chain_end_station_m"] <= .96


def test_integration_runs_to_the_terminal_goals():
    trace, _ = plan_once(ChordFlowPlanner(GEOMETRY), jambs(), 0.)
    arms = trace["arm_integration"]
    assert arms["stops"] == ["terminal_goal", "terminal_goal"], arms
    assert max(arms["terminal_goal_distance_m"]) <= .01
    assert trace["curve_chord"]["checked"] and not trace["curve_chord"]["broken"]


def test_cofl_s_control_keeps_the_100_step_horizon():
    trace, _ = plan_once(ChordFlowPlanner(GEOMETRY, ChordFlowConfig(integrate_to_goal=False)), jambs(), 0.)
    assert trace["arm_integration"]["supported_steps"][0] <= 100


def test_curves_splitting_around_a_post_cut_the_reference():
    trace, _ = plan_once(ChordFlowPlanner(GEOMETRY, ChordFlowConfig(max_backoff_m=1.)), post())
    cc = trace["curve_chord"]
    assert cc["broken"] and cc["kept_station_m"] < cc["full_station_m"]


def test_open_space_arrives():
    state, _ = rollout(open_clearance)
    assert np.linalg.norm(GOAL - state.xy) <= .10


@pytest.mark.parametrize("centre_y", [0., .12])
def test_narrow_opening_contracts_passes_and_arrives(centre_y):
    state, traces = rollout(jambs(centre_y), centre_y)
    assert np.linalg.norm(GOAL - state.xy) <= .10, traces[-1].get("status")
    assert any(t.get("decision") == "contract_station" for t in traces)


def sideways_flow(goal):
    """Right tip pushed sideways first (a wall in front of it), then to its goal."""
    goal = np.asarray(goal, float)

    def sample(points):
        p = np.atleast_2d(points)
        d = goal - p
        side = (p[:, 0] < .95) & (p[:, 1] > -.6) & (goal[1] < 0)
        d[side] = np.array([0., -1.])
        n = np.linalg.norm(d, axis=1, keepdims=True)
        return np.where(n > 1e-9, .4 * d / np.maximum(n, 1e-9), 0.)
    return sample


def test_arc_pairing_keeps_a_sideways_reference():
    used = preroll(START)[::-1]

    def run(config):
        planner = ChordFlowPlanner(GEOMETRY, config)
        return planner.plan(START, lambda g: sampler(sideways_flow(g), START, post()), Surfaces(post()), goal=GOAL,
                            history=lambda g: [sampler(sideways_flow(g), s, post()) for s in used])[0]
    station = run(ChordFlowConfig())
    arc = run(ChordFlowConfig(arc_pairing=True))
    assert station.get("status") == "insufficient_flow_support", station["curve_chord"]
    assert arc["curve_chord"]["kept_pairs"] >= 2, arc["curve_chord"]
    assert arc.get("status") == "proposed", arc.get("status")


def test_arc_pairing_rollout_through_narrow_opening():
    state, traces = rollout(jambs(0.), 0., ChordFlowConfig(arc_pairing=True))
    assert np.linalg.norm(GOAL - state.xy) <= .10, traces[-1].get("status")


def test_corridor_search_bends_around_a_post_and_arrives():
    config = ChordFlowConfig(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead")
    trace, _ = plan_once(ChordFlowPlanner(GEOMETRY, config), post(y=.10))
    seed = trace["seed"]
    # The greedy chain stops at the post; the connected corridor passes beside it to the goal section.
    assert seed["chain_stop"] == "goal_or_range_reached" and seed["chain_max_lateral_shift_m"] > .3, seed
    state, traces = rollout(post(y=.10), None, config)
    assert np.linalg.norm(GOAL - state.xy) <= .10, traces[-1].get("status")


def test_corridor_search_narrow_opening():
    config = ChordFlowConfig(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead")
    state, traces = rollout(jambs(.12), .12, config)
    assert np.linalg.norm(GOAL - state.xy) <= .10, traces[-1].get("status")


def test_cross_footprint_corridor_narrow_opening():
    config = ChordFlowConfig(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead",
                             measured_clearance_m=.01, corridor_cross=True)
    trace, _ = plan_once(ChordFlowPlanner(GEOMETRY, config), post(y=.10))
    assert trace["seed"]["cross_reach_m"] == pytest.approx(.785 - GEOMETRY.outer_spans(START.q)[1] / 2, abs=1e-6)
    state, traces = rollout(jambs(.12), .12, config)
    assert np.linalg.norm(GOAL - state.xy) <= .10, traces[-1].get("status")


def test_twin_goals_follow_the_current_arm_span():
    config = ChordFlowConfig(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead",
                             measured_clearance_m=.01, twin_offset_from_span=True)
    trace, _ = plan_once(ChordFlowPlanner(GEOMETRY, config), jambs(), 0.)
    goals = np.asarray(trace["goals_world"])
    span = GEOMETRY.outer_spans(START.q)[1]
    assert abs(span - .80) > .01  # the fixed 0.40 m offset would not match this span
    assert np.allclose(np.linalg.norm(goals - GOAL, axis=1), span / 2)
    assert np.allclose(goals.mean(axis=0), GOAL) and trace["twin_offset_m"] == pytest.approx(span / 2)
    fixed, _ = plan_once(ChordFlowPlanner(GEOMETRY, ChordFlowConfig()), jambs(), 0.)
    assert np.allclose(np.linalg.norm(np.asarray(fixed["goals_world"]) - GOAL, axis=1), .40)
    state, traces = rollout(jambs(0.), 0., config)
    assert np.linalg.norm(GOAL - state.xy) <= .10, traces[-1].get("status")
