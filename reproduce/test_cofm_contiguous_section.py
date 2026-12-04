"""Synthetic checks for the contiguous forward section search (user rule, 2026-12-03 23:00 JST)."""

import math

import numpy as np
import pytest

from cofl.planning.contiguous_section import ContiguousConfig, ContiguousSectionPlanner
from cofl.planning.forward_endpoint_flow import _span
from cofl.simulation.amb import AmbGeometry, AmbState, transition_clearance_report

GEOMETRY = AmbGeometry(arm1_axis_offset_rad=math.pi / 4)
START = AmbState(0., 0., -math.pi / 4, .03)     # camera (Arm1) along +x, Arm2/4 span 74 cm
GOAL = np.array([2.2, 0.])


def jambs(centre_y=0., opening=.70):
    """Two jamb boxes at x=1.1 m (10 cm deep) leaving ``opening`` around ``centre_y``."""
    half = .80
    centres = np.array([[1.1, centre_y - opening / 2 - half], [1.1, centre_y + opening / 2 + half]])

    def clearance(points):
        offsets = abs(points[:, None, :] - centres) - np.array([.05, half])
        outside = np.linalg.norm(np.maximum(offsets, 0.), axis=-1)
        inside = np.minimum(np.max(offsets, axis=-1), 0.)
        return np.min(outside + inside, axis=1)
    return clearance


def open_clearance(points):
    return np.full(len(points), 5.)


def cone(state, clearance):
    heading = GEOMETRY.camera_pose(state)["heading_rad"]
    c, s = math.cos(heading), math.sin(heading)

    def ok(points):
        local = (points - state.xy) @ np.array([[c, -s], [s, c]])
        x, y = local.T
        return (x > .05) & (abs(y) <= x + 1e-10) & (np.linalg.norm(local, axis=1) <= 5.) & (clearance(points) > .02)
    return ok


def flow(goal, centre_y=None, half_opening=.30):
    """Point-field stand-in: toward the goal, funnelled into the opening before x=1.1 when given."""
    goal = np.asarray(goal, float)

    def sample(points):
        p = np.atleast_2d(points)
        target = np.tile(goal, (len(p), 1))
        if centre_y is not None:
            # Obstacle-aware funnel: line up inside the opening in front of the jamb face (x=1.0), then go
            # straight through (x<1.2), then to the goal.
            before = p[:, 0] < 1.0
            target[before] = np.column_stack((np.full(before.sum(), 1.0),
                                              np.clip(p[before, 1], centre_y - half_opening, centre_y + half_opening)))
            inside = (p[:, 0] >= 1.0) & (p[:, 0] < 1.2) & (abs(p[:, 1] - centre_y) <= half_opening + 1e-9)
            target[inside] = np.column_stack((np.full(inside.sum(), 1.25), p[inside, 1]))
        d = target - p
        n = np.linalg.norm(d, axis=1, keepdims=True)
        return np.where(n > 1e-9, .4 * d / np.maximum(n, 1e-9), 0.)
    return sample


def sampler(field, state, clearance):
    ok = cone(state, clearance)

    def sample(points):
        points = np.atleast_2d(points)
        return np.where(ok(points)[:, None], field(points), np.nan)
    sample.query_supported = ok
    return sample


class Surfaces:
    def __init__(self, clearance):
        self.clearance = clearance

    def swept_lower_bounds(self, geometry, start, targets):
        return np.array([transition_clearance_report(geometry, start, t, self.clearance)["clearance_lower_bound_m"]
                         for t in targets])


def preroll(state, n=8, step=.04):
    back = (state.xy - GOAL) / np.linalg.norm(state.xy - GOAL)
    return [AmbState(*(state.xy + k * step * back), state.yaw, state.q) for k in range(n, 0, -1)]


def rollout(clearance, centre_y=None, config=ContiguousConfig(), periods=100, half_opening=.30):
    planner = ContiguousSectionPlanner(GEOMETRY, config)
    state, speed, traces = START, None, []
    past = preroll(START, config.history_frames)
    for _ in range(periods):
        used = past[::-1][:config.history_frames]

        def field(g, s=state):
            return sampler(flow(g, centre_y, half_opening), s, clearance)

        def history(g, used=used):
            return [sampler(flow(g, centre_y, half_opening), s, clearance) for s in used]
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
        assert trace["segment_span_m"]["max"] <= trace["segment_span_m"]["start"] + 1e-6
        speed = float(np.linalg.norm(target.xy - state.xy) / .2)
        planner.accept(trace)
        past.append(state)
        state = target
        if np.linalg.norm(GOAL - state.xy) <= .10:
            break
    return state, traces


def plan_once(clearance, centre_y=None):
    planner = ContiguousSectionPlanner(GEOMETRY)
    used = preroll(START)[::-1]
    return planner.plan(START, lambda g: sampler(flow(g, centre_y), START, clearance), Surfaces(clearance),
                        goal=GOAL, history=lambda g: [sampler(flow(g, centre_y), s, clearance) for s in used])


def test_chain_starts_at_the_tips_and_stops_before_the_opening_not_behind_it():
    trace, _ = plan_once(jambs(), 0.)
    seed = trace["seed"]
    assert seed["scheme"] == "contiguous_section" and seed["start_gap_m"] <= .10   # 8 x 4 cm history reaches the tips
    assert seed["chain_stop"] == "no_qualifying_pair"
    # 74 cm pair cannot fit the 70 cm opening: the chain ends at the jamb face, never in the wide space behind.
    assert 1.0 <= seed["chain_end_station_m"] <= 1.05
    assert seed["integration_backoff_m"] is not None and seed["distance_m"] <= seed["chain_end_station_m"]
    assert seed["width_m"] == pytest.approx(GEOMETRY.outer_spans(START.q)[1])


def test_open_space_chain_runs_to_the_goal_section():
    trace, _ = plan_once(open_clearance)
    assert trace["seed"]["chain_stop"] == "goal_or_range_reached"
    assert trace["seed"]["distance_m"] == pytest.approx(2.2, abs=.011)


def test_straight_open_space_holds_span_and_arrives():
    state, traces = rollout(open_clearance)
    assert np.linalg.norm(GOAL - state.xy) <= .10
    assert GEOMETRY.outer_spans(state.q)[1] == pytest.approx(GEOMETRY.outer_spans(START.q)[1], abs=1e-6)


@pytest.mark.parametrize("centre_y", [0., .12])
def test_narrow_opening_contracts_passes_and_arrives(centre_y):
    clearance = jambs(centre_y)
    state, traces = rollout(clearance, centre_y)
    assert np.linalg.norm(GOAL - state.xy) <= .10, traces[-1].get("status")
    assert any(t.get("decision") == "contract_station" for t in traces)
    assert min(GEOMETRY.outer_spans(AmbState(**t["connected_state"]).q)[1] for t in traces if "connected_state" in t) < .70
