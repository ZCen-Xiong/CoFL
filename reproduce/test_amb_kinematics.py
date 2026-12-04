import math
import numpy as np
import pytest

from cofl.simulation.amb import (AmbGeometry, AmbState, advance,
    clearance_report, transition_clearance_report)


def test_single_dof_conserves_total_and_opposite_arms():
    g = AmbGeometry()
    for q in [-.1, 0, .1]:
        e = g.lengths(q)
        assert e.sum() == pytest.approx(1.2)
        assert e[0] == e[2] and e[1] == e[3]
        assert g.outer_spans(q).sum() == pytest.approx(1.57)
    with pytest.raises(ValueError):
        g.lengths(.101)


def test_pair_inverse_preserves_coupled_geometry_at_rotated_axes():
    g = AmbGeometry(arm1_axis_offset_rad=math.pi/4)
    state = AmbState(1, 2, yaw=.3, q=.08)
    for pair in (0, 1):
        inverse = g.state_from_pair(g.pair_from_state(state, pair), pair=pair,
                                    previous_yaw=state.yaw)
        assert inverse.xy == pytest.approx(state.xy)
        assert inverse.yaw == pytest.approx(state.yaw)
        assert inverse.q == pytest.approx(state.q)
    assert g.camera_pose(state)['heading_rad'] == pytest.approx(.3+math.pi/4)
    assert g.description()['camera_aligned_with_arm1']


def test_full_geometry_detects_other_arm_collision_when_selected_pair_is_free():
    g = AmbGeometry()
    state = AmbState(0, 0, q=.1)
    # Horizontal walls at +/- .35: Arm1/3 pair is free but Arm2/4 rotor hits.
    clearance = lambda p: .29-np.abs(p[:, 1])
    report = clearance_report(g, state, clearance)
    assert report['clearance_lower_bound_m'] < 0
    assert report['limiting_part'] in ('rotor_2', 'rotor_4')
    assert len(report['parts']) == 9


def test_rotation_transition_detects_mid_motion_collision():
    g = AmbGeometry()
    # Disc at radius .37 on a 45deg ray is touched by rotor during a 90deg turn.
    center = np.array([.37, .37])/math.sqrt(2)
    free = lambda p: np.linalg.norm(p-center, axis=1)-.01
    a, b = AmbState(0, 0), AmbState(0, 0, yaw=math.pi/2)
    assert clearance_report(g, a, free)['clearance_lower_bound_m'] > 0
    assert clearance_report(g, b, free)['clearance_lower_bound_m'] > 0
    assert transition_clearance_report(g, a, b, free)['clearance_lower_bound_m'] < 0


def test_rate_limited_motion_is_not_teleportation():
    g = AmbGeometry()
    actual = advance(g, AmbState(0, 0), AmbState(1, 1, yaw=1, q=.1))
    assert np.linalg.norm(actual.xy) == pytest.approx(.04)
    assert actual.yaw == pytest.approx(.16)
    assert actual.q == pytest.approx(.025)


def test_selected_shrunk_pair_is_not_the_widest_pair():
    g = AmbGeometry(arm1_axis_offset_rad=math.pi/4)
    state = AmbState(0, 0, yaw=-math.pi/4, q=.1)
    assert g.outer_spans(state.q) == pytest.approx([.97, .60])
    assert g.widest_pair(state)['pair'] == 0
    assert g.directional_width(state, [0, 1]) == pytest.approx(.60)
    assert g.widest_pair(AmbState(0, 0, q=.0075))['tied']
