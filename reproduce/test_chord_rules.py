"""Synthetic checks of the user's 2026-12-09 chord rules (cofl.planning.chord_rules, R1-R4)."""
import math
from dataclasses import replace

import numpy as np

from cofl.planning.chord_rules import ChordRulesConfig, ChordRulesTracker
from cofl.planning.pure_flow import PureFlowConfig, PureFlowTracker
from cofl.simulation.amb import AmbGeometry, AmbState

G = AmbGeometry(arm1_axis_offset_rad=math.pi / 4, rotor_radius_13_m=.085, rotor_radius_24_m=.085)
GOAL = np.array([3., 0.])


def state(heading_deg=0.):
    return AmbState(0., 0., math.radians(heading_deg) - math.pi / 4, 0.)


def cone(blocked=None):
    def f(p):
        p = np.atleast_2d(p)
        ok = (p[:, 0] > 0) & (np.abs(p[:, 1]) <= p[:, 0]) & (np.linalg.norm(p, axis=1) < 5)
        if blocked is not None:
            ok &= ~blocked(p)
        return ok
    return f


def uniform(v):
    v = np.asarray(v, float)
    return lambda p: np.tile(v, (len(np.atleast_2d(p)), 1))


def test_r1_scan_direction_blends_heading_then_goal():
    t = ChordRulesTracker(G)
    s = state(30.)
    t.reset(3.)
    fr = t.frame(s, GOAL)
    u, *_ = t.scan(s, fr)
    assert np.allclose(u, [math.cos(math.radians(30)), math.sin(math.radians(30))])      # d = d0 -> heading
    t.reset(6.)                                                                           # d / d0 = 0.5
    u, _, _, tb = t.scan(s, fr)
    want = .5 * np.array([math.cos(math.radians(30)), math.sin(math.radians(30))]) + .5 * np.array([1., 0.])
    assert abs(tb - .5) < 1e-12 and np.allclose(u, want / np.linalg.norm(want))


def test_r2_occluded_chord_shifts_away_from_the_occlusion():
    # unsupported patch below the axis, right where the first m = 0 chord would lie
    blocked = lambda p: (p[:, 0] > .3) & (p[:, 0] < .9) & (p[:, 1] < -.15) & (p[:, 1] > -.6)
    sup = cone(blocked)
    t = ChordRulesTracker(G, ChordRulesConfig(rotate=False))
    s = state(0.)
    t.reset(3.)
    fr = t.frame(s, GOAL)
    seed = t.seed(s, fr, [uniform([1, 0])] * 2, sup)
    assert seed is not None and seed["offset_m"] >= 0 and seed["shift"] in ("none", "away")
    smp = t.chord_samples(seed["points"][0], seed["points"][1])
    assert sup(smp).all()
    # the old rule may take a chord through the patch; the new one never does
    old = ChordRulesTracker(G, ChordRulesConfig(rotate=False, chord_clear=False, blend=False)).seed(
        s, t.frame(s, GOAL), [uniform([1, 0])] * 2, sup)
    assert old is not None


def test_r3_turns_clockwise_when_the_left_end_is_squeezed():
    field = lambda p: np.where((np.atleast_2d(p)[:, 1] > 0)[:, None], [[1., -1.]], [[1., 0.]])
    t = ChordRulesTracker(G, ChordRulesConfig(execution="track"))
    s = state(0.)
    t.reset(3.)
    wide = lambda p: np.linalg.norm(np.atleast_2d(p), axis=1) < 5        # no view-cone limit here
    target, rec = t.plan(s, GOAL, [field, field], wide)
    rot = rec["rotation"]
    assert rot["triggered"] and rot["direction"] == "cw" and rot["complete"]
    assert -36 <= rot["angle_deg"] <= -35                          # alpha = 90 - |theta - 45| first exceeds 80 at 35-36 deg
    assert max(rot["alpha_after_deg"][rot["trigger_index"]], 0) > 80


def test_r4_tips_track_their_chord_points():
    t = ChordRulesTracker(G, ChordRulesConfig(rotate=False))
    s = state(0.)
    t.reset(3.)
    fr = t.frame(s, GOAL)
    target, rec = t.plan(s, GOAL, [uniform([0, 1])] * 2, cone())     # flow sideways: transfer would slide sideways
    chord = np.array(rec["chord"]); disp = np.array(rec["tip_displacement"])
    for i in range(2):
        want = chord[i] - fr["tips"][i]
        assert np.allclose(disp[i], want / np.linalg.norm(want) * .04)


def test_old_rule_is_reproduced_when_all_new_rules_are_off():
    sup = cone()
    f = [uniform([1, .2]), uniform([1, -.2])]
    s = state(10.)
    a, ra = PureFlowTracker(G, PureFlowConfig()).plan(s, GOAL, f, sup)
    t = ChordRulesTracker(G, ChordRulesConfig(blend=False, chord_clear=False, rotate=False, execution="transfer"))
    t.reset(3.)
    b, rb = t.plan(s, GOAL, f, sup)
    assert np.allclose(ra["seed"]["points"], rb["seed"]["points"]) and np.allclose([a.x, a.y, a.yaw, a.q], [b.x, b.y, b.yaw, b.q])


# ----- user rules of 2026-12-10: square-vertex tracking point (K) and stop-and-turn about the offending end (P) -----
NEW = dict(rotate_rule="pivot", track_point="corner", execution="track")


def wide(p):
    return np.ones(len(np.atleast_2d(p)), bool)


def corners(t, s):
    return t.frame(s, GOAL)["track"]


def test_k_tracking_points_are_the_square_vertices_and_invert():
    t = ChordRulesTracker(G, ChordRulesConfig(**NEW))
    s = AmbState(.3, -.2, .7, .04)
    fr = t.frame(s, GOAL)
    rc = G.rotor_centers(s); ax = G.arm_axes(s); r = G.rotor_radius_24_m
    want = np.stack((rc[3] + r * ax[3] + r * ax[0], rc[1] + r * ax[1] + r * ax[0]))     # tips[0] = Arm4, tips[1] = Arm2
    assert np.allclose(fr["track"], want)
    assert abs(np.linalg.norm(want[1] - want[0]) - fr["width"]) < 1e-12
    back, *_ = t.state_from_track(fr["track"], s.yaw)
    assert np.allclose([back.x, back.y, back.yaw, back.q], [s.x, s.y, s.yaw, s.q])


def test_k_tracking_starts_at_the_vertices_with_full_support():
    t = ChordRulesTracker(G, ChordRulesConfig(**NEW, rotate=False))
    s = state(0.)
    t.reset(3.)
    target, rec = t.plan(s, GOAL, [uniform([1, 0])] * 2, wide)
    fr = t.frame(s, GOAL)
    assert np.allclose(rec["chord"], fr["track"])                          # first chord through the vertices
    assert np.allclose([target.x, target.y, target.yaw, target.q], [s.x + .04, s.y, s.yaw, s.q])


def run_spin(fields, periods=40):
    from cofl.simulation.amb import advance
    t = ChordRulesTracker(G, ChordRulesConfig(**NEW))
    s = state(0.)
    t.reset(3.)
    out = []
    for _ in range(periods):
        target, rec = t.plan(s, GOAL, fields, wide)
        nxt = advance(G, s, target)
        out.append((s, rec, nxt))
        s = nxt
    return t, out


def test_p1_inward_angle_turns_about_that_end_until_open():
    lean = [math.sin(math.radians(10)), -math.cos(math.radians(10))]       # left end: 10 deg from the inward chord
    t, out = run_spin([uniform(lean), uniform(lean)])                       # parallel vectors: pair angle 0
    s0, rec0, n0 = out[0]
    sp = rec0["spin"]
    assert rec0["mode"] == "spin" and sp["criterion"] == 1 and sp["end"] == 1 and sp["direction"] == "cw"
    assert abs(sp["inward_deg"][1] - 10) < 1e-6
    assert np.allclose(corners(t, n0)[1], corners(t, s0)[1], atol=1e-9)     # the offending end's vertex stays put
    assert np.linalg.norm(n0.xy - s0.xy) <= .04 + 1e-9                     # rate limits never clip the turn
    rel = next(r for _, r, _ in out if (r.get("spin") or {}).get("event") == "release")
    assert rel["spin"]["complete"] and rel["mode"] == "current" and 60 <= rel["spin"]["turned_deg"] <= 70
    assert rel["spin"]["inward_deg"][1] > 70 and rel["spin"]["pair_deg"] < 30


def test_p2_pair_angle_turns_about_the_smaller_inward_end_and_caps():
    left = [math.cos(math.radians(40)), -math.sin(math.radians(40))]       # inward 50 deg at the left end
    right = [1., 0.]                                                        # inward 90 deg at the right end
    t, out = run_spin([uniform(right), uniform(left)])                      # fields[0] = right (Arm4), [1] = left
    sp = out[0][1]["spin"]
    assert sp["criterion"] == 2 and sp["end"] == 1 and sp["direction"] == "cw" and abs(sp["pair_deg"] - 40) < 1e-6
    rel = next(r for _, r, _ in out if (r.get("spin") or {}).get("event") == "release")
    assert not rel["spin"]["complete"] and abs(rel["spin"]["turned_deg"] - 90) < 1e-6     # pair angle never drops
    after = [r for _, r, _ in out[out.index(next(o for o in out if o[1] is rel)) + 1:]]
    assert after and after[0]["spin"].get("event") == "cooldown" and after[0]["mode"] == "current"



# ----- user rules of 2026-12-11: layered planning (L) and span keep (S) -----
LAYER = dict(NEW, layered=True, reselect_ahead_m=.8)


def test_l_p1_reselects_in_planning_and_the_body_only_tracks_forward():
    lean = [math.sin(math.radians(15)), -math.cos(math.radians(15))]       # left end: 15 deg from the inward chord
    t = ChordRulesTracker(G, ChordRulesConfig(**LAYER))
    s = state(0.)
    t.reset(3.)
    target, rec = t.plan(s, GOAL, [uniform(lean)] * 2, wide)
    fr = t.frame(s, GOAL)
    lay, rs = rec["layer"], rec["reselect"]
    assert rec["mode"] == "current" and "spin" not in rec
    assert lay["level"] == 1 and lay["body_still"] and lay["complete"] and lay["rules"] == ["P1"]
    assert rs["end"] == 1 and rs["stage"] == "ahead_pivot" and rs["angle_deg"] < 0      # left end -> clockwise
    chord = np.array(rec["chord"])
    inward, pair = t.end_angles(chord, [np.array(lean)] * 2)
    assert inward[1] > 70 and pair < 30
    assert (((chord - fr["track"]) @ fr["heading"]) >= -1e-9).all()        # no chord end behind its vertex
    disp = np.array(rec["tip_displacement"])
    assert (np.linalg.norm(disp, axis=1) <= .04 + 1e-9).all() and ((disp @ fr["heading"]) >= 0).all()
    # without the forward continuation nothing completes at station 0 (the other end would swing behind)
    t0 = ChordRulesTracker(G, ChordRulesConfig(**dict(LAYER, reselect_ahead_m=0., reselect_incomplete="track")))
    t0.reset(3.)
    _, r0 = t0.plan(s, GOAL, [uniform(lean)] * 2, wide)
    assert r0["layer"]["level"] == 1 and not r0["layer"]["complete"]
    assert np.allclose(r0["chord"], fr["track"])                            # variant: level-0 chord is tracked
    ts = ChordRulesTracker(G, ChordRulesConfig(**dict(LAYER, reselect_ahead_m=0.)))
    ts.reset(3.)
    stop, rs0 = ts.plan(s, GOAL, [uniform(lean)] * 2, wide)
    assert stop is None and rs0["failure"] == "reselect_incomplete" and not rs0["layer"]["complete"]


def test_l_shift_is_level_one_and_tracked():
    blocked = lambda p: (p[:, 0] > .3) & (p[:, 0] < .9) & (p[:, 1] < -.15) & (p[:, 1] > -.6)
    t = ChordRulesTracker(G, ChordRulesConfig(**dict(LAYER, rotate=False)))
    s = state(0.)
    t.reset(3.)
    target, rec = t.plan(s, GOAL, [uniform([1, 0])] * 2, cone(blocked))
    assert rec["mode"] == "current"
    if rec["seed"]["shift"] != "none":
        assert rec["layer"]["level"] == 1 and rec["layer"]["rules"][0].startswith("shift_")
    else:
        assert rec["layer"]["level"] == 0


def converge(deg):
    a = math.radians(deg)
    return [uniform([math.cos(a), math.sin(a)]), uniform([math.cos(a), -math.sin(a)])]    # right end -> left, left -> right


def test_s_span_is_kept_while_the_band_ahead_qualifies():
    s = state(0.)
    for layered in (False, True):
        base = dict(NEW, rotate=False, layered=layered)
        t = ChordRulesTracker(G, ChordRulesConfig(**base))
        t.reset(3.)
        _, r0 = t.plan(s, GOAL, converge(10), wide)                            # chord at the vertices: streamlines shrink
        assert r0["moved_span_m"] < r0["width_m"] - 1e-3
        k = ChordRulesTracker(G, ChordRulesConfig(**dict(base, span_keep=True)))
        k.reset(3.)
        target, r1 = k.plan(s, GOAL, converge(10), wide)
        assert r1["span_keep"]["kept"] and abs(r1["moved_span_m"] - r1["width_m"]) < 1e-9
        assert np.allclose([target.x, target.y, target.yaw, target.q], [s.x + .04, s.y, s.yaw, s.q])
        # an unsupported strip 2-3 cm ahead: no undeformed chord, the span may shrink
        x0 = t.frame(s, GOAL)["track"][0][0]
        gap = lambda p: ~((np.atleast_2d(p)[:, 0] > x0 + .02) & (np.atleast_2d(p)[:, 0] < x0 + .03))
        k.reset(3.)
        _, r2 = k.plan(s, GOAL, converge(10), gap)
        assert not r2["span_keep"]["kept"] and r2["moved_span_m"] < r2["width_m"] - 1e-3


def test_s_project_variant_spreads_the_tracked_pair_back_to_the_span():
    s = state(0.)
    for layered in (False, True):
        t = ChordRulesTracker(G, ChordRulesConfig(**dict(NEW, rotate=False, layered=layered, span_keep=True,
                                                          span_keep_mode="project")))
        t.reset(3.)
        _, r = t.plan(s, GOAL, converge(10), wide)
        raw = r["span_keep"]["raw_span_m"]
        assert raw < r["width_m"] - 1e-3 and r["span_keep"]["kept"] and abs(r["moved_span_m"] - r["width_m"]) < 1e-9
        mid = np.mean(r["moved_tips"], 0)
        assert mid[0] > t.frame(s, GOAL)["origin"][0] and abs(mid[1]) < 1e-9          # midpoint follows the flow
        _, r2 = t.plan(s, GOAL, [uniform([1, 0])] * 2, wide)                           # parallel flow: nothing to keep
        assert "span_keep" not in r2


def test_s_width_keeps_the_span_while_a_w_wide_chord_lies_ahead():
    s = state(0.)
    t = ChordRulesTracker(G, ChordRulesConfig(**dict(NEW, rotate=False, layered=True, span_keep=True,
                                                      span_keep_mode="width")))
    t.reset(3.)
    _, r = t.plan(s, GOAL, converge(10), wide)
    assert r["span_keep"]["kept"] and abs(r["moved_span_m"] - r["width_m"]) < 1e-9
    # every W-wide chord ahead is unsupported (only a narrow strip around the axis is visible): shrink
    narrow = lambda p: np.abs(np.atleast_2d(p)[:, 1]) < .2
    t.reset(3.)
    _, r2 = t.plan(s, GOAL, converge(10), narrow)
    if r2.get("span_keep") is not None:
        assert not r2["span_keep"]["kept"]


def test_fwfs_keeps_the_span_only_if_a_w_wide_chord_runs_through_the_convergence_zone():
    s = state(0.)
    t = ChordRulesTracker(G, ChordRulesConfig(**dict(NEW, rotate=False, layered=True, span_keep=True,
                                                      span_keep_mode="fwfs")))
    xc = t.frame(s, GOAL)["track"][0][0] + .3
    a = math.radians(10)
    def pinch(sign):          # converge before xc, diverge after: the streamline gap comes back to W
        def f(p):
            p = np.atleast_2d(p)
            k = np.where(p[:, 0] < xc, sign, -sign) * math.sin(a)
            return np.stack((np.full(len(p), math.cos(a)), k), 1)
        return f
    fields = [pinch(1.), pinch(-1.)]
    t.reset(3.)
    _, r = t.plan(s, GOAL, fields, wide)
    assert r["span_keep"]["mode"] == "fwfs" and r["span_keep"]["kept"] and abs(r["moved_span_m"] - r["width_m"]) < 1e-9
    # a narrow gap at the waist: the W-wide chord fails there, so the pair converges
    door = lambda p: ~((np.abs(np.atleast_2d(p)[:, 0] - xc) < .05) & (np.abs(np.atleast_2d(p)[:, 1]) > .3))
    t.reset(3.)
    _, r2 = t.plan(s, GOAL, fields, door)
    assert not r2["span_keep"]["kept"] and r2["span_keep"]["reason"] == "chord_failed"
    assert r2["moved_span_m"] < r2["width_m"] - 1e-3
    # streamlines that never separate again: no end of the zone, the pair converges
    t.reset(3.)
    _, r3 = t.plan(s, GOAL, converge(10), wide)
    assert not r3["span_keep"]["kept"]


def test_1212_flow_scan_direction_follows_the_streamlines():
    """improve-20261212 variant scan_mode="flow": u from the two streamline points ahead; blend when they stop."""
    t = ChordRulesTracker(G, ChordRulesConfig(track_point="corner", scan_mode="flow", scan_look_m=.5))
    s = state(0.)
    t.reset(3.)
    fr = t.frame(s, GOAL)
    d = np.array([1., 1.]) / math.sqrt(2)
    u, *_ = t.scan(s, fr, [uniform(d), uniform(d)])
    assert fr["scan_source"] == "flow" and np.allclose(u, d)
    fr = t.frame(s, GOAL)
    u, *_ = t.scan(s, fr, [uniform(d), lambda p: np.full((len(np.atleast_2d(p)), 2), np.nan)])
    assert fr["scan_source"] == "blend" and np.allclose(u, [1., 0.])
    t0 = ChordRulesTracker(G, ChordRulesConfig(track_point="corner"))      # default: R1 unchanged
    t0.reset(3.)
    fr = t0.frame(s, GOAL)
    u, *_ = t0.scan(s, fr, [uniform(d), uniform(d)])
    assert fr["scan_source"] == "blend" and np.allclose(u, [1., 0.])
