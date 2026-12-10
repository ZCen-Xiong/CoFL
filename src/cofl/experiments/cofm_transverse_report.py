"""Audit cached transverse-section AMB rollouts and render representative replays."""

from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
from itertools import combinations
import json
from pathlib import Path
from statistics import median

import numpy as np

from cofl.experiments.cofm_actual_endpoint_closed_loop import GEOMETRY, clearance
from cofl.experiments.cofm_feedback_audit import plane_audit
from cofl.experiments.cofm_forward_endpoint_evaluate import mask_query
from cofl.experiments.cofm_long_train import atomic_json
from cofl.experiments.cofm_research_bounded_adapters import matched_world
from cofl.experiments.cofm_storage import measure_storage
from cofl.runtime.temporal_field import ego_points
from cofl.simulation.amb import AmbState, clearance_report, transition_clearance_report, wrap_angle
from cofl.simulation.video import H264Writer


BASELINE = Path("artifacts/cof-m/section-bridge-20261202")
NUM_TOL = 1e-7
PROGRESS_TIE_M = .001
PERIOD_S = .2
CLEARANCE_M = .02
PARTIAL = {"deadline", "execution_error", "observation_error", "capacity_reserve", "running"}


def read_json(path):
    return json.loads(path.read_bytes())


def audit_observation(row, state, pose, issues):
    folder = Path(row["observation_directory"])
    yaw = GEOMETRY.camera_pose(state)["heading_rad"]
    expected_pos = [-(state.y + pose["origin_y"]), pose["floor_y"] + pose.get("camera_height_m", .2),
                    -(state.x + pose["origin_x"])]
    expected_rot = np.array([0, np.sin(yaw / 2), 0, np.cos(yaw / 2)])
    request = read_json(folder / "requested-poses.json")[0]
    actual_rot = np.asarray(request["rotation_xyzw_habitat"])
    if not np.allclose(request["position_habitat"], expected_pos, atol=NUM_TOL, rtol=0):
        issues.append("render request position differs from feedback")
    if min(np.linalg.norm(actual_rot - expected_rot), np.linalg.norm(actual_rot + expected_rot)) > NUM_TOL:
        issues.append("render request rotation differs from Arm1 camera heading")
    if abs(wrap_angle(row["camera_yaw"] - yaw)) > NUM_TOL:
        issues.append("camera heading differs from Arm1 camera heading")
    for name in ("000000-rgb.png", "000000-depth.npy", "000000-valid.npy"):
        if not (folder / name).is_file() or not (folder / name).stat().st_size:
            issues.append(f"missing cached observation {name}")


def audit_seed(seed, state, goal, camera_yaw, issues, twin=None):
    """Check the chosen chord against its world-space COG-to-goal section.

    ``twin``: (seed width, goal offset) of the twin-goal variant, whose chord is fixed rather than the
    feedback width and whose two goals must sit on the goal perpendicular."""
    pair = np.asarray(seed["points_world"], dtype=float)
    axis = goal - state.xy
    axis /= np.linalg.norm(axis)
    if twin is not None:
        goals = np.asarray(seed.get("twin_goals_world", np.nan * np.ones((2, 2))), dtype=float)
        normal = np.array([-axis[1], axis[0]])
        if not (np.allclose(np.linalg.norm(goals - goal, axis=1), twin[1], atol=NUM_TOL, rtol=0)
                and np.allclose((goals - goal) @ axis, 0., atol=NUM_TOL, rtol=0)
                and np.isclose(abs((goals[1] - goals[0]) @ normal), 2 * twin[1], atol=NUM_TOL, rtol=0)):
            issues.append("twin goals are not offset on the goal perpendicular")
    chord = pair[1] - pair[0]
    distance = (pair.mean(axis=0) - state.xy) @ axis
    offset = abs((pair.mean(axis=0) - state.xy) @ np.array([-axis[1], axis[0]]))
    comparisons = (
        (abs(chord @ axis), 0.0, "chord is not transverse to COG-to-goal axis"),
        (np.linalg.norm(chord), GEOMETRY.outer_spans(state.q)[1] if twin is None else twin[0],
         "chord differs from feedback width" if twin is None else "chord differs from twin seed width"),
        (seed["width_m"], np.linalg.norm(chord), "recorded chord width differs from geometry"),
        (seed["distance_m"], distance, "recorded section distance differs from geometry"),
        (abs(seed["midpoint_offset_m"]), offset, "recorded midpoint offset differs from geometry"),
    )
    for actual, expected, error in comparisons:
        if not np.isclose(actual, expected, rtol=0, atol=NUM_TOL):
            issues.append(error)
    if not mask_query(pair, state, camera_yaw).all():
        issues.append("seed lies outside the declared query cone")
    if seed.get("endpoint_support") != [True, True]:
        issues.append("selected seed lacks claimed support for one or both endpoints")
    if not -NUM_TOL <= distance <= np.linalg.norm(goal - state.xy) + seed.get("terminal_scan_extension_m",0.) + NUM_TOL:
        issues.append("seed section lies outside the COG-to-goal segment")


def query_support(pairs, state, yaw, radius, observation):
    points = pairs.reshape(-1, 2)
    coordinates = ego_points(points, state.xy, yaw)
    forward, left = coordinates.T
    radial = np.linalg.norm(coordinates, axis=1)
    supported = mask_query(points, state, yaw, observation) & (radial <= radius)
    stable = (abs(forward - .05) > NUM_TOL) & (abs(forward - abs(left)) > NUM_TOL)
    stable &= (abs(radial - radius) > NUM_TOL) & (abs(radial - 5.) > NUM_TOL)
    if observation is not None:
        _, depth, _ = observation
        height, width = depth.shape
        project_u = width / 2 - width / 2 * left / np.maximum(forward, .05)
        from cofl.planning.wide_streamline_guidance import SENSING
        project_v = height / 2 + width / 2 * (SENSING["camera_height_m"] - SENSING["support_plane_m"]) / np.maximum(forward, .05)
        u = np.clip(np.rint(project_u).astype(int), 0, width - 1)
        v = np.clip(np.rint(project_v).astype(int), 0, height - 1)
        stable &= (abs(project_u - np.floor(project_u) - .5) > 1e-4)
        stable &= (abs(project_v - np.floor(project_v) - .5) > 1e-4)
        measured = depth[v, u]
        stable &= ~np.isfinite(measured) | (abs(forward - measured) > NUM_TOL)
    return (supported.reshape(-1, 2).all(axis=1), stable.reshape(-1, 2).all(axis=1))


def audit_sampled_scan(seed, row, state, goal, method, config, issues):
    """Reevaluate every preceding discrete candidate for camera support, without the decoder."""
    delta = goal - state.xy
    goal_distance = np.linalg.norm(delta)
    if goal_distance <= NUM_TOL or seed.get("status") not in ("selected", "no_supported_transverse_seed"):
        return None
    if "observation_directory" not in row:
        issues.append("seed scan has no saved RGB-D observation")
        return None
    observation = None
    if method!="transverse_cone":
        folder = Path(row["observation_directory"])
        depth = np.load(folder / "000000-depth.npy", mmap_mode="r", allow_pickle=False)
        valid = np.load(folder / "000000-valid.npy", mmap_mode="r", allow_pickle=False)
        observation = None, depth, valid
    axis = delta / goal_distance
    normal = np.array([-axis[1], axis[0]])
    radius = config.get("sector_radius_m", 5.)
    section_step = config.get("section_step_m", .01)
    offset_step = config.get("offset_step_m", .01)
    width = GEOMETRY.outer_spans(state.q)[1]
    length = min(goal_distance+seed.get("terminal_scan_extension_m",0.), radius)
    stations = np.r_[np.arange(0, length, section_step), length]
    selected_index = seed.get("section_index")
    selected = seed["status"] == "selected"
    margin = seed.get("seed_support_margin_m", 0.)

    def sampled_support(pairs):
        supported, stable = query_support(pairs, state, row["camera_yaw"], radius, observation)
        if margin:
            for offset in ([margin, 0.], [-margin, 0.], [0., margin], [0., -margin]):
                probe, unambiguous = query_support(pairs + offset, state, row["camera_yaw"], 5., observation)
                supported &= probe
                stable &= unambiguous
        return supported, stable

    if selected:
        if not isinstance(selected_index, int) or not 0 <= selected_index < len(stations):
            issues.append("recorded seed index lies outside sampled stations")
            return None
        if not np.isclose(stations[selected_index], seed["distance_m"], atol=NUM_TOL, rtol=0):
            issues.append("recorded section distance differs from sampled station index")
        positive_offsets = np.arange(offset_step, radius, offset_step)
        representable = np.any(np.isclose(np.r_[0., positive_offsets], abs(seed["midpoint_offset_m"]),
                                           atol=NUM_TOL, rtol=0))
        if not representable:
            issues.append("recorded midpoint offset is outside the sampled grid")
        pair = np.asarray(seed["points_world"], dtype=float)[None]
        supported, stable = sampled_support(pair)
        if not supported[0] and stable[0]:
            issues.append("selected seed lacks cached camera support")
        boundary = not stable[0]
        last_station = selected_index + 1
    else:
        positive_offsets = np.arange(offset_step, radius, offset_step)
        boundary = False
        last_station = len(stations)
    offsets = np.r_[0., np.stack((-positive_offsets, positive_offsets), axis=1).ravel()]
    for start in range(0, last_station, 16):
        chunk = stations[start:min(start + 16, last_station)]
        indices = start + np.arange(len(chunk))[:, None]
        earlier = np.ones((len(chunk), len(offsets)), dtype=bool)
        if selected:
            earlier &= (indices < selected_index) | (abs(offsets) < abs(seed["midpoint_offset_m"]) - NUM_TOL)
        choices = np.argwhere(earlier)
        if not len(choices):
            continue
        center = state.xy + chunk[choices[:, 0], None] * axis + offsets[choices[:, 1], None] * normal
        pairs = center[:, None] + np.array([-.5, .5])[None, :, None] * width * normal
        supported, stable = sampled_support(pairs)
        robust = np.flatnonzero(supported & stable)
        if len(robust):
            station, offset = choices[robust[0]]
            violated = "nearer supported section" if not selected or start + station < selected_index else "more centered supported chord"
            issues.append(f"cached scan found {violated} at station {start + station} offset {offsets[offset]:.4f} m")
            return "contradiction"
        boundary |= bool(np.any(supported & ~stable))
    return "near_camera_boundary" if boundary else "verified"


def audit_reference(plan, tips, measured_span, issues):
    raw = np.asarray(plan["raw_endpoints_world"])
    seed = raw[0]
    reference = np.asarray(plan["paired_reference_world"])
    if reference.shape != tips.shape:
        issues.append("saved reference has a different shape from executable endpoint samples")
        return
    if len(raw) < 2 or not np.allclose(reference[0], seed, atol=NUM_TOL, rtol=0):
        issues.append("paired reference does not start at both injection points")
        return
    for arm in (0,1):
        polyline=raw[:,arm]
        lengths=np.linalg.norm(np.diff(polyline,axis=0),axis=1)
        edge=np.diff(polyline,axis=0)
        delta=reference[:,arm,None]-polyline[None,:-1]
        fraction=np.clip(np.sum(delta*edge[None],axis=2)/np.maximum(lengths**2,1e-24),0.,1.)
        deviation=np.linalg.norm(delta-fraction[:,:,None]*edge[None],axis=2)
        matching=np.argmin(deviation,axis=1)
        if np.max(deviation[np.arange(len(reference)),matching])>NUM_TOL:
            issues.append("paired endpoint samples leave their source streamline")
        distance=np.r_[0.,np.cumsum(lengths)][matching]+fraction[np.arange(len(reference)),matching]*lengths[matching]
        if np.any(np.diff(distance)<-NUM_TOL):
            # A self crossing can have several zero-distance matches. Require
            # an ordered explanation before treating it as a reversal.
            last=0.
            all_s=np.r_[0.,np.cumsum(lengths)][None,:-1]+fraction*lengths[None]
            for errors,stations in zip(deviation,all_s):
                feasible=stations[(errors<=NUM_TOL)&(stations>=last-NUM_TOL)]
                if not len(feasible):
                    issues.append("paired endpoint reverses along its source streamline")
                    break
                last=float(feasible.min())
    if plan.get("pairing")=="same_longitudinal_section":
        chord=seed[1]-seed[0]
        cross=np.abs((reference[:,1]-reference[:,0])@np.array([-chord[1],chord[0]]))
        if np.max(cross)>NUM_TOL:
            issues.append("same-station reference contains different longitudinal sections")
    expected = tips[0] + (reference - seed)
    projection = plan.get("shape_projection")
    if projection is not None:
        source = np.asarray(plan["unconstrained_endpoint_path_world"])
        if source.shape != expected.shape or not np.allclose(source, expected, atol=NUM_TOL, rtol=0):
            issues.append("pre-projection motion differs from the transported dual-streamline displacement")
        if projection["applied"]:
            chord = expected[:, 1] - expected[:, 0]
            width = np.linalg.norm(chord, axis=1)
            if np.any(width <= NUM_TOL):
                issues.append("projection uses a degenerate span direction")
                return
            if not np.isclose(projection["held_span_m"], measured_span, atol=NUM_TOL, rtol=0):
                issues.append("projection did not hold the measured span")
            expected = expected.mean(axis=1)[:, None, :] + (
                np.array([-.5, .5])[None, :, None] * projection["held_span_m"] * (chord / width[:, None])[:, None, :])
        correction = np.linalg.norm(expected - source, axis=2).max() if source.shape == expected.shape else np.inf
        if not np.isclose(correction, projection["max_endpoint_correction_m"], atol=NUM_TOL, rtol=0):
            issues.append("shape projection correction differs from independently computed movement")
    if not np.allclose(tips, expected, atol=NUM_TOL, rtol=0):
        issues.append("motion is inconsistent with reference displacement or declared shape projection")


def audit_transition(start, end, dt, minimum_span, maximum_span, point_clearance, issues):
    GEOMETRY.validate(end)
    displacement = np.linalg.norm(end.xy - start.xy)
    yaw = abs(wrap_angle(end.yaw - start.yaw))
    dq = abs(end.q - start.q)
    width = GEOMETRY.outer_spans(end.q)[1]
    limits = (
        (displacement, .2 * dt, "COG speed"),
        (yaw, .8 * dt, "yaw speed"),
        (2 * dq, .25 * dt, "span speed"),
        (displacement + dq + .5 * yaw, .5 * dt, "combined entity speed"),
        (width, maximum_span, "uncommanded widening"),
        (minimum_span, width, "uncommanded narrowing during hold"),
    )
    for actual, bound, name in limits:
        if actual > bound + NUM_TOL:
            issues.append(f"{name} outside limit ({actual:.8g} vs {bound:.8g})")
    return transition_clearance_report(GEOMETRY, start, end, point_clearance)["clearance_lower_bound_m"]


def audit_episode(case, episode, protocol=None):
    world = matched_world(case)
    meta = read_json(Path(case["scene_manifest"]))
    # Camera height and body band of the scene (defaults: historical 0.20 m camera, 15-25 cm band).
    from cofl.planning.wide_streamline_guidance import set_sensing_geometry, support_plane_for
    camera_height = float(meta["config"].get("camera_height", .2))
    band = (meta.get("teacher_free_source") or {}).get("band_relative_floor_m", [.15, .25])
    set_sensing_geometry(camera_height, *band, support_plane_m=support_plane_for(episode["method"], camera_height, band))
    pose = dict(meta["raster"], camera_height_m=camera_height)
    goal = np.asarray(case["goal"])
    # Start pose: the case's initial state, or the declared Arm1-to-goal alignment of it (contiguous study).
    actual = AmbState(**case["initial_amb"]["state"])
    clearance_limit = float(episode.get("contact_clearance_m", CLEARANCE_M))
    alignment = episode.get("start_alignment")
    start_issues = []
    if alignment and alignment.get("applied"):
        turned = AmbState(actual.x, actual.y, float(actual.yaw + alignment["turn_rad"]), actual.q)
        declared = AmbState(**episode["start_state"])
        if not (np.isclose(turned.x, declared.x) and np.isclose(turned.y, declared.y) and np.isclose(turned.q, declared.q)
                and abs(float(np.angle(np.exp(1j * (turned.yaw - declared.yaw))))) < 1e-9):
            start_issues.append("declared start alignment does not match the case start")
        actual = declared
    elif "start_state" in episode and AmbState(**episode["start_state"]) != actual:
        start_issues.append("start state differs from the case without a declared alignment")
    accepted = [actual]
    issues = []
    selections = Counter()
    checks = Counter()
    rejections = Counter()
    limits = []
    truth_vetoes = []
    terminal_plan = {}
    config = (protocol or {}).get("transverse_config", {})

    def point_clearance(points):
        return clearance(world, points)

    initial = float(clearance_report(GEOMETRY, actual, point_clearance)["clearance_lower_bound_m"])
    if alignment and alignment.get("applied") and alignment.get("rotation_sweep_clearance_m") is not None:
        original = AmbState(**alignment["original"])
        n = max(1, int(np.ceil(abs(np.degrees(alignment["turn_rad"])) / 5.)))
        poses = [AmbState(original.x, original.y, float(original.yaw + alignment["turn_rad"] * k / n), original.q)
                 for k in range(n + 1)]
        sweep = min(transition_clearance_report(GEOMETRY, a, b, point_clearance)["clearance_lower_bound_m"]
                    for a, b in zip(poses, poses[1:]))
        if sweep < clearance_limit - 1e-9 or not np.isclose(sweep, alignment["rotation_sweep_clearance_m"], atol=1e-8):
            start_issues.append("start alignment rotation sweep fails the contact limit or differs from the record")
        checks["start_alignment_rotations"] += 1
    issues.extend(f"start: {x}" for x in start_issues)
    for tick, row in enumerate(episode["records"]):
        tick_issues = []
        state = AmbState(**row["state"])
        if state != actual:
            tick_issues.append("feedback disagrees with last accepted command")
        if not np.isclose(row["timestamp_s"], tick * PERIOD_S, atol=NUM_TOL, rtol=0):
            tick_issues.append("feedback clock did not advance by one period")
        if "observation_directory" in row:
            audit_observation(row, state, pose, tick_issues)
            checks["requested_rgbd_poses"] += 1
        plan = row.get("plan", {})
        rejections.update(plan.get("search", {}).get("rejections", {}))
        terminal_plan = plan
        seed = plan.get("seed")
        if seed and seed.get("status") == "terminal_approach":
            checks["terminal_approach_periods"] += 1
        elif seed and episode["method"] not in ("transverse_old_seeds", "dual_old_seeds"):
            twin = None
            if episode["method"].startswith("twin") or "twin_goals_world" in seed:
                twin_config = (protocol or {}).get("dual_configs", {}).get(episode["method"], {})
                twin = (twin_config.get("twin_seed_width_m", .80), twin_config.get("twin_offset_m", .40))
            if seed.get("scheme") in ("contiguous_section", "chord_flow_section", "chord_flow_corridor"):
                # Contiguous chain: the chosen pair spans the feedback width on its COG-to-goal perpendicular;
                # support comes from current + history frames (chord-flow: all episode frames, open look-back),
                # so the current-cone check does not apply.
                pair = np.asarray(seed["points_world"], dtype=float)
                axis = (goal - state.xy) / np.linalg.norm(goal - state.xy)
                if not np.isclose(np.linalg.norm(pair[1] - pair[0]), GEOMETRY.outer_spans(state.q)[1], atol=NUM_TOL) or \
                        not np.isclose(abs((pair[1] - pair[0]) @ axis), 0., atol=NUM_TOL) or \
                        not np.isclose((pair.mean(axis=0) - state.xy) @ axis, seed["distance_m"], atol=NUM_TOL) or \
                        seed["distance_m"] > seed["chain_end_station_m"] + NUM_TOL:
                    tick_issues.append("contiguous seed geometry differs from the feedback section")
                checks["contiguous_seed_geometry"] += 1
                if plan.get("goals_world") is not None:
                    # Twin goals: on the goal perpendicular, symmetric about the goal, at the declared offset
                    # (half the current Arm2/4 span with twin_offset_from_span, else twin_offset_m; 0 without twin).
                    config = (protocol or {}).get("dual_configs", {}).get(episode["method"], {})
                    offset = (GEOMETRY.outer_spans(state.q)[1] / 2 if config.get("twin_offset_from_span")
                              else config.get("twin_offset_m", .40) if config.get("twin", True) else 0.)
                    goals = np.asarray(plan["goals_world"], dtype=float)
                    if not (np.allclose(np.linalg.norm(goals - goal, axis=1), offset, atol=NUM_TOL, rtol=0)
                            and np.allclose((goals - goal) @ axis, 0., atol=NUM_TOL, rtol=0)
                            and np.allclose(goals.mean(axis=0), goal, atol=NUM_TOL, rtol=0)):
                        tick_issues.append("twin goals differ from the declared offset on the goal perpendicular")
                    checks["twin_goal_geometry"] += 1
            elif seed.get("scheme") == "history_tip":
                # History-frame tip seeds: each seed lies within the declared radius of its measured tip.
                radius = (protocol or {}).get("dual_configs", {}).get(episode["method"], {}).get("tip_seed_radius_m", .10)
                tips = GEOMETRY.pair_from_state(state, 1)
                gaps = np.linalg.norm(np.asarray(seed["points_world"]) - tips, axis=1)
                if np.any(gaps > radius + NUM_TOL) or not np.allclose(gaps, seed["tip_seed_distance_m"], atol=.011, rtol=0):
                    tick_issues.append("history tip seed is not within the declared radius of the measured tip")
                checks["history_tip_seed_geometry"] += 1
            elif seed.get("points_world") is not None:
                audit_seed(seed, state, goal, row["camera_yaw"], tick_issues, twin)
                checks["seed_chord_geometry"] += 1
            contig_study = episode["method"] in (protocol or {}).get("contig_eval", {})
            if twin is None and contig_study:
                # Contiguous-section study groups use twin goal-conditioned fields and current+history support
                # (also when no seed was found): the cached single-field scan replay does not apply.
                twin = "contig_study"
            if twin is not None:
                # Two goal-conditioned fields: the cached single-field nearest-section replay does not apply.
                checks["twin_seed_scan_not_replayed"] += 1
            # These two diagnostic policies impose model/teacher prefix validity in addition to camera support.
            source = None if (twin is not None or seed.get("scheme") == "contiguous_section"
                              or "prefix" in episode["method"] or episode["method"].endswith("_teacher")) else \
                audit_sampled_scan(seed, row, state, goal, episode["method"], config, tick_issues)
            if source:
                checks[f"seed_sampled_scan_{source}"] += 1
        if "executed_state" in row:
            if "observation_directory" not in row:
                tick_issues.append("executed command has no RGB-D observation")
            decision = plan.get("decision", "unspecified")
            selections[decision] += 1
            substeps = [AmbState(**item) for item in plan["execution_substeps"]]
            command = AmbState(**row["executed_state"])
            dt = float(plan["execution_dt_s"])
            if not substeps or command != substeps[-1] or not np.isclose(
                    len(substeps) * dt, PERIOD_S, atol=NUM_TOL, rtol=0):
                tick_issues.append("executed states do not form one complete control period")
            tips = np.asarray([GEOMETRY.pair_from_state(x, 1) for x in [state] + substeps])
            reported_tips = np.asarray(plan["bridge_preview_endpoints"][:len(tips)])
            if reported_tips.shape != tips.shape or not np.allclose(reported_tips, tips, atol=NUM_TOL, rtol=0):
                tick_issues.append("executed track differs from saved endpoint references")
            widths = np.linalg.norm(tips[:, 1] - tips[:, 0], axis=1)
            if "raw_endpoints_world" in plan and not decision.endswith("_station") and \
                    decision != "terminal_hold_approach":
                audit_reference(plan, tips, widths[0], tick_issues)
            else:
                # Station tracking and terminal approach do not transport a streamline displacement;
                # sweeps, rates and observations are still audited below.
                checks["reference_scheme_not_transport"] += 1
            axis = (goal - state.xy) / np.linalg.norm(goal - state.xy)
            progress = (command.xy - state.xy) @ axis
            forward_offsets = (tips[:, 1] - tips[:, 0]) @ axis
            hold = decision.startswith("hold")
            minimum_width = widths[0] - .005 if hold else 0.0
            clearance_values = [audit_transition(a, b, dt, minimum_width, widths[0], point_clearance, tick_issues)
                                for a, b in zip([state] + substeps, substeps)]
            if clearance_values and min(clearance_values) < clearance_limit - 1e-9:
                tick_issues.append(f"executed swept clearance below {clearance_limit * 100:g} cm")
            claimed = [x["clearance_lower_bound_m"] for x in row.get("truth_substep_sweeps", [])]
            if len(claimed) != len(clearance_values) or not np.allclose(claimed, clearance_values, atol=1e-8, rtol=0):
                tick_issues.append("saved swept clearance differs from cached replay audit")
            actual = command
            accepted.extend(substeps)
            checks["executed_control_periods"] += 1
            checks["executed_sweep_substeps"] += len(clearance_values)
            travel = np.linalg.norm(np.diff(tips, axis=0), axis=2).sum(axis=0)
            limits.append(dict(tick=tick, span_start_m=float(widths[0]), span_end_m=float(widths[-1]),
                               span_min_m=float(widths.min()), span_max_m=float(widths.max()),
                               endpoint_travel_m=travel.tolist(),
                               endpoint_velocity_jump_m_s=plan.get("endpoint_velocity_jump_m_s"),
                               goal_axis_progress_m=float(progress),
                               endpoint_forward_offsets_m=forward_offsets.tolist(),
                               minimum_swept_clearance_m=float(min(clearance_values)) if clearance_values else None))
        elif "truth_sweep" in row:
            truth_vetoes.append(dict(tick=tick, minimum_swept_clearance_m=row["truth_sweep"]["clearance_lower_bound_m"]))
        issues.extend(dict(tick=tick, error=reason) for reason in sorted(set(tick_issues)))

    if initial < clearance_limit and (checks["executed_control_periods"] or episode["status"] != "unsafe_initial_state"):
        issues.append(dict(error="initial full-body clearance below 2 cm"))
    if "final_state" not in episode or AmbState(**episode["final_state"]) != actual:
        issues.append(dict(error="terminal state disagrees with replayed state"))
    if checks["executed_control_periods"] != episode.get("executed_periods"):
        issues.append(dict(error="runtime and independent executed-period counts differ"))
    gate = plane_audit(accepted, case.get("coverage"))
    passed = gate["full_proxy_candidate_plane_pass"] is True
    goal_distance = float(np.linalg.norm(actual.xy - goal))
    reached = bool(goal_distance <= .10 + NUM_TOL and episode["status"] == "goal_reached")
    if passed != episode.get("pass_aperture") or reached != episode.get("reached_goal"):
        issues.append(dict(error="runtime and independent outcome differ"))
    if not np.isclose(episode.get("goal_distance_m", goal_distance), goal_distance, atol=NUM_TOL, rtol=0):
        issues.append(dict(error="runtime and independent final goal distances differ"))
    terminal_rejections = terminal_plan.get("search", {}).get("rejections", {})
    peak = max(terminal_rejections.values(), default=0)
    dominant = sorted(key for key, count in terminal_rejections.items() if count == peak and peak)
    return dict(verified=not issues, issues=issues, counts=dict(checks), decisions=dict(selections),
                pass_aperture=passed, reached_goal=reached, gate=gate, truth_vetoes=truth_vetoes,
                travel_m=sum(float(np.linalg.norm(b.xy - a.xy)) for a, b in zip(accepted, accepted[1:])),
                net_goal_progress_m=float(np.linalg.norm(accepted[0].xy - goal)) - goal_distance,
                initial_clearance_m=initial, period_metrics=limits, candidate_rejections=dict(rejections),
                terminal_rejections=terminal_rejections, dominant_terminal_rejections=dominant)


def video_frame(axis, image_axis, depth_axis, case, row, wall, xx, yy, bounds, status):
    from matplotlib.patches import Circle
    from PIL import Image

    axis.clear()
    image_axis.clear()
    image_axis.axis("off")
    depth_axis.clear()
    depth_axis.axis("off")
    axis.contourf(xx, yy, wall, [-.5, .5, 1.5], colors=["#f8f5ee", "#4a645e"])
    gate = case.get("coverage")
    if gate:
        direction = np.asarray(gate["gap_axis"], dtype=float)
        offset = np.array([-direction[1], direction[0]]) * gate["allowed_lateral_radius_m"] / np.linalg.norm(direction)
        center = np.array(gate["gap_center"])
        axis.plot(*np.stack((center - offset, center + offset)).T, "--", color="#a87523")
    state = AmbState(**row["state"])
    axis.plot(*np.stack((state.xy, case["goal"])).T, ":", color="#585250")
    axis.scatter(*case["goal"], c="#965f17", marker="*", s=65)
    for name, start, end, radius in GEOMETRY.parts(state):
        if name.startswith("arm"):
            axis.plot(*np.stack((start, end)).T, color="#244f68", lw=4)
        else:
            axis.add_patch(Circle(start, radius, color="#266b83", alpha=.66))
    plan = row.get("plan", {})
    for key, color in (("raw_endpoints_world", "#715ca3"),
                       ("bridge_preview_endpoints", "#2c8558" if "executed_state" in row else "#c64c35")):
        if key in plan and len(plan[key]):
            for line in np.asarray(plan[key]).transpose(1, 0, 2):
                axis.plot(*line.T, color=color, lw=1.7)
    seed = plan.get("seed", {})
    if seed and seed.get("points_world") is not None:
        axis.plot(*np.asarray(seed["points_world"]).T, "o--", color="#6e3293", markersize=3)
    if "observation_directory" in row:
        folder = Path(row["observation_directory"])
        with Image.open(folder / "000000-rgb.png") as frame:
            image_axis.imshow(frame.convert("RGB"))
        image_axis.set_title("RGB at the current feedback pose")
        depth = np.load(folder / "000000-depth.npy", allow_pickle=False)
        valid = np.load(folder / "000000-valid.npy", allow_pickle=False)
        depth_axis.imshow(np.ma.masked_where(~valid.astype(bool) | ~np.isfinite(depth), depth),
                          cmap="viridis", vmin=0., vmax=4.)
        depth_axis.set_title("Depth (0–4 m)")
    caption = plan.get("decision", plan.get("status", status))
    axis.set(xlim=(bounds.xmin, bounds.xmax), ylim=(bounds.ymin, bounds.ymax),
             aspect="equal", xlabel="World X (m)", ylabel="World Y (m)")
    axis.set_title(f"t={row['timestamp_s']:.1f}s · Arm2/4 {100 * GEOMETRY.outer_spans(state.q)[1]:.1f} cm\n"
                   + caption.replace("_", " "), fontsize=9)


def render_replay(path, case, episode):
    import cv2
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure

    world = matched_world(case)
    bounds = world.bounds
    xx, yy = np.meshgrid(np.linspace(bounds.xmin, bounds.xmax, 180),
                         np.linspace(bounds.ymin, bounds.ymax, 160))
    wall = world.raster.point_clearance(xx, yy) <= 0
    fig = Figure(figsize=(14.4, 4.8), dpi=100)
    canvas = FigureCanvasAgg(fig)
    axis, image_axis, depth_axis = fig.subplots(1, 3, gridspec_kw={"width_ratios": [1.45, 1, 1]})
    fig.subplots_adjust(left=.06, right=.98, bottom=.12, top=.83, wspace=.16)
    writer = H264Writer(path, 5, (1440, 480))
    if not writer.isOpened():
        raise RuntimeError("ffmpeg H.264 encoder unavailable")
    try:
        records = episode["records"]
        for row in records + records[-1:] * 5:
            video_frame(axis, image_axis, depth_axis, case, row, wall, xx, yy, bounds, episode["status"])
            canvas.draw()
            writer.write(cv2.cvtColor(np.asarray(canvas.buffer_rgba()), cv2.COLOR_RGBA2BGR))
    finally:
        writer.release()
    capture = cv2.VideoCapture(str(path))
    try:
        readable, _ = capture.read()
        if not readable:
            raise RuntimeError("Rendered movie failed decode verification")
    finally:
        capture.release()


def summarize(rows, case_ids, methods):
    output = {}
    for method in methods:
        for split, expected in case_ids.items():
            group = [item for item in rows if item["method"] == method and item["case"] in expected]
            verified = [item for item in group if item.get("verification", {}).get("verified")]
            finished = [item for item in verified if item["status"] not in PARTIAL]
            pass_count = sum(item["verification"]["pass_aperture"] for item in finished)
            reach_count = sum(item["verification"]["reached_goal"] for item in finished)
            sweep_count = sum(item["verification"]["counts"].get("executed_sweep_substeps", 0) for item in verified)
            veto_count = sum(len(item["verification"]["truth_vetoes"]) for item in verified)
            rejected = Counter()
            dominant_terminal = Counter()
            sample_scans = Counter()
            for item in verified:
                rejected.update(item["verification"]["candidate_rejections"])
                sample_scans.update({name: count for name, count in item["verification"]["counts"].items()
                                      if name.startswith("seed_sampled_scan_")})
                if item["status"] != "goal_reached":
                    tied = item["verification"]["dominant_terminal_rejections"]
                    dominant_terminal[" + ".join(tied) if tied else "unclassified"] += 1
            output[f"{method}/{split}"] = dict(expected=len(expected), cached=len(group), verified=len(verified),
                finished=len(finished), moved=sum(item.get("executed_periods", 0) > 0 for item in finished),
                safety_audited_passages=pass_count, safety_audited_goal_arrivals=reach_count,
                safety_audited_pass_and_arrive=sum(item["verification"]["pass_aperture"] and
                                                  item["verification"]["reached_goal"] for item in finished),
                verified_geometry_substeps=sweep_count, scored_truth_vetoes=veto_count,
                candidate_rejections=dict(rejected),
                dominant_terminal_rejections_by_episode=dict(dominant_terminal),
                sampled_seed_checks=dict(sample_scans),
                statuses=dict(Counter(item["status"] for item in group)))
    return output


def archived_comparison(root, protocol, cases):
    if root is None:
        return None
    archived = read_json(root / "report.json")
    baseline_protocol = read_json(root / "final" / "protocol.json")
    same_model = baseline_protocol["checkpoint_sha256"] == protocol["checkpoint_sha256"]
    same_manifest = baseline_protocol["cases_sha256"] == protocol["cases_sha256"]
    rows = [item for item in archived["rows"] if item["route"] in cases]
    return dict(source=str(root / "report.json"), same_checkpoint=same_model, same_manifest=same_manifest,
                matched_rows=len(rows), groups=archived["groups"] if same_model and same_manifest else None,
                _rows={item["route"]: {"historical_section": item["new"], "historical_tangent": item["old"]}
                       for item in rows} if same_model and same_manifest else {})


def compare_paired_progress(rows, case_ids, methods):
    audited = {(item["case"], item["method"]): item for item in rows
               if item["status"] not in PARTIAL and item["verification"].get("verified")}
    comparisons = {}
    for first, second in combinations(methods, 2):
        for split, ids in case_ids.items():
            paired = []
            for case_id in sorted(ids):
                a, b = audited.get((case_id, first)), audited.get((case_id, second))
                if a is None or b is None:
                    continue
                va, vb = a["verification"], b["verification"]
                paired.append(dict(case=case_id, first_net_goal_progress_m=va["net_goal_progress_m"],
                                   second_net_goal_progress_m=vb["net_goal_progress_m"],
                                   first_passed=va["pass_aperture"], second_passed=vb["pass_aperture"],
                                   first_terminal=a["status"], second_terminal=b["status"]))
            delta = [item["first_net_goal_progress_m"] - item["second_net_goal_progress_m"] for item in paired]
            comparisons[f"{first}__{second}/{split}"] = dict(first=first, second=second,
                eligible_pairs=len(ids), verified_finished_pairs=len(paired),
                first_better=sum(x > PROGRESS_TIE_M for x in delta),
                second_better=sum(x < -PROGRESS_TIE_M for x in delta),
                tied=sum(abs(x) <= PROGRESS_TIE_M for x in delta), progress_tie_tolerance_m=PROGRESS_TIE_M,
                median_first_minus_second_progress_m=median(delta) if delta else None,
                first_only_pass=sum(item["first_passed"] and not item["second_passed"] for item in paired),
                second_only_pass=sum(item["second_passed"] and not item["first_passed"] for item in paired),
                paired=paired)
    return comparisons


def build_report(root, cases_path, baseline_root, video_directory=None):
    protocol = read_json(root / "protocol.json")
    summary = read_json(root / "summary.json")
    case_hash = sha256(cases_path.read_bytes()).hexdigest()
    if case_hash != protocol["cases_sha256"]:
        raise ValueError("Requested case manifest differs from the rollout protocol")
    requested = [item for item in read_json(cases_path)["cases"] if item["split"] in protocol["split"]]
    cases = {item["id"]: item for item in requested}
    if len(cases) != len(requested):
        raise ValueError("Case manifest contains duplicate IDs")
    baseline = archived_comparison(baseline_root, protocol, set(cases))
    archived = baseline.pop("_rows") if baseline else {}
    rows = []
    keys = set()
    for info in summary["rows"]:
        case_id, method = info["case"], info["method"]
        key = (case_id, method)
        if key in keys or method not in protocol["methods"] or case_id not in cases:
            raise ValueError(f"Duplicate or undeclared rollout {key}")
        keys.add(key)
        episode_path = root / case_id / method / "episode.json"
        try:
            episode = read_json(episode_path)
            if not all(episode[k] == info[k] for k in ("case", "method", "split", "status")):
                raise ValueError("Episode identity does not match summary")
            verification = audit_episode(cases[case_id], episode, protocol)
        except (OSError, ValueError, KeyError, IndexError, TypeError) as error:
            verification = dict(verified=False, issues=[dict(error=str(error))])
        rows.append(dict(info, episode=str(episode_path), verification=verification,
                         geometry_proven=cases[case_id].get("geometry_proven"), historical=archived.get(case_id)))
    case_ids = {split: {item["id"] for item in requested if item["split"] == split} for split in protocol["split"]}
    case_ids["all"] = set(cases)
    groups = summarize(rows, case_ids, protocol["methods"])
    main_method = protocol["methods"][0] if len(protocol["methods"]) == 1 else "transverse"
    main = groups.get(f"{main_method}/all", {})
    test = groups.get(f"{main_method}/test", {})
    complete = (summary["complete"] and len(keys) == len(cases) * len(protocol["methods"]) and
                all(item["status"] not in PARTIAL for item in rows))
    early = (complete and all(row["verification"]["verified"] for row in rows) and
             main.get("finished") == 100 and main["safety_audited_passages"] >= 60 and
             test.get("expected", 0) > 0 and
             test["safety_audited_passages"] * 2 >= test["expected"])
    videos = {}
    video_method = main_method
    if video_directory and video_method in protocol["methods"]:
        samples = [row for row in rows if row["method"] == video_method and row["verification"].get("verified")
                   and row["verification"].get("counts", {}).get("requested_rgbd_poses", 0)]
        for name, passed in (("success", True), ("failure", False)):
            candidates = [row for row in samples if row["verification"]["pass_aperture"] is passed]
            if candidates:
                sample = max(candidates, key=lambda row: (row["split"] == "test", row.get("executed_periods", 0)))
                filename = video_directory / f"{video_method.split('_')[0]}-{name}.mp4"
                try:
                    render_replay(filename, cases[sample["case"]], read_json(Path(sample["episode"])))
                    videos[name] = dict(case=sample["case"], file=str(filename))
                except (ImportError, OSError, ValueError, RuntimeError) as error:
                    videos[name] = dict(case=sample["case"], error=str(error))
    return dict(complete=complete, early_completion_qualified=bool(early), protocol=protocol,
                nominal_threshold=dict(routes=100, safe_passages=60, test_safe_pass_fraction=.5),
                groups=groups, geometry_proven_routes=sum(item.get("geometry_proven") is True for item in requested),
                paired_progress=compare_paired_progress(rows, case_ids, protocol["methods"]),
                episodes_with_verification_errors=sum(not item["verification"]["verified"] for item in rows),
                baseline=baseline, rows=rows, videos=videos, capacity=measure_storage(Path.cwd(), refresh=True),
                audit_scope="Independent 9-part geometric sweep recomputation on saved feedback and substeps. "
                            "Observation checks verify saved camera requests and RGB-D files. "
                            "Seed replay checks chord geometry and searches earlier camera-supported sampled candidates "
                            "assuming finite decoder outputs. Camera boundary rounding ambiguities are counted separately. "
                            "Passage uses the frozen candidate plane, while goal arrival uses the independent 10 cm test.")


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True, type=Path, help="Runner directory containing protocol.json")
    parser.add_argument("--cases", required=True, type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--baseline-root", type=Path, default=BASELINE)
    parser.add_argument("--no-baseline", action="store_true")
    parser.add_argument("--no-video", action="store_true")
    args = parser.parse_args()
    output = args.output or args.root / "audit-report.json"
    output.parent.mkdir(parents=True, exist_ok=True)
    result = build_report(args.root, args.cases, None if args.no_baseline else args.baseline_root,
                          None if args.no_video else output.parent)
    atomic_json(output, result)
    print(json.dumps({k: result[k] for k in ("complete", "early_completion_qualified", "groups",
                                             "episodes_with_verification_errors", "videos")}))


if __name__ == "__main__":
    main()
