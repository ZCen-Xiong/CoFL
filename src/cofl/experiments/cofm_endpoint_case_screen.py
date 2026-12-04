"""Screen recorded Matterport routes for distinct, geometry-certified AMB tasks."""

from argparse import ArgumentParser
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import asdict
import json
from pathlib import Path

import numpy as np

from cofl.experiments.cofm_actual_endpoint_closed_loop import GEOMETRY, clearance
from cofl.experiments.cofm_feedback_audit import plane_audit
from cofl.experiments.cofm_long_train import atomic_json
from cofl.experiments.cofm_storage import require_headroom
from cofl.generation.mesh_band_raster import MeshBandRaster, build_case_band
from cofl.planning.point_field import PointTeacher
from cofl.simulation.amb import AmbState, transition_clearance_report, wrap_angle
from cofl.simulation.amb_geometry_search import resample, solve


def world_gate(metadata, point):
    raster = metadata["raster"]
    return np.array([point[0] + raster["origin_x"],
                     point[1] + raster["origin_y"], raster["floor_y"]])


def task_from_route(route, index, manifest, *, require_recorded_crossing):
    poses = json.loads((Path(route["directory"]) / "poses.json").read_text())
    path = np.asarray([pose["state_xy"] for pose in poses])
    gate = np.asarray(route["measured_gap_point_fine_xy"])
    closest = int(np.argmin(np.linalg.norm(path - gate, axis=1)))
    axis = path[min(closest + 4, len(path) - 1)] - path[max(0, closest - 4)]
    if np.linalg.norm(axis) < .05:
        return None, None
    axis /= np.linalg.norm(axis)
    if require_recorded_crossing and ((path[0] - gate) @ axis >= -.39
            or (path[-1] - gate) @ axis <= .39
            or np.linalg.norm(path[-1] - np.asarray(route["goal"])) > .1):
        return None, None
    height = json.loads(manifest.read_text())
    state = AmbState(*path[0], poses[0]["heading_rad"] - np.pi / 4, -.01)
    case = dict(id=f"recorded-geometry-{index:04d}", source_route_index=index,
                scene_manifest=str(manifest), scene_id=route["scene_id"],
                house_id=route["house_id"], split=route["split"], gap_key=str(route["candidate_index"]),
                start=path[0].tolist(), goal=route["goal"], initial_amb=dict(state=asdict(state)),
                source_scene=height["source_scene"], scene_dataset=height.get("scene_dataset"),
                measured_gap_width_m=route["measured_width_m"], width_bucket=route["width_bucket"],
                initial_goal_distance_m=float(np.linalg.norm(path[0] - np.asarray(route["goal"]))),
                coverage=dict(gap_center=gate.tolist(), gap_axis=axis.tolist(),
                              allowed_lateral_radius_m=route["measured_width_m"] / 2))
    return case, path


def material_limited_witness(result, world):
    raw = [AmbState(**r["state"]) for r in result["trajectory"]]
    states = raw[:1]
    minimum = float("inf")
    for a, b in zip(raw, raw[1:]):
        yaw = wrap_angle(b.yaw - a.yaw)
        bound = np.linalg.norm(b.xy - a.xy) + abs(a.q - b.q) + .5 * abs(yaw)
        pieces = max(1, int(np.ceil(bound / .1 - 1e-9)))
        for t in np.linspace(0., 1., pieces + 1)[1:]:
            state = AmbState(*(a.xy + t * (b.xy - a.xy)), a.yaw + t * yaw, a.q + t * (b.q - a.q))
            swept = transition_clearance_report(GEOMETRY, states[-1], state,
                                                lambda p: clearance(world, p))
            minimum = min(minimum, swept["clearance_lower_bound_m"])
            states.append(state)
    return states, minimum


def fixed_shape_witness(path, world, initial, gate_axis):
    """Try a stationary reconfiguration followed by translation along the scaffold."""
    points = resample(path, .02)
    heading = np.arctan2(gate_axis[1], gate_axis[0]) - GEOMETRY.arm1_axis_offset_rad
    for offset, q in ((0, 0), (0, .10), (0, -.10),
                      (np.pi / 4, 0), (np.pi / 4, .10), (np.pi / 4, -.10)):
        # The robot has twofold symmetry. Keep the nearest physical yaw branch.
        yaw = initial.yaw + wrap_angle(2 * (heading + offset - initial.yaw)) / 2
        probe = AmbState(0., 0., yaw, q)
        for _, a, b, radius in GEOMETRY.parts(probe):
            length = np.linalg.norm(b - a)
            count = max(1, int(np.ceil(length / .01)))
            offsets = np.linspace(a, b, count + 1)
            sample = (points[:, None, :] + offsets[None, :, :]).reshape(-1, 2)
            if clearance(world, sample).min() < .02 + radius + length / (2 * count) + .01:
                break
        else:
            dyaw, dq = yaw - initial.yaw, q - initial.q
            turns = max(1, int(np.ceil(max(abs(dyaw) / .16, abs(dq) / .025,
                                           (abs(dq) + .5 * abs(dyaw)) / .1))))
            states = [AmbState(initial.x, initial.y, initial.yaw + t * dyaw, initial.q + t * dq)
                      for t in np.linspace(0., 1., turns + 1)]
            if any(transition_clearance_report(GEOMETRY, a, b, lambda p: clearance(world, p))
                   ["clearance_lower_bound_m"] < .02 for a, b in zip(states, states[1:])):
                continue
            states.extend(AmbState(*xy, yaw, q) for xy in points[1:])
            return dict(path_found=True, trajectory=[dict(state=asdict(s)) for s in states])
    return None


def qualify(case, path, world, output, seconds, rejections, *, quick_witness=False):
    initial = AmbState(**case["initial_amb"]["state"])
    result = fixed_shape_witness(path, world, initial, case["coverage"]["gap_axis"]) if quick_witness else None
    if result is None:
        result = solve(path, lambda p: clearance(world, p), geometry=GEOMETRY,
                       initial_q=initial.q, initial_yaw=initial.yaw,
                       yaw_step_deg=7.5, max_states=8000, max_seconds=seconds)
    if not result["path_found"]:
        rejections[result["status"]] += 1
        return None
    states, minimum = material_limited_witness(result, world)
    gate = plane_audit(states, case["coverage"])
    if minimum < .02 or not gate["full_proxy_candidate_plane_pass"]:
        rejections["independent_sweep_below_2cm" if minimum < .02 else "witness_did_not_clear_gate"] += 1
        return None
    witness = output / "witness.json"
    output.mkdir(parents=True, exist_ok=True)
    atomic_json(witness, dict(states=[asdict(s) for s in states], period_s=.2,
                minimum_swept_clearance_m=minimum, gate=gate))
    return dict(case, geometry_proven=True, geometry_calibration=str(witness))


def authored_witness(case, mesh, output, seconds, rejections, *, quick_witness):
    """Pick new start/goal pairs from opposite sides of the recorded aperture."""
    grid_x = mesh.x[np.flatnonzero(np.isclose(mesh.x / .1, np.round(mesh.x / .1)))]
    grid_y = mesh.y[np.flatnonzero(np.isclose(mesh.y / .1, np.round(mesh.y / .1)))]
    x, y = np.meshgrid(grid_x, grid_y)
    points = np.column_stack((x.ravel(), y.ravel()))
    world = mesh.to_world(case["start"], case["goal"])
    values = clearance(world, points)
    offset = points - case["coverage"]["gap_center"]
    axis = np.asarray(case["coverage"]["gap_axis"])
    along = offset @ axis
    across = abs(offset @ np.array([-axis[1], axis[0]]))
    # Margin around a neutral full body. Favor approaching the gate over
    # selecting a distant open area that is disconnected from it.
    ranking = np.argsort(np.linalg.norm(offset, axis=1) + across - .4 * values, kind="stable")
    starts = ranking[(along[ranking] < -.52) & (values[ranking] >= .45)][:12]
    goals = ranking[(along[ranking] > .52) & (values[ranking] >= .45)][:12]
    if not len(starts) or not len(goals):
        rejections["no_open_approach_departure_pair"] += 1
        return None
    attempts = 0
    reachability = [(i, j) for i in starts for j in goals
                    if 1.05 <= np.linalg.norm(points[j] - points[i]) <= 3.5]
    # Interleave goals and starts so a single bad endpoint doesn't consume the budget.
    reachability.sort(key=lambda pair: (list(starts).index(pair[0]) + list(goals).index(pair[1]), pair))
    for i, j in reachability[:9]:
        start, goal = points[i], points[j]
        state = AmbState(*start, np.arctan2(*(goal - start)[::-1]) - np.pi / 4, -.01)
        target_world = mesh.to_world(start.tolist(), goal.tolist())
        for hard_clearance in (.24, .12):
            path = PointTeacher(target_world, clearance_m=hard_clearance).solve().rollout()
            if len(path) < 2:
                continue
            candidate = dict(case, id=case["id"] + "-new-start-goal", start=start.tolist(),
                             goal=goal.tolist(), initial_amb=dict(state=asdict(state)),
                             initial_goal_distance_m=float(np.linalg.norm(goal - start)),
                             authored_from_recorded_gate=True)
            accepted = qualify(candidate, path, target_world, output, seconds, rejections,
                               quick_witness=quick_witness)
            if accepted:
                return accepted
            attempts += 1
            if attempts >= 3:
                return None
    rejections["no_qualifying_authored_scaffold"] += 1
    return None


def screen_group(group, manifest, output, cached_mesh, route_limit, seconds, author, quick_witness):
    rejections = Counter()
    mesh = None
    mesh_folder = cached_mesh or output / "mesh"
    template = None
    for index, route in group[:route_limit]:
        case, path = task_from_route(route, index, manifest, require_recorded_crossing=not author)
        if case is None:
            rejections["recording_lacks_gate_approach_or_exit"] += 1
            continue
        if mesh is None:
            if cached_mesh:
                mesh = MeshBandRaster.load(cached_mesh)
            else:
                mesh = build_case_band(case)
                mesh.save(mesh_folder)
        case["mesh_band_directory"] = str(mesh_folder)
        template = case
        if author:
            break
        world = mesh.to_world(case["start"], case["goal"])
        accepted = qualify(case, path, world, output, seconds, rejections)
        if accepted:
            return dict(accepted=accepted, rejections=dict(rejections))
    if author and template is not None:
        accepted = authored_witness(template, mesh, output, seconds, rejections, quick_witness=quick_witness)
        return dict(accepted=accepted, rejections=dict(rejections))
    return dict(accepted=None, rejections=dict(rejections))


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--frozen", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--matched", type=Path, nargs="+", required=True)
    parser.add_argument("--author-endpoints", action="store_true")
    parser.add_argument("--try-fixed-shape", action="store_true")
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument("--route-limit", type=int, default=5)
    parser.add_argument("--seconds", type=float, default=4.)
    args = parser.parse_args()
    if min(args.workers, args.route_limit, args.seconds) <= 0:
        parser.error("Positive worker, route and search budgets required")
    require_headroom(Path.cwd(), reserve_bytes=1_000_000_000)
    args.output.mkdir(parents=True)
    routes = json.loads(args.dataset.read_text())["routes"]
    original = json.loads(args.frozen.read_text())["cases"]
    existing = defaultdict(list)
    for case in original:
        metadata = json.loads(Path(case["scene_manifest"]).read_text())
        existing[case["house_id"]].append(world_gate(metadata, case["coverage"]["gap_center"]))

    groups = defaultdict(list)
    for index, route in enumerate(routes):
        groups[(route["house_id"], route["candidate_index"])].append((index, route))
    cached = {}
    for root in args.matched:
        for path in sorted(root.glob("*/mesh/provenance.json")):
            info = json.loads(path.read_text())
            cached[Path(info["scene_manifest"]).resolve()] = path.parent

    # Sort by split, width class, house and source crop before observing outcomes.
    def priority(key):
        route = groups[key][0][1]
        return (["test", "validation", "train"].index(route["split"]),
                route["width_bucket"] != "65-85cm", key)

    rows, jobs = {}, {}
    for house, candidate in sorted(groups, key=priority):
        group = sorted(groups[(house, candidate)], key=lambda item: (-item[1]["frames"], item[0]))
        key = f"{house}-{candidate:02d}"
        manifest = args.dataset.parent.parent / "fine-scenes" / house / f"gap-{candidate:02d}" / "scene.json"
        try:
            metadata = json.loads(manifest.read_text())
            center = world_gate(metadata, group[0][1]["measured_gap_point_fine_xy"])
        except (OSError, KeyError) as error:
            rows[key] = dict(input_error=str(error), accepted=None)
            continue
        if any(np.linalg.norm(center - other) < .45 for other in existing[house]):
            rows[key] = dict(accepted=None, duplicate_gate=True)
            continue
        existing[house].append(center)
        jobs[key] = (group, manifest, args.output / key, cached.get(manifest.resolve()),
                     args.route_limit, args.seconds, args.author_endpoints, args.try_fixed_shape)
    atomic_json(args.output / "selection.json", dict(recorded_routes=len(routes),
                crop_groups=len(groups), unique_candidates=len(jobs), initial_cases=len(original),
                near_duplicate_cutoff_m=.45, route_limit=args.route_limit, seconds=args.seconds,
                author_endpoints=args.author_endpoints, try_fixed_shape=args.try_fixed_shape,
                ordered_keys=list(jobs)))
    def save():
        cases = [rows[key]["accepted"] for key in jobs if rows.get(key, {}).get("accepted")]
        atomic_json(args.output / "screen.json", dict(rows=rows, additional_count=len(cases),
                    total_cases=len(original) + len(cases), finished=len(rows) == len(groups)))
        atomic_json(args.output / "qualified.json", dict(cases=cases))

    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        futures = {pool.submit(screen_group, *value): key for key, value in jobs.items()}
        for future in as_completed(futures):
            key = futures[future]
            try:
                rows[key] = future.result()
            except (OSError, ValueError, KeyError) as error:
                rows[key] = dict(accepted=None, input_error=str(error))
            save()
            print(key, bool(rows[key]["accepted"]), rows[key].get("rejections", rows[key].get("input_error")), flush=True)
    save()


if __name__ == "__main__":
    main()
