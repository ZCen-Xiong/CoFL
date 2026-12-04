"""Evaluate ordered physical endpoint streamlines from actual AMB feedback."""
from argparse import ArgumentParser
from collections import Counter
from dataclasses import asdict, replace
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from cofl.experiments.cofm_feedback_audit import plane_audit
from cofl.experiments.cofm_gap_closed_loop import render
from cofl.experiments.cofm_long_train import atomic_json
from cofl.experiments.cofm_map_benchmark import field_sampler
from cofl.experiments.cofm_multigap_evaluate import predict
from cofl.experiments.cofm_research_bounded_adapters import matched_world
from cofl.experiments.cofm_storage import require_headroom
from cofl.planning.actual_endpoint_flow import integrate_period
from cofl.planning.endpoint_flow import EndpointFlowConfig
from cofl.planning.point_field import PointTeacher
from cofl.runtime.temporal_field import polar_queries, world_vectors
from cofl.simulation.amb import AmbGeometry, AmbState, clearance_report, transition_clearance_report

GEOMETRY = AmbGeometry(arm1_axis_offset_rad=np.pi / 4)
CONFIG = replace(EndpointFlowConfig(), horizon_s=.2, require_perpendicular=False,
                 monotonic_shrink=False)
MARGIN = .02
GOAL_TOLERANCE = .10


def sector_field(model, rgb, depth, valid, goal, position, yaw, device):
    def sample(points):
        queries = polar_queries(points, position, yaw)
        supported = (abs(queries[:, 0]) <= 1) & (queries[:, 1] <= 1)
        values = np.full_like(points, np.nan, dtype=float)
        if supported.any():
            prediction = predict(model, rgb, depth, valid, goal, position, yaw,
                                 queries[supported].astype(np.float32), device)
            values[supported] = world_vectors(prediction, yaw)
        return values
    return sample


def clearance(world, points):
    x, y = np.asarray(points).T
    box = world.bounds
    edge = np.minimum.reduce((x - box.xmin, box.xmax - x, y - box.ymin, box.ymax - y))
    return np.minimum(edge, world.raster.point_clearance(x, y))


def episode(case, world, method, field, model, args, folder):
    initial = AmbState(**case["initial_amb"]["state"])
    goal = np.asarray(case["goal"])
    metadata = json.loads(Path(case["scene_manifest"]).read_text())
    service = SimpleNamespace(habitat_python=args.habitat_python)
    pairs = (1,) if getattr(args, "fixed_arm24", False) else (1, 0)
    config = getattr(args, "integration_config", CONFIG)

    def score(points):
        return clearance(world, points)

    records, states = [], [initial]
    initial_check = clearance_report(GEOMETRY, initial, score)
    minimum = initial_check["clearance_lower_bound_m"]
    status = "step_limit" if minimum >= MARGIN else "unsafe_initial_state"
    for step in range(args.max_steps if minimum >= MARGIN else 0):
        state = states[-1]
        if np.linalg.norm(state.xy - goal) <= GOAL_TOLERANCE:
            status = "goal_reached"
            break
        row = dict(step=step, timestamp_s=step * config.period_s, state=asdict(state),
                   camera=GEOMETRY.camera_pose(state))
        records.append(row)
        if method == "neural":
            frame = folder / f"frame-{step:04d}"
            row["observation_frame_directory"] = str(frame)
            try:
                yaw = row["camera"]["heading_rad"]
                rgb, depth, valid = render(service, metadata, state.xy, yaw, frame)
                field = sector_field(model, rgb, depth, valid, goal, state.xy, yaw, args.device)
            except (OSError, RuntimeError) as error:
                row["error"] = str(error)
                status = "observation_error"
                break

        plan = None
        row["pair_attempts"] = []
        # Try Arm2/4 first, then Arm1/3 only if the field/rates cannot
        # produce a reference. Geometry never triggers selection of another pair.
        for pair in pairs:
            trace, plan = integrate_period(GEOMETRY, state, pair, field, config)
            row["pair_attempts"].append(trace)
            if plan is not None:
                row["selected_pair"] = pair
                break
        if plan is None:
            reasons = {trace["status"] for trace in row["pair_attempts"]}
            status = next(iter(reasons)) if len(reasons) == 1 else "no_supported_reference"
            break
        row["proposed_state"] = asdict(plan[-1])
        checks = [
            transition_clearance_report(GEOMETRY, a, b, score)
            for a, b in zip(plan, plan[1:])
        ]
        row["swept_checks"] = checks
        proposed_min = min(check["clearance_lower_bound_m"] for check in checks)
        if proposed_min < MARGIN:
            status = "collision_proposal_rejected"
            break
        minimum = min(minimum, proposed_min)
        row["executed_state"] = asdict(plan[-1])
        row["executed_endpoint_tracking_error_m"] = trace["samples"][-1]["inverse_error_m"]
        states.extend(plan[1:])
    distance = float(np.linalg.norm(states[-1].xy - goal))
    if status == "step_limit" and distance <= GOAL_TOLERANCE:
        status = "goal_reached"
    plane = plane_audit(states, case.get("coverage"))
    arrival = status == "goal_reached"
    passed = plane["full_proxy_candidate_plane_pass"]
    return dict(case=case["id"], house_id=case["house_id"], split=case["split"],
                width_bucket=case.get("width_bucket"), distance_cohort=case.get("distance_cohort"),
                controller="amb", mode="B", method=method, status=status, records=records,
                reached_goal=arrival, passed_aperture=passed, success=arrival and passed is True,
                final_state=asdict(states[-1]), final_goal_distance_m=distance,
                minimum_executed_clearance_lower_bound_m=minimum, initial_clearance=initial_check,
                gate=plane, executed_periods=sum("executed_state" in row for row in records))


def run(args):
    require_headroom(Path.cwd(), reserve_bytes=2_000_000_000)
    cases = json.loads(args.cases.read_text())["cases"]
    if args.case_id:
        cases = [case for case in cases if case["id"] == args.case_id]
        if not cases:
            raise ValueError("Requested case is absent from the manifest")
    args.output.mkdir(parents=True)
    model = None
    if "neural" in args.methods:
        from cofl.models.cofm import CofMPolicy
        import torch
        if args.device == "cpu":
            torch.set_num_threads(min(4, torch.get_num_threads()))
        model = CofMPolicy.load(args.checkpoint).to(args.device).eval()
    protocol = dict(cases=str(args.cases), cases_sha256=hashlib.sha256(args.cases.read_bytes()).hexdigest(),
                    checkpoint=str(args.checkpoint),
                    checkpoint_sha256=hashlib.sha256(args.checkpoint.read_bytes()).hexdigest(),
                    methods=args.methods, mode="B", max_steps=args.max_steps, device=args.device,
                    geometry=GEOMETRY.description(), period_s=CONFIG.period_s,
                    integration_dt_s=CONFIG.integration_dt_s, goal_tolerance_m=GOAL_TOLERANCE,
                    hard_margin_m=MARGIN, selection=("Fixed Arm2/4" if args.fixed_arm24 else
                    "Arm2/4 then Arm1/3 on field/integration failure"),
                    motion="Physical endpoint seeds; shared rate scaling; execute every inverse substep",
                    safety="15–25 cm mesh and workspace; shared veto after selection; no reranking",
                    neural_input="Actual pose RGB-D and numeric goal; original forward sector support",
                    span="Both signs of coupled q change supported within mechanism travel")
    atomic_json(args.output / "protocol.json", protocol)
    episodes = []
    for case in cases:
        try:
            world = matched_world(case)
        except (ValueError, KeyError, OSError) as error:
            world_error = str(error)
            world = None
        for method in args.methods:
            folder = args.output / case["id"] / method
            folder.mkdir(parents=True)
            try:
                if world is None:
                    raise ValueError(world_error)
                field = field_sampler(PointTeacher(world).solve()) if method == "reference_teacher" else None
                result = episode(case, world, method, field, model, args, folder)
            except (ValueError, KeyError, OSError) as error:
                result = dict(case=case["id"], house_id=case["house_id"], split=case["split"],
                              method=method, status="invalid_input", error=str(error))
            atomic_json(folder / "episode.json", result)
            row = {key: value for key, value in result.items() if key not in ("records", "gate", "initial_clearance")}
            print(json.dumps(row), flush=True)
            episodes.append(row)
            counts = Counter((ep["method"], ep["status"]) for ep in episodes)
            atomic_json(args.output / "summary.json", dict(protocol=protocol, episodes=episodes,
                        counts={f"{m}:{status}": count for (m, status), count in sorted(counts.items())},
                        finished=len(episodes) == len(cases) * len(args.methods)))


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--cases", type=Path, required=True)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--case-id")
    parser.add_argument("--fixed-arm24", action="store_true", help="Keep Arm1 forward and integrate only transverse Arm2/4")
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--max-steps", type=int, default=200)
    parser.add_argument("--habitat-python", type=Path, default=Path(".habitat/cofm/bin/python"))
    parser.add_argument("--methods", choices=["reference_teacher", "neural"], nargs="+",
                        default=["reference_teacher", "neural"])
    args = parser.parse_args()
    if args.max_steps < 1:
        parser.error("--max-steps must be positive")
    run(args)


if __name__ == "__main__":
    main()
