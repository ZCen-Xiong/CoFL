"""Closed-loop evaluation of the pure flow-following chord tracker (flowturn-20261207).

    python -m cofl.experiments.cofm_pureflow_evaluate --cases CASES.json --split train,validation \
        --field net|goaldir|teacher [--checkpoint W.pt] --output DIR [--shard k/n] [--keep-frames]

The planner (cofl.planning.pure_flow) sees only the current RGB-D frame, its query support, the field toward each
twin goal and the actual Arm2/4 tips. The evaluator is the environment: it renders RGB-D at the feedback pose,
applies the actuator rate limits (cofl.simulation.amb.advance) and measures whole-body contact on the matched
mesh band (truth). Contact ends the episode ("collision"); nothing measured by the environment is given to the
planner. Start rule: rotate in place until Arm1 (camera) faces the goal (rate-limited; contact measured).

Fields (identical query support = mask_query of the current frame, virtual plane = camera - 0.25 m):
  net      frozen network, numeric goal = twin goal
  goaldir  unit vector to the twin goal (lower-bound control, no learned content)
  teacher  PointTeacher on the truth band toward the (2.5 cm-snapped) twin goal (privileged upper bound)
"""
from argparse import ArgumentParser
from dataclasses import asdict, replace
from datetime import datetime
from hashlib import sha256
import json
from pathlib import Path
import shutil
from types import SimpleNamespace

import numpy as np

from cofl.experiments.cofm_actual_endpoint_closed_loop import GEOMETRY, clearance
from cofl.experiments.cofm_feedback_audit import plane_audit
from cofl.experiments.cofm_forward_endpoint_evaluate import frozen_field, mask_query
from cofl.experiments.cofm_map_benchmark import field_sampler
from cofl.experiments.cofm_research_bounded_adapters import matched_world
from cofl.experiments.cofm_wide_guidance_evaluate import renderer
from cofl.planning.point_field import PointTeacher
from cofl.planning.pure_flow import PureFlowConfig, PureFlowTracker
from cofl.planning.chord_rules import ChordRulesConfig, ChordRulesTracker
from cofl.planning.wide_streamline_guidance import set_sensing_geometry, support_plane_for
from cofl.simulation.amb import AmbGeometry, AmbState, advance, clearance_report, transition_clearance_report, wrap_angle

HABITAT = Path(".habitat/cofm/bin/python")
GOAL_TOL = .10


def read(path):
    return json.loads(Path(path).read_text())


def file_sha(path):
    return sha256(Path(path).read_bytes()).hexdigest()


class Fields:
    def __init__(self, kind, world, model=None, device="cuda", teacher_clearance_m=.02, teacher_safety=(.02, 5.)):
        self.kind, self.world, self.model, self.device = kind, world, model, device
        self.teacher_clearance_m, self.teacher_safety = teacher_clearance_m, teacher_safety
        self.teacher_base, self.teacher_cache = None, {}

    def teacher(self, goal):
        if self.teacher_base is None:
            self.teacher_base = PointTeacher(self.world, clearance_m=self.teacher_clearance_m,
                                             safety_band_m=self.teacher_safety[0], safety_weight=self.teacher_safety[1])
        b = self.teacher_base
        cell = (int(np.argmin(abs(b.x - goal[0]))), int(np.argmin(abs(b.y - goal[1]))))
        if cell not in self.teacher_cache:
            b.world = replace(self.world, goal_xy=(float(b.x[cell[0]]), float(b.y[cell[1]])))
            self.teacher_cache[cell] = field_sampler(b.solve())
            if len(self.teacher_cache) > 64:
                self.teacher_cache.pop(next(iter(self.teacher_cache)))
        return self.teacher_cache[cell]

    def make(self, state, yaw, frame, goal):
        goal = np.asarray(goal, float)
        pose = SimpleNamespace(xy=state.xy)

        def supported(points):
            return mask_query(np.atleast_2d(points), pose, yaw, frame)
        if self.kind == "net" and getattr(self, "defined_head", None) is not None:
            return defined_field(self.model, self.defined_head, self.defined_threshold, pose, yaw, frame, goal, self.device)
        if self.kind == "net":
            field = frozen_field(self.model, pose, yaw, frame, goal, self.device)
            return lambda p: field(np.atleast_2d(p))
        if self.kind == "net_tmask":
            # improve-20261212 DIAGNOSTIC ORACLE (not deployable, uses the truth map): network values, undefined
            # wherever the teacher toward the same goal is undefined (obstacle band / unreachable)
            field = frozen_field(self.model, pose, yaw, frame, goal, self.device)
            truth = self.teacher(goal)

            def f(p):
                p = np.atleast_2d(p)
                v = field(p)
                return np.where(np.isfinite(truth(p)).all(1, keepdims=True), v, np.nan)
            return f
        if self.kind == "goaldir":
            def f(p):
                p = np.atleast_2d(p)
                d = goal[None] - p
                d = d / np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-9)
                return np.where(supported(p)[:, None], d, np.nan)
            return f
        if self.kind == "teacher":
            values = self.teacher(goal)

            def f(p):
                p = np.atleast_2d(p)
                return np.where(supported(p)[:, None], values(p), np.nan)
            return f
        raise ValueError(self.kind)


def defined_field(model, head, threshold, pose, yaw, frame, goal, device):
    """improve-20261212: the network field (vectors identical to frozen_field) left undefined where the learned
    definedness head (cofm_defined_train) gives P(teacher defined) < threshold. Same query support as frozen_field."""
    import torch
    from cofl.experiments.cofm_defined_train import query_features
    from cofl.runtime.temporal_field import polar_queries, rotation, world_vectors
    rgb, depth, valid = frame
    cache = {}

    bev_head = getattr(head, "kind", "mlp") == "bev"

    def context():
        if "c" not in cache:
            r = torch.as_tensor(rgb.copy(), device=device).permute(2, 0, 1)[None].float() / 255
            d = torch.as_tensor(depth, device=device)[None, None]
            v = torch.as_tensor(valid, device=device, dtype=torch.bool)[None, None]
            g = torch.as_tensor((goal - pose.xy) @ rotation(yaw), device=device, dtype=torch.float32)[None]
            with torch.inference_mode():
                if bev_head:
                    from cofl.experiments.cofm_defined_train import encode_parts
                    ctx, maps0, depth_m = encode_parts(model, r, d.float(), g, v)
                    cache["c"] = model.decoder.prepare_context(ctx)
                    cache["b"] = head.bev_map(model, maps0, depth_m, g)
                else:
                    cache["c"] = model.decoder.prepare_context(model.encode(rgb=r, depth=d, valid_mask=v, goal_ego=g))
        return cache["c"]

    def f(points):
        points = np.atleast_2d(points)
        values = np.full((len(points), 2), np.nan)
        vis = mask_query(points, pose, yaw, frame)
        if vis.any():
            q = torch.as_tensor(polar_queries(points[vis], pose.xy, yaw).astype(np.float32), device=device)[None]
            vec, keep = [], []
            with torch.inference_mode():
                for k in q.split(4096, dim=1):
                    feats = query_features(model.decoder, k, context())
                    d = model.decoder
                    vec.append((torch.nn.functional.normalize(d.dir_head(feats), dim=-1, eps=1e-08) * d.mag_head(feats))[0].cpu().numpy())
                    lg = head(model, feats, k, cache["b"]) if bev_head else head(feats)
                    keep.append((torch.sigmoid(lg)[0] >= threshold).cpu().numpy())
            v = world_vectors(np.concatenate(vec), yaw)
            v[~np.concatenate(keep)] = np.nan
            values[vis] = v
        return values
    return f


class DecoupledGeometry(AmbGeometry):
    """Diagnostic mechanism (not the real AMB): Arm1/3 stay at e0 while Arm2/4 follow e0 - q. Only the audit changes;
    the planner and the inverse geometry use Arm2/4 alone, so planning is identical."""

    arm13_m = None   # diagnostic override of the Arm1/3 length (default e0)

    def lengths(self, q: float):
        self.validate(AmbState(0, 0, q=q))
        a13 = self.e0_m if self.arm13_m is None else self.arm13_m
        return np.array([a13, self.e0_m - q, a13, self.e0_m - q])


def history_field(fields, past, goal, fuse=1, agree=0.):
    """Newest earlier frame whose query support holds the point (open look-back).

    1212 variants (improve-20261212, default off = unchanged): fuse = K > 1 averages the unit vectors of the K newest
    frames whose support holds the point (magnitude of the newest); agree = R > 0 leaves a point undefined where at
    least two such frames are fused and their mean resultant length is below R (the frames disagree on the direction).
    Both use only the field values and their support, nothing about the body."""
    built = [(SimpleNamespace(xy=s.xy), y, f, fields.make(s, y, f, goal)) for s, y, f in reversed(past)]
    if fuse > 1 or agree > 0:
        return _fused(built, max(int(fuse), 1), float(agree))

    def f(p):
        p = np.atleast_2d(p)
        out = np.full((len(p), 2), np.nan)
        todo = np.ones(len(p), bool)
        for pose, yaw, frame, fld in built:
            if not todo.any():
                break
            sup = todo & mask_query(p, pose, yaw, frame)
            if sup.any():
                out[sup] = fld(p[sup])
                todo &= ~sup
        return out
    return f


def _fused(built, fuse, agree):
    def f(p):
        p = np.atleast_2d(p)
        acc, cnt = np.zeros((len(p), 2)), np.zeros(len(p), int)
        mag = np.full(len(p), np.nan)
        for pose, yaw, frame, fld in built:
            todo = cnt < fuse
            if not todo.any():
                break
            sup = todo & mask_query(p, pose, yaw, frame)
            if not sup.any():
                continue
            idx = np.flatnonzero(sup)
            v = fld(p[idx])
            n = np.linalg.norm(v, axis=1)
            ok = np.isfinite(v).all(1) & (n > 1e-9)
            idx, v, n = idx[ok], v[ok], n[ok]
            first = cnt[idx] == 0
            mag[idx[first]] = n[first]
            acc[idx] += v / n[:, None]
            cnt[idx] += 1
        out = np.full((len(p), 2), np.nan)
        has = cnt > 0
        mean = acc[has] / cnt[has, None]
        r = np.linalg.norm(mean, axis=1)
        keep = r > 1e-9
        if agree > 0:
            keep &= (cnt[has] < 2) | (r >= agree)
        rows = np.flatnonzero(has)[keep]
        out[rows] = mean[keep] / r[keep, None] * mag[rows, None]
        return out
    return f


def episode(case, kind, model, args, folder, tracker, GEOMETRY=GEOMETRY):
    goal = np.asarray(case["goal"], float)
    meta = read(case["scene_manifest"])
    band = (meta.get("teacher_free_source") or {}).get("band_relative_floor_m", [.15, .25])
    camera = float(meta["config"].get("camera_height", .2))
    plane = support_plane_for("pureflow_vplane", camera, band)
    set_sensing_geometry(camera, *band, support_plane_m=plane)
    world = matched_world(case)
    fields = Fields(kind, world, model, args.device, args.teacher_clearance, (args.teacher_safety_band, args.teacher_safety_weight))
    fields.defined_head, fields.defined_threshold = getattr(args, "head_module", None), args.defined_threshold

    def env_clear(points):
        return clearance(world, points)
    state = AmbState(**case["initial_amb"]["state"])
    if args.start_q is not None:        # 12-11 rule E: start from the given configuration (0 = equal), pose kept
        state = AmbState(state.x, state.y, state.yaw, float(args.start_q))
    start = asdict(state)
    initial = clearance_report(GEOMETRY, state, env_clear)["clearance_lower_bound_m"]
    records, states, past = [], [state], []
    sweeps = []
    status = "step_limit"
    meta_out = dict(camera_height_m=camera, band_m=band, support_plane_m=plane, initial_clearance_m=initial)
    if initial < 0:
        status = "unsafe_initial_state"
    else:
        # start rule: rotate in place until Arm1 (camera) faces the goal; rate-limited, contact measured
        want = float(wrap_angle(np.arctan2(*(goal - state.xy)[::-1]) - GEOMETRY.arm1_axis_offset_rad))
        align = []
        while abs(wrap_angle(want - state.yaw)) > 1e-6 and len(align) < 30:
            nxt = advance(GEOMETRY, state, AmbState(state.x, state.y, want, state.q))
            sw = transition_clearance_report(GEOMETRY, state, nxt, env_clear)["clearance_lower_bound_m"]
            align.append(dict(state=asdict(state), executed_state=asdict(nxt), swept_clearance_m=sw))
            sweeps.append(sw)
            state = nxt
            states.append(state)
            if sw < 0:
                status = "collision_during_alignment"
                break
        meta_out["start_alignment"] = align
        if hasattr(tracker, "reset"):
            tracker.reset(np.linalg.norm(goal - state.xy))
        if status == "step_limit":
            with renderer(meta, folder, args.habitat_python) as render:
                for index in range(args.max_steps):
                    yaw = GEOMETRY.camera_pose(state)["heading_rad"]
                    row = dict(step=index, timestamp_s=index * .2, state=asdict(state), camera_yaw=yaw)
                    records.append(row)
                    try:
                        path, frame = render(index, state, yaw)
                    except (RuntimeError, OSError) as error:
                        row["error"] = str(error)
                        status = "observation_error"
                        break
                    row["observation_directory"] = str(path)
                    if np.linalg.norm(goal - state.xy) <= GOAL_TOL:
                        status = "goal_reached"
                        break
                    fr = tracker.frame(state, goal)
                    flds = [fields.make(state, yaw, frame, fr["twins"][i]) for i in range(2)]
                    pose = SimpleNamespace(xy=state.xy)

                    def supported(p, pose=pose, yaw=yaw, frame=frame):
                        return mask_query(np.atleast_2d(p), pose, yaw, frame)
                    hist = past[-tracker.config.history_frames:] + [(state, yaw, frame)]
                    if args.support == "history":     # diagnostic: newest frame (current first) that supports the point
                        flds = [history_field(fields, hist, fr["twins"][i], args.history_fuse, args.history_agree) for i in range(2)]
                        hp = [(SimpleNamespace(xy=s_.xy), y_, f_) for s_, y_, f_ in hist]

                        def supported(p, hp=hp):
                            p = np.atleast_2d(p)
                            ok = np.zeros(len(p), bool)
                            for pose_, yaw_, frame_ in hp:
                                ok |= mask_query(p, pose_, yaw_, frame_)
                            return ok
                    target, plan = tracker.plan(state, goal, flds, supported,
                                                history=lambda i: history_field(fields, hist, fr["twins"][i], args.history_fuse, args.history_agree))
                    row["plan"] = plan
                    past.append((state, yaw, frame))
                    if target is None:
                        status = plan["failure"]
                        break
                    nxt = advance(GEOMETRY, state, target)
                    sw = transition_clearance_report(GEOMETRY, state, nxt, env_clear)["clearance_lower_bound_m"]
                    row.update(executed_state=asdict(nxt), swept_clearance_m=sw,
                               rate_limited=bool(np.linalg.norm(nxt.xy - target.xy) > 1e-9 or
                                                 abs(wrap_angle(nxt.yaw - target.yaw)) > 1e-9 or abs(nxt.q - target.q) > 1e-9))
                    sweeps.append(sw)
                    state = nxt
                    states.append(state)
                    if sw < 0:
                        status = "collision"
                        break
                    if len(states) > 16 and np.linalg.norm(states[-1].xy - states[-16].xy) < .005:
                        status = "stalled"
                        break
    gate = plane_audit(states, case.get("coverage"), GEOMETRY)
    distance = float(np.linalg.norm(goal - state.xy))
    cog_pass = any(c.get("within_declared_aperture") for c in gate.get("ordered_COG_crossings", []))
    contact = bool(sweeps and min(sweeps) < 0) or initial < 0
    reached = status == "goal_reached"
    modes = [r.get("plan", {}).get("mode") for r in records if "plan" in r]
    return dict(case=case["id"], split=case["split"], house_id=case.get("house_id"), method=f"pureflow_{kind}",
                status=status, reached_goal=reached, goal_distance_m=distance, start_state=start,
                executed_periods=sum("executed_state" in r for r in records), gate=gate,
                pass_aperture=bool(gate.get("full_proxy_candidate_plane_pass")), cog_pass=bool(cog_pass),
                contact=contact, min_swept_clearance_m=min(sweeps) if sweeps else None,
                periods_below_2cm=int(sum(s < .02 for s in sweeps)),
                safe_arrival=bool(reached and not contact), success_cog=bool(reached and cog_pass and not contact),
                modes={m: modes.count(m) for m in set(modes)},
                span_saturations=sum(bool(r.get("plan", {}).get("span_saturated")) for r in records),
                rate_limited_periods=sum(bool(r.get("rate_limited")) for r in records),
                final_state=asdict(state), records=records, **meta_out)


def main():
    p = ArgumentParser()
    p.add_argument("--cases", type=Path, required=True)
    p.add_argument("--split", default="train,validation")
    p.add_argument("--ids", default="", help="comma-separated case ids (optional subset)")
    p.add_argument("--field", choices=["net", "goaldir", "teacher", "net_tmask"], required=True)   # net_tmask: 1212 diagnostic oracle
    p.add_argument("--checkpoint", type=Path)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--shard", default="0/1")
    p.add_argument("--max-steps", type=int, default=180)
    p.add_argument("--device", default="cuda")
    p.add_argument("--habitat-python", type=Path, default=HABITAT)
    p.add_argument("--keep-frames", action="store_true")
    p.add_argument("--no-history-fallback", action="store_true")
    p.add_argument("--execution", choices=["transfer", "tip_local", "track"], default="transfer")
    p.add_argument("--planner", choices=["pureflow", "rules"], default="pureflow",
                   help="rules = cofl.planning.chord_rules (user rules 2026-12-09); switch rules off with --no-blend etc.")
    p.add_argument("--no-blend", action="store_true"); p.add_argument("--no-chord-clear", action="store_true")
    p.add_argument("--no-rotate", action="store_true")
    p.add_argument("--a-min", type=float, default=60.); p.add_argument("--a-target", type=float, default=80.)
    p.add_argument("--rotor-radius", type=float, default=None, help="all four rotor radii in m (user 12-09: 0.085)")
    p.add_argument("--pivot", choices=["mid", "end"], default="mid", help="R3 pivot (diagnostic variant 'end')")
    p.add_argument("--rotate-rule", choices=["midpoint", "pivot"], default="midpoint",
                   help="R3 version: 12-09 chord turn about its midpoint, or the user's 12-10 stop-and-turn about the offending end")
    p.add_argument("--track-point", choices=["tip", "corner"], default="tip",
                   help="tracking point: rotor outer edge on the Arm2/4 axis (12-09) or front-outer vertex of the rotor's square (12-10)")
    p.add_argument("--inward-min", type=float, default=20.); p.add_argument("--pair-max", type=float, default=30.)
    p.add_argument("--release-inward", type=float, default=70.)
    p.add_argument("--spin-max", type=float, default=90.); p.add_argument("--spin-cooldown", type=float, default=.10)
    p.add_argument("--layered", action="store_true",
                   help="12-11 rule L: level-1 criteria (shift, P) re-select in planning only; the body pure-tracks the final chord")
    p.add_argument("--allow-back", action="store_true", help="rule L: allow re-selected chord ends behind the tracking points")
    p.add_argument("--reselect-ahead", type=float, default=0., help="rule L: continue the P re-selection on chords up to this far ahead (m)")
    p.add_argument("--reselect-incomplete", choices=["stop", "track"], default="stop",
                   help="rule L: safe stop when the re-selection does not complete, or track the level-0 chord (variant)")
    p.add_argument("--span-keep", action="store_true",
                   help="12-11 rule S: keep the span with the centred chord one period arc ahead when the whole band qualifies")
    p.add_argument("--span-keep-m", type=float, default=None, help="rule S look-ahead station (default: the period arc)")
    p.add_argument("--scan-mode", choices=["blend", "flow"], default="blend",
                   help="1212 variant: R1 scan direction from the R1 blend (default) or from the two streamlines ahead")
    p.add_argument("--scan-look", type=float, default=.5, help="1212 --scan-mode flow: streamline arc in m")
    p.add_argument("--span-keep-mode", choices=["ahead", "project", "width", "fwfs"], default="ahead",
                   help="rule S: straight to the chord one arc ahead, or spread the tracked pair back to the span (variant)")
    p.add_argument("--start-q", type=float, default=None, help="12-11 rule E: override the start q (0 = equal configuration)")
    p.add_argument("--decouple-13", action="store_true",
                   help="diagnostic: audit a hypothetical mechanism whose Arm1/3 keep length e0 (Arm2/4 unchanged)")
    p.add_argument("--arm13-length", type=float, default=None,
                   help="diagnostic: like --decouple-13 but Arm1/3 fixed at this length (e.g. 0.10 = almost no front overhang)")
    p.add_argument("--support", choices=["current", "history"], default="current",
                   help="diagnostic variant: chord qualification and fields from the current frame plus the history frames")
    p.add_argument("--teacher-clearance", type=float, default=.02, help="teacher field only (privileged oracle)")
    p.add_argument("--teacher-safety-band", type=float, default=.02,
                   help="teacher field only: PointTeacher safety band in m (default = dataset labels; 0.5 = CoFL-S 20 cells)")
    p.add_argument("--defined-head", type=Path, default=None,
                   help="1212: definedness head (cofm_defined_train) for --field net; undefined where P < threshold")
    p.add_argument("--defined-threshold", type=float, default=.5)
    p.add_argument("--history-fuse", type=int, default=1,
                   help="1212 variant, --support history only: average the unit vectors of the K newest supporting frames")
    p.add_argument("--history-agree", type=float, default=0.,
                   help="1212 variant: undefined where >= 2 fused frames have mean resultant length below this (0 = off)")
    p.add_argument("--teacher-safety-weight", type=float, default=5., help="teacher field only: safety cost slope per cell")
    p.add_argument("--deadline", required=True)
    a = p.parse_args()
    deadline = datetime.fromisoformat(a.deadline)
    splits = set(a.split.split(","))
    if "test" in splits and not (a.output / "preregistration.json").exists():
        raise SystemExit("test split requires a locked preregistration.json in the output directory")
    # Lock: preregistration.json must hash to the value in preregistration.sha256, and (checked below, before any
    # episode) the run's protocol must equal one of its locked run specs on every field the spec names.
    cases = [c for c in read(a.cases)["cases"] if c["split"] in splits]
    if a.ids:
        keep = set(a.ids.split(","))
        cases = [c for c in cases if c["id"] in keep]
    k, n = map(int, a.shard.split("/"))
    cases = cases[k::n]
    model = None
    if a.field in ("net", "net_tmask"):
        from cofl.models.cofm import CofMPolicy
        model = CofMPolicy.load(a.checkpoint).to(a.device).eval()
    a.head_module = None
    if a.defined_head is not None:
        from cofl.experiments.cofm_defined_train import load_head
        a.head_module, hd = load_head(a.defined_head, a.device, base=model)
        if a.checkpoint is None or file_sha(a.checkpoint) != hd["base_policy_sha256"]:
            raise SystemExit("--defined-head was trained on a different policy than --checkpoint")
    geometry = GEOMETRY if a.rotor_radius is None else replace(GEOMETRY, rotor_radius_13_m=a.rotor_radius,
                                                                 rotor_radius_24_m=a.rotor_radius)
    if a.decouple_13 or a.arm13_length is not None:
        geometry = DecoupledGeometry(**asdict(geometry))
        geometry.arm13_m = a.arm13_length
    if a.planner == "rules":
        tracker = ChordRulesTracker(geometry, ChordRulesConfig(
            history_fallback=not a.no_history_fallback, execution=a.execution, blend=not a.no_blend,
            chord_clear=not a.no_chord_clear, rotate=not a.no_rotate, a_min_deg=a.a_min, a_target_deg=a.a_target,
            pivot=a.pivot, rotate_rule=a.rotate_rule, track_point=a.track_point, inward_min_deg=a.inward_min,
            pair_max_deg=a.pair_max, release_inward_deg=a.release_inward, spin_max_deg=a.spin_max,
            spin_cooldown_m=a.spin_cooldown, layered=a.layered, no_back=not a.allow_back,
            reselect_ahead_m=a.reselect_ahead, reselect_incomplete=a.reselect_incomplete, span_keep=a.span_keep, span_keep_m=a.span_keep_m,
            span_keep_mode=a.span_keep_mode, scan_mode=a.scan_mode, scan_look_m=a.scan_look))
    else:
        tracker = PureFlowTracker(geometry, PureFlowConfig(history_fallback=not a.no_history_fallback, execution=a.execution))
    a.output.mkdir(parents=True, exist_ok=True)
    protocol = dict(cases=str(a.cases), cases_sha256=file_sha(a.cases), splits=sorted(splits), field=a.field,
                    checkpoint=str(a.checkpoint) if a.checkpoint else None,
                    checkpoint_sha256=file_sha(a.checkpoint) if a.checkpoint else None,
                    tracker=asdict(tracker.config), planner=a.planner, geometry=asdict(geometry), support=a.support, defined_head=str(a.defined_head) if a.defined_head else None, defined_head_sha256=file_sha(a.defined_head) if a.defined_head else None, defined_threshold=a.defined_threshold if a.defined_head else None, history_fuse=a.history_fuse, history_agree=a.history_agree, start_q=a.start_q, decouple_13=a.decouple_13, arm13_length=a.arm13_length,
                    rules_source_sha256=file_sha(Path(__file__).parents[1] / "planning/chord_rules.py") if a.planner == "rules" else None,
                    teacher_clearance_m=a.teacher_clearance,
                    teacher_safety_band_m=a.teacher_safety_band, teacher_safety_weight=a.teacher_safety_weight, max_steps=a.max_steps, goal_tolerance_m=GOAL_TOL,
                    planner_source_sha256=file_sha(Path(__file__).parents[1] / "planning/pure_flow.py"),
                    evaluator_source_sha256=file_sha(__file__))
    if "test" in splits:
        reg = a.output / "preregistration.json"
        lock = (a.output / "preregistration.sha256").read_text().split()[0]
        if file_sha(reg) != lock:
            raise SystemExit("preregistration.json does not match its locked sha256")
        specs = read(reg)["runs"]
        if not any(all(protocol.get(k) == v for k, v in spec.items()) for spec in specs):
            raise SystemExit("this run is not one of the preregistered runs")
    pf = a.output / "protocol.json"
    if pf.exists() and read(pf) != protocol:
        raise SystemExit("protocol mismatch with existing output")
    pf.write_text(json.dumps(protocol, indent=1))
    for case in cases:
        if datetime.now(deadline.tzinfo) >= deadline:
            print("deadline", flush=True)
            break
        folder = a.output / case["id"] / f"pureflow_{a.field}"
        if (folder / "episode.json").exists():
            continue
        folder.mkdir(parents=True, exist_ok=True)
        e = episode(case, a.field, model, a, folder, tracker, geometry)
        (folder / "episode.json").write_text(json.dumps(e, default=float))
        if not a.keep_frames:
            for d in folder.glob("frame-*"):
                shutil.rmtree(d, ignore_errors=True)
        print(json.dumps({k: e[k] for k in ("case", "status", "reached_goal", "cog_pass", "contact", "executed_periods",
                                             "goal_distance_m", "min_swept_clearance_m", "modes")}, default=float), flush=True)


if __name__ == "__main__":
    main()
