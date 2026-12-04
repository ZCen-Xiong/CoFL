"""Consolidate the 2026-12-03 dual-endpoint study: outcomes, attribution, failure stages, sensing diagnostics.

Reads runner output directories (one method each) and their independent audit reports
(cofm_transverse_report). Writes report.json and routes.csv. No rollout is re-run here.
"""
from argparse import ArgumentParser
from collections import Counter
import csv
from datetime import datetime
import hashlib
import json
from pathlib import Path
from zoneinfo import ZoneInfo

import numpy as np

from cofl.experiments.cofm_actual_endpoint_closed_loop import GEOMETRY, clearance
from cofl.experiments.cofm_forward_endpoint_evaluate import ego_points
from cofl.experiments.cofm_research_bounded_adapters import matched_world
from cofl.experiments.cofm_storage import measure_storage
from cofl.simulation.amb import AmbState

SPLITS = ("train", "validation", "test")
HISTORICAL = {
    "transverse (2026-12-02 main, no span hold)": "artifacts/cof-m/transverse-20261202/final",
    "transverse_span_fit (2026-12-02 variant A)": "artifacts/cof-m/transverse-20261202/final-variant",
}


def plain(o):
    return o.item() if hasattr(o, "item") else str(o)


def read(path):
    return json.loads(Path(path).read_text())


def episodes(root):
    out = {}
    for path in sorted(Path(root).glob("*/*/episode.json")):
        e = read(path)
        out[e["case"]] = (path, e)
    return out


def last_plan(e):
    rows = [r for r in e.get("records", []) if "plan" in r]
    return rows[-1]["plan"] if rows else {}


def outcome_rows(root, cases):
    rows = []
    for case_id, (path, e) in episodes(root).items():
        plan = last_plan(e)
        veto = next((r for r in e.get("records", []) if "truth_sweep" in r and "executed_state" not in r), None)
        spans = [GEOMETRY.outer_spans(r["state"]["q"])[1] for r in e.get("records", [])]
        rows.append(dict(case=case_id, method=e["method"], split=e["split"], house=e.get("house_id"),
                         gate_cluster=cases[case_id].get("gate_cluster") or case_id,
                         width_bucket=e.get("width_bucket"), status=e["status"],
                         failure_stage=("collision_truth_veto" if e["status"] == "post_selection_safety_veto"
                                        else plan.get("failure_stage")),
                         pass_aperture=bool(e.get("pass_aperture")), reached_goal=bool(e.get("reached_goal")),
                         success=bool(e.get("success")), executed_periods=e.get("executed_periods", 0),
                         goal_distance_m=e.get("goal_distance_m"),
                         initial_span_m=spans[0] if spans else None,
                         max_span_m=max(spans) if spans else None, min_span_m=min(spans) if spans else None,
                         truth_veto_clearance_m=veto["truth_sweep"]["clearance_lower_bound_m"] if veto else None,
                         episode=str(path)))
    return rows


def group_summary(rows):
    out = {}
    for split in SPLITS + ("all",):
        g = [r for r in rows if split == "all" or r["split"] == split]
        if not g:
            continue
        out[split] = dict(
            routes=len(g), safe_passages=sum(r["pass_aperture"] for r in g),
            safe_arrivals=sum(r["reached_goal"] for r in g), pass_and_arrive=sum(r["success"] for r in g),
            moved=sum(r["executed_periods"] > 0 for r in g), executed_periods=sum(r["executed_periods"] for r in g),
            truth_vetoes=sum(r["status"] == "post_selection_safety_veto" for r in g),
            status=dict(Counter(r["status"] for r in g)), failure_stage=dict(Counter(r["failure_stage"] for r in g)),
            distinct_passed_gates=sorted({r["gate_cluster"] for r in g if r["pass_aperture"]}),
            span_ever_widened_over_start_routes=sum((r["max_span_m"] or 0) > (r["initial_span_m"] or 0) + 1e-6
                                                    for r in g))
    return out


def paired(left, right):
    a = {r["case"]: r for r in left}
    b = {r["case"]: r for r in right}
    common = sorted(set(a) & set(b))
    def delta(key):
        return dict(left_only=sum(a[c][key] and not b[c][key] for c in common),
                    right_only=sum(b[c][key] and not a[c][key] for c in common),
                    both=sum(a[c][key] and b[c][key] for c in common))
    progress = [(a[c]["goal_distance_m"] or 0) - (b[c]["goal_distance_m"] or 0) for c in common]
    return dict(routes=len(common), passage=delta("pass_aperture"), arrival=delta("reached_goal"),
                final_goal_distance_left_minus_right_m=dict(
                    median=float(np.median(progress)) if progress else None,
                    left_closer=sum(p < -.01 for p in progress), right_closer=sum(p > .01 for p in progress)),
                same_status=sum(a[c]["status"] == b[c]["status"] for c in common))


def veto_observability(rows, cases):
    """For each truth veto: was the limiting truth obstacle ever inside an earlier camera view?"""
    out = []
    for row in rows:
        if row["status"] != "post_selection_safety_veto":
            continue
        e = read(row["episode"])
        case = cases[row["case"]]
        world = matched_world(case)
        record = next(r for r in e["records"] if "truth_sweep" in r and "executed_state" not in r)
        target = AmbState(**record["plan"]["connected_state"])
        best = None
        for name, a, b, radius in GEOMETRY.parts(target):
            for t in np.linspace(0, 1, 9):
                center = a + t * (b - a)
                ring = center + (radius + .03) * np.stack((np.cos(np.linspace(0, 2 * np.pi, 48, endpoint=False)),
                                                           np.sin(np.linspace(0, 2 * np.pi, 48, endpoint=False))), 1)
                c = clearance(world, ring)
                k = int(np.argmin(c))
                if best is None or c[k] < best[0]:
                    best = (float(c[k]), name, ring[k])
        point = best[2]
        seen_cone = seen_visible = False
        for r in e["records"]:
            if "observation_directory" not in r:
                continue
            state = AmbState(**r["state"])
            f, l = ego_points(point[None], state.xy, r["camera_yaw"])[0]
            if f > .05 and abs(l) <= f:
                seen_cone = True
                depth = np.load(Path(r["observation_directory"]) / "000000-depth.npy")
                valid = np.load(Path(r["observation_directory"]) / "000000-valid.npy")
                h, w = depth.shape
                u = int(np.clip(np.rint(w / 2 - w / 2 * l / f), 0, w - 1))
                rows = np.unique(np.clip(np.rint(h / 2 + w / 2 * (.20 - np.linspace(.15, .25, 11)) / f).astype(int),
                                         0, h - 1))
                band = depth[rows, u][valid[rows, u]]
                if len(band) and np.min(abs(band - f)) < .06:
                    seen_visible = True
            if r is record:
                break
        out.append(dict(case=row["case"], split=row["split"], limiting_part=best[1],
                        truth_clearance_m=row["truth_veto_clearance_m"], obstacle_point=point.tolist(),
                        obstacle_ever_in_camera_cone=seen_cone, obstacle_surface_seen_in_depth=seen_visible))
    parts = Counter(v["limiting_part"] for v in out)
    return dict(vetoes=len(out), never_in_camera_cone=sum(not v["obstacle_ever_in_camera_cone"] for v in out),
                never_seen_in_depth=sum(not v["obstacle_surface_seen_in_depth"] for v in out),
                limiting_parts=dict(parts), rows=out,
                scope="Nearest truth obstacle (15-25 cm mesh band) to the vetoed command's 9 parts, tested against "
                      "every earlier camera pose (90-degree cone; depth in the 15-25 cm band rows of that column within 6 cm).")


def integration_support_diagnostic(rows):
    """Where did each arm's CoFL-S path stop at the terminal integration-support failure?"""
    out = []
    for row in rows:
        if row["failure_stage"] != "integration_support":
            continue
        e = read(row["episode"])
        r = [x for x in e["records"] if "plan" in x][-1]
        plan = r["plan"]
        arms = plan.get("arm_integration") or {}
        state = AmbState(**r["state"])
        seed = np.asarray(plan["seed"]["points_world"])
        depth = np.load(Path(r["observation_directory"]) / "000000-depth.npy")
        local = ego_points(seed, state.xy, r["camera_yaw"])
        h, w = depth.shape
        margins = []
        for f, l in local:
            u = int(np.clip(np.rint(w / 2 - w / 2 * l / f), 0, w - 1))
            v = int(np.clip(np.rint(h / 2 + w / 2 * .2 / f), 0, h - 1))
            margins.append(float(depth[v, u] - f))
        out.append(dict(case=row["case"], split=row["split"], period=len(e["records"]) - 1,
                        supported_steps=arms.get("supported_steps"), stops=arms.get("stops"),
                        seed_local_forward_left=local.round(3).tolist(), seed_depth_minus_forward_m=margins,
                        section_distance_m=plan["seed"].get("distance_m")))
    at_surface = sum(min(abs(m) for m in x["seed_depth_minus_forward_m"]) < .03 for x in out)
    return dict(failures=len(out), first_period=sum(x["period"] == 0 for x in out),
                an_endpoint_within_3cm_of_a_depth_surface=at_surface,
                zero_step_arm=sum(min(x["supported_steps"] or [0]) == 0 for x in out), rows=out)


def audit_summary(root):
    path = Path(root) / "audit-report.json"
    if not path.exists():
        return None
    a = read(path)
    rows = a.get("rows", [])
    executed = sum(r["verification"].get("counts", {}).get("executed_sweep_substeps", 0) for r in rows)
    periods = sum(r["verification"].get("counts", {}).get("executed_control_periods", 0) for r in rows)
    issues = Counter()
    for r in rows:
        for issue in r["verification"].get("issues", []):
            text = issue.get("error", "")
            kind = ("seed_camera_support_check" if ("seed" in text or "cached scan" in text) else "execution_or_sweep")
            issues[kind] += 1
    return dict(issue_kinds=dict(issues),
                complete=a.get("complete"), verified=sum(r["verification"].get("verified", False) for r in rows),
                episodes=len(rows), verification_errors=a.get("episodes_with_verification_errors"),
                executed_periods=periods, executed_sweep_substeps=executed,
                audited_passages=sum(r["verification"].get("pass_aperture") is True for r in rows),
                audited_arrivals=sum(r["verification"].get("reached_goal") is True for r in rows),
                early_completion_qualified=a.get("early_completion_qualified"), videos=a.get("videos"))


def main():
    ap = ArgumentParser(description=__doc__)
    ap.add_argument("--study", type=Path, default=Path("artifacts/cof-m/dual-endpoint-20261203"))
    ap.add_argument("--cases", type=Path, default=Path("artifacts/cof-m/endpoint-100-20261201/frozen-cohort/cases.json"))
    ap.add_argument("--main", default="dual")
    args = ap.parse_args()
    cases = {c["id"]: c for c in read(args.cases)["cases"]}
    groups, all_rows = {}, {}
    category = {"final": "formal (preregistered 10:55 JST)", "diag": "privileged diagnostic (not deployable)",
                "explore": "exploratory, developed after the first formal round"}
    for prefix in ("final", "diag", "explore"):
        for root in sorted(args.study.glob(f"{prefix}-*")):
            if not root.is_dir() or not (root / "protocol.json").exists():
                continue
            method = read(root / "protocol.json")["methods"][0]
            rows = outcome_rows(root, cases)
            all_rows[method] = rows
            groups[method] = dict(category=category[prefix], directory=str(root), summary=group_summary(rows),
                                  independent_audit=audit_summary(root), complete=len(rows) == len(cases))
    historical = {}
    for name, root in HISTORICAL.items():
        rows = outcome_rows(root, cases)
        historical[name] = dict(directory=root, summary=group_summary(rows))
        all_rows[name] = rows
    main_rows = all_rows.get(args.main, [])
    attribution = {}
    for other, label in (("station", "tracking: transported displacement (left) vs station-indexed anticipation (right), exploratory"),
                         ("dual_old_integral", "integration: CoFL-S normalized (left) vs earlier synchronous (right), same seeds/tracking"),
                         ("dual_old_seeds", "selection: first transverse (left) vs earlier lattice (right), same integration/tracking"),
                         ("dual_literal_stride", "tracking: stride growth 1.25 (left) vs literal 1.0 (right)"),
                         ("dual_margin", "tracking: 2 cm measured clearance (left) vs 3 cm (right)"),
                         ("dual_next_section", "first section only (left) vs later-section variant (right)"),
                         ("transverse (2026-12-02 main, no span hold)", "tracking: 2026-12-03 hold-first (left) vs 2026-12-02 main (right)"),
                         ("transverse_span_fit (2026-12-02 variant A)", "tracking: 2026-12-03 (left) vs 2026-12-02 span-fit variant A (right)")):
        if other in all_rows and main_rows:
            attribution[other] = dict(comparison=label, **paired(main_rows, all_rows[other]))
    ladder = {}
    for left, right, label in (
            ("dual_teacher", "dual", "field: PointTeacher (left) vs frozen network (right); same depth-supported queries"),
            ("dual_teacher_full", "dual_teacher", "query domain: everywhere (left) vs depth-supported camera cone (right)"),
            ("dual_teacher_oracle", "dual_teacher_full", "planner safety: truth surface (left) vs measured depth hits (right)"),
            ("station_teacher_oracle", "dual_teacher_oracle", "tracking under perfect perception: station (left) vs dual (right)"),
            ("station", "dual", "tracking with the frozen network: station (left) vs dual (right)")):
        if left in all_rows and right in all_rows:
            ladder[f"{left} vs {right}"] = dict(comparison=label, **paired(all_rows[left], all_rows[right]))
    pre = read(args.study / "preregistration.json")
    main = groups.get(args.main, {}).get("summary", {})
    audit = groups.get(args.main, {}).get("independent_audit") or {}
    threshold_met = bool(main and main["all"]["routes"] == 100 and main["all"]["safe_passages"] >= 60 and
                         main.get("test", {}).get("safe_passages", 0) * 2 >= main.get("test", {}).get("routes", 1) and
                         audit.get("verification_errors") == 0 and audit.get("complete"))
    report = dict(
        as_of=datetime.now(ZoneInfo("Asia/Tokyo")).isoformat(), study=str(args.study),
        state=read(args.study / "study-state.json"), preregistration=pre,
        weights_frozen=True, ran_training=False,
        cases_sha256=hashlib.sha256(args.cases.read_bytes()).hexdigest(),
        early_stop_threshold_met=threshold_met, main_method=args.main, groups=groups, historical=historical,
        attribution=attribution, privileged_ladder=ladder,
        main_truth_veto_observability=veto_observability(main_rows, cases) if main_rows else None,
        main_integration_support=integration_support_diagnostic(main_rows) if main_rows else None,
        capacity=measure_storage(Path.cwd(), refresh=True))
    for extra in ("replay-0225", "dev-dual"):
        root = args.study / extra
        if root.exists():
            report.setdefault("supplementary", {})[extra] = dict(rows=[{k: v for k, v in r.items() if k != "episode"}
                                                                       for r in outcome_rows(root, cases)])
    (args.study / "report.json").write_text(json.dumps(report, indent=1, default=plain))
    with (args.study / "routes.csv").open("w", newline="") as f:
        fields = ["method", "case", "split", "house", "gate_cluster", "width_bucket", "status", "failure_stage",
                  "pass_aperture", "reached_goal", "success", "executed_periods", "goal_distance_m",
                  "initial_span_m", "min_span_m", "max_span_m", "truth_veto_clearance_m"]
        writer = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        for method, rows in all_rows.items():
            for r in rows:
                writer.writerow(dict(r, method=method))
    print(json.dumps(dict(threshold_met=threshold_met,
                          groups={m: g["summary"].get("all") for m, g in groups.items()},
                          attribution={k: dict(passage=v["passage"], arrival=v["arrival"]) for k, v in attribution.items()}),
                     indent=1, default=plain))


if __name__ == "__main__":
    main()
