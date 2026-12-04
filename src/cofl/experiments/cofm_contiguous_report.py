"""Summary of the contiguous-section study (2026-12-04).

    python -m cofl.experiments.cofm_contiguous_report --study artifacts/cof-m/contiguous-section-20261204 \
        --cases artifacts/cof-m/endpoint-100-20261201/frozen-cohort/cases.json [--extra NAME=DIR ...]

Two pass definitions are reported side by side:
  * plane_pass (legacy, primary for comparability): some COG crossing of the declared plane inside the declared
    aperture, with all 9 parts before the plane earlier and all 9 parts after it later;
  * cog_pass: a COG crossing of the declared plane inside the declared aperture. When the goal lies close
    behind the plane, the body can arrive with its rear still over the plane, so plane_pass is impossible
    while the passage itself happened.
"""

from argparse import ArgumentParser
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path

import numpy as np


def read(path):
    return json.loads(Path(path).read_text())


def stage(e):
    rows = [r for r in e.get("records", []) if "plan" in r]
    plan = rows[-1]["plan"] if rows else {}
    if e["status"] == "post_selection_safety_veto":
        return "truth_veto"
    if e["status"] == "goal_reached":
        return "goal_reached"
    return plan.get("failure_stage") or e["status"]


def route_row(e, case, group):
    gate = e.get("gate") or {}
    cog_pass = any(c.get("within_declared_aperture") for c in gate.get("ordered_COG_crossings", []))
    sweeps = [s["clearance_lower_bound_m"] for r in e.get("records", []) if "executed_state" in r
              for s in r.get("truth_substep_sweeps", [])]
    veto = next((r["truth_sweep"]["clearance_lower_bound_m"] for r in e.get("records", [])
                 if "truth_sweep" in r and "executed_state" not in r), None)
    align = e.get("start_alignment") or {}
    return dict(group=group, case=e["case"], split=e["split"], house=case.get("house_id"),
                gate_cluster=case.get("gate_cluster") or e["case"], width_bucket=case.get("width_bucket"),
                gap_width_m=case.get("measured_gap_width_m"), status=e["status"], stage=stage(e),
                plane_pass=bool(e.get("pass_aperture")), cog_pass=bool(cog_pass), arrive=bool(e.get("reached_goal")),
                success=bool(e.get("success")), success_cog=bool(cog_pass and e.get("reached_goal")),
                periods=e.get("executed_periods", 0), goal_distance_m=e.get("goal_distance_m"),
                min_executed_clearance_m=min(sweeps) if sweeps else None,
                substeps=len(sweeps), substeps_below_2cm=int(sum(s < .02 for s in sweeps)),
                truth_veto_clearance_m=veto, contact_limit_m=e.get("contact_clearance_m", .02),
                start_aligned=align.get("applied"), start_turn_deg=None if not align else float(np.degrees(align["turn_rad"])),
                preroll_frames=len(e.get("preroll") or []))


def load_group(root, group, cases):
    rows = []
    for path in sorted(Path(root).glob("*/*/episode.json")):
        e = read(path)
        if e["case"] in cases and e.get("method"):
            rows.append(route_row(e, cases[e["case"]], group))
    return rows


def summarize(rows):
    out = {}
    for split in ("train", "validation", "test", "all"):
        r = [x for x in rows if split == "all" or x["split"] == split]
        if not r:
            continue
        out[split] = dict(
            n=len(r), plane_pass=sum(x["plane_pass"] for x in r), cog_pass=sum(x["cog_pass"] for x in r),
            arrive=sum(x["arrive"] for x in r), success=sum(x["success"] for x in r),
            success_cog=sum(x["success_cog"] for x in r),
            success_gates=len({x["gate_cluster"] for x in r if x["success_cog"]}),
            gates=len({x["gate_cluster"] for x in r}),
            stages=dict(Counter(x["stage"] for x in r)),
            executed_substeps=sum(x["substeps"] for x in r),
            substeps_below_2cm=sum(x["substeps_below_2cm"] for x in r),
            routes_with_substep_below_2cm=sum(x["substeps_below_2cm"] > 0 for x in r),
            min_executed_clearance_m=min((x["min_executed_clearance_m"] for x in r
                                          if x["min_executed_clearance_m"] is not None), default=None))
    return out


def paired(a, b):
    left, right = {x["case"]: x for x in a}, {x["case"]: x for x in b}
    common = sorted(set(left) & set(right))
    out = Counter()
    for c in common:
        for key in ("success_cog", "cog_pass", "arrive"):
            out[f"{key}:left_only"] += left[c][key] and not right[c][key]
            out[f"{key}:right_only"] += right[c][key] and not left[c][key]
        out["left_further"] += left[c]["periods"] > right[c]["periods"]
        out["right_further"] += right[c]["periods"] > left[c]["periods"]
    return dict(n=len(common), **out)


def main():
    ap = ArgumentParser()
    ap.add_argument("--study", type=Path, required=True)
    ap.add_argument("--cases", type=Path, required=True)
    ap.add_argument("--extra", nargs="*", default=[], help="NAME=DIR groups from earlier studies")
    ap.add_argument("--pairs", nargs="*", default=[], help="LEFT:RIGHT group names for paired comparisons")
    args = ap.parse_args()
    cases = {x["id"]: x for x in read(args.cases)["cases"]}
    groups = {}
    for d in sorted(args.study.iterdir()):
        if d.is_dir() and (d / "protocol.json").exists():
            groups[d.name] = load_group(d, d.name, cases)
    for item in args.extra:
        name, root = item.split("=", 1)
        groups[name] = load_group(Path(root), name, cases)
    report = dict(groups={k: summarize(v) for k, v in groups.items() if v},
                  pairs={p: paired(groups[p.split(":")[0]], groups[p.split(":")[1]]) for p in args.pairs
                         if p.split(":")[0] in groups and p.split(":")[1] in groups})
    (args.study / "report.json").write_text(json.dumps(report, indent=1, default=float) + "\n")
    with (args.study / "routes.csv").open("w", newline="") as f:
        rows = [r for v in groups.values() for r in v]
        if rows:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    for name, s in report["groups"].items():
        a = s.get("all", {})
        print(f"{name:34s} n={a.get('n')} succ_cog={a.get('success_cog')} succ_plane={a.get('success')} "
              f"cog_pass={a.get('cog_pass')} arrive={a.get('arrive')} gates={a.get('success_gates')} "
              f"<2cm routes={a.get('routes_with_substep_below_2cm')} "
              + " ".join(f"{k}:{s[k]['success_cog']}/{s[k]['n']}" for k in ("train", "validation", "test") if k in s)
              + f" | {a.get('stages')}")
    for p, v in report["pairs"].items():
        print(p, v)


if __name__ == "__main__":
    main()
