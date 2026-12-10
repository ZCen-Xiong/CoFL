"""Closed-loop scheme 1 using fixed PointTeacher and a frozen RGB-D policy."""
from argparse import ArgumentParser
from collections import Counter
from dataclasses import asdict
from datetime import datetime
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from cofl.experiments.cofm_actual_endpoint_closed_loop import GEOMETRY, clearance
from cofl.experiments.cofm_feedback_audit import plane_audit
from cofl.experiments.cofm_gap_closed_loop import render
from cofl.experiments.cofm_long_train import atomic_json
from cofl.experiments.cofm_map_benchmark import field_sampler
from cofl.experiments.cofm_research_bounded_adapters import matched_world
from cofl.experiments.cofm_storage import require_headroom
from cofl.generation.mesh_band_raster import MeshBandRaster
from cofl.planning.configuration_field import Box2D
from cofl.planning.forward_endpoint_flow import ForwardEndpointConfig, ForwardEndpointPlanner
from cofl.planning.point_field import PointTeacher
from cofl.runtime.temporal_field import ego_points, polar_queries, rotation, world_vectors
from cofl.simulation.amb import AmbState, clearance_report, transition_clearance_report, wrap_angle


def mask_query(points, state, heading, observation=None):
    local=ego_points(points,state.xy,heading)
    forward,left=local.T
    good=(forward>.05)&(abs(left)<=forward)&(np.linalg.norm(local,axis=1)<=5.)
    if observation is None:
        return good
    _, depth, valid=observation
    height,width=depth.shape
    fx=width/2
    z=np.maximum(forward,.05)
    u=np.rint(width/2-fx*left/z).astype(int)
    from cofl.planning.wide_streamline_guidance import SENSING
    v=np.rint(height/2+fx*(SENSING['camera_height_m']-SENSING['support_plane_m'])/z).astype(int)  # floor projection (support_plane_m=0) at the actual camera height
    good&=(u>=0)&(u<width)&(v>=0)&(v<height)
    u=np.clip(u,0,width-1);v=np.clip(v,0,height-1)
    return good & valid[v,u] & (forward<=depth[v,u])


def local_field(base, state, heading, observation):
    def provide(points):
        values=base(points)
        return np.where(mask_query(points,state,heading,observation)[:,None],values,np.nan)
    return provide


def frozen_field(model, state, heading, observation, goal, device, *, allow_unobserved=False):
    import torch
    rgb,depth,valid=observation
    cache={}
    def context():
        # Encoded on first use (identical values; history frames that no query reaches are never encoded).
        if "c" not in cache:
            with torch.inference_mode():
                cache["c"]=model.decoder.prepare_context(model.encode(
                    rgb=torch.as_tensor(rgb.copy(),device=device).permute(2,0,1)[None].float()/255,
                    depth=torch.as_tensor(depth,device=device)[None,None],
                    valid_mask=torch.as_tensor(valid,device=device,dtype=torch.bool)[None,None],
                    goal_ego=torch.as_tensor((goal-state.xy)@rotation(heading),device=device,dtype=torch.float32)[None]))
        return cache["c"]
    def supported(points):
        return mask_query(points,state,heading,None if allow_unobserved else observation)

    def decode(points,visible):
        values=np.full((len(points),2),np.nan)
        if visible.any():
            q=polar_queries(points[visible],state.xy,heading).astype(np.float32)
            queries=torch.as_tensor(q,device=device)[None]
            with torch.inference_mode():
                prediction=np.concatenate([model.decoder.decode(k,context())[0].cpu().numpy()
                                           for k in queries.split(4096,dim=1)])
            values[visible]=world_vectors(prediction,heading)
        return values

    def provide(points):
        return decode(points,supported(points))

    def cone(points):
        return decode(points,mask_query(points,state,heading))

    provide.query_supported=supported
    provide.query_cone=cone
    return provide


def same_world_overlap(previous, field):
    if previous is None:
        return None
    xy,last=previous
    current=field(xy)
    live=np.isfinite(current).all(axis=1)&np.isfinite(last).all(axis=1)
    norms=np.linalg.norm(current,axis=1)*np.linalg.norm(last,axis=1)
    good=live & (norms>1e-8)
    angles=np.degrees(np.arccos(np.clip(np.sum(current[good]*last[good],axis=1)/norms[good],-1,1)))
    return dict(shared_vectors=int(live.sum()),shared_directions=int(good.sum()),prior_query_points=len(xy),
                mean_world_direction_change_deg=float(angles.mean()) if len(angles) else None,
                scope="same world points from previous selected arm reference; no averaging")


def reference_change(previous, current, period):
    if previous is None:
        return None
    before,prev_span_rate,prev_yaw_rate=previous
    t=np.asarray(current["raw_endpoints_world"])
    target=t[0]
    return dict(raw_seed_center_shift_m=float(np.linalg.norm(target.mean(axis=0)-before.mean(axis=0))),
        raw_seed_max_endpoint_shift_m=float(np.linalg.norm(target-before,axis=1).max()),
        connected_endpoint_velocity_jump_m_s=current["endpoint_velocity_jump_m_s"],
        connector_yaw_rate_jump_rad_s=abs(current["connector_yaw_rate_rad_s"]-prev_yaw_rate),
        connector_span_rate_jump_m_s=abs(current["connector_span_rate_m_s"]-prev_span_rate),
        note="Compare newly selected seeds with the prior reference sampled one period forward")


def episode(case,world,method,model,args,folder,cfg,analytic=None):
    actual=AmbState(**case["initial_amb"]["state"])
    goal=np.asarray(case["goal"])
    camera=SimpleNamespace(habitat_python=args.habitat_python)
    meta=None if case.get("synthetic") else json.loads(Path(case["scene_manifest"]).read_text())
    base=analytic if analytic else field_sampler(PointTeacher(world).solve())
    planner=ForwardEndpointPlanner(GEOMETRY,cfg)
    state_list=[actual]
    records=[]
    cutoff=datetime.fromisoformat(args.deadline).timestamp()
    def score(points):
        return clearance(world,points)
    initial=clearance_report(GEOMETRY,actual,score)["clearance_lower_bound_m"]
    status="unsafe_initial_state" if initial<.02 else "step_limit"
    previous_world=previous_ref=None
    from time import time
    for step in range(args.max_steps if initial>=.02 else 0):
        if time()>=cutoff:
            status="deadline"
            break
        if np.linalg.norm(goal-actual.xy)<=.10:
            status="goal_reached"
            break
        heading=GEOMETRY.camera_pose(actual)["heading_rad"]
        row=dict(state=asdict(actual),camera_yaw=heading,timestamp_s=step*cfg.period_s)
        records.append(row)
        field=base
        if method!="full_teacher":
            observation=None
            if meta:
                destination=folder/f"frame-{step:04d}"
                try:
                    observation=render(camera,meta,actual.xy,heading,destination)
                except (OSError,RuntimeError) as e:
                    row["observation_error"]=str(e)
                    status="observation_error"
                    break
                row["observation_directory"]=str(destination)
            if method=="neural":
                field=frozen_field(model,actual,heading,observation,goal,args.device)
            else:
                field=local_field(base,actual,heading,observation)
        row["same_world_overlap"]=same_world_overlap(previous_world,field)
        trace,target=planner.plan(actual,field)
        row["plan"]=trace
        if target is None:
            status=trace["status"]
            break
        row["reference_change"]=reference_change(previous_ref,trace,cfg.period_s)
        raw=np.asarray(trace["raw_endpoints_world"])
        raw_next=raw[round(cfg.period_s/cfg.dt_s)]
        tips0,tips1=GEOMETRY.pair_from_state(actual,1),GEOMETRY.pair_from_state(target,1)
        row["endpoint_tracking"]=dict(
            absolute_to_ahead_reference_m=float(np.linalg.norm(tips1-raw_next,axis=1).max()),
            relative_endpoint_displacement_error_m=float(np.linalg.norm((tips1-tips0)-(raw_next-raw[0]),axis=1).max()))
        # This is a single post-selection safety veto. Rejected proposals do
        # not influence the ranking and cannot cause another proposal.
        swept=transition_clearance_report(GEOMETRY,actual,target,score)
        row["reference_sweep"]=swept
        if swept["clearance_lower_bound_m"]<.02:
            status="post_selection_safety_veto"
            break
        row["executed_state"]=asdict(target)
        state_list.append(target)
        planner.accepted(trace)
        xy=raw[::5].reshape(-1,2)
        previous_world=xy,field(xy)
        previous_ref=(raw_next,trace["connector_span_rate_m_s"],trace["connector_yaw_rate_rad_s"])
        actual=target
    if status=="step_limit" and np.linalg.norm(goal-actual.xy)<=.10:
        status="goal_reached"
    aperture=plane_audit(state_list,case.get("coverage"))
    held=[r for r in records if r.get("executed_state") and r["plan"]["decision"]=="hold_nominal"]
    shrink=next((r for r in records if r.get("executed_state") and r["plan"]["decision"]!="hold_nominal"),None)
    unavailable=next((r for r in records if r.get("plan",{}).get("diagnostics",{}).get("hold",{}).get("feasible")==0),None)
    def gate_distance(row):
        if row is None or not case.get("coverage"):
            return None
        g=case["coverage"];u=np.asarray(g["gap_axis"]);u=u/np.linalg.norm(u)
        return float((np.asarray(g["gap_center"])-AmbState(**row["state"]).xy)@u)
    first_shrink=dict(timestamp_s=shrink["timestamp_s"],decision=shrink["plan"]["decision"],
                      signed_distance_to_gate_m=gate_distance(shrink)) if shrink else None
    return dict(case=case["id"],house_id=case["house_id"],split=case["split"],width_bucket=case.get("width_bucket"),
        method=method,status=status,records=records,final_state=asdict(actual),gate=aperture,
        holding_periods=len(held),last_hold_gate_distance_m=gate_distance(held[-1]) if held else None,
        first_shrink=first_shrink,first_missing_nominal_gate_distance_m=gate_distance(unavailable),
        reached_goal=status=="goal_reached",success=status=="goal_reached" and aperture["full_proxy_candidate_plane_pass"] is True,
        executed_periods=len(state_list)-1,goal_distance_m=float(np.linalg.norm(goal-actual.xy)))


def synthetic():
    x=np.linspace(-2.,2.,161);y=np.linspace(-1.5,1.5,121)
    xx,yy=np.meshgrid(x,y)
    for name,width,tilt,offset in (("empty",None,0,0),("door-0.86",.86,0,0),
                                   ("door-0.73",.73,0,0),("oblique-door-0.86",.86,25,.08),
                                   ("analytic-narrowing",.73,0,0),
                                   ("analytic-width-channel",.73,0,0)):
        occupied=(abs(xx)<.10)&(abs(yy)>=width/2) if width is not None else np.zeros_like(xx,dtype=bool)
        mesh=MeshBandRaster(x,y,occupied,Box2D(-2.,2.,-1.5,1.5),{"source":"synthetic"})
        start=[-1.55,offset];goal=[1.45,0.]
        pose=AmbState(*start,np.deg2rad(tilt)-GEOMETRY.arm1_axis_offset_rad,0.)
        c=dict(id=name,house_id="synthetic",split="synthetic",synthetic=True,initial_amb=dict(state=asdict(pose)),
               goal=goal,coverage=dict(gap_center=[0.,0.],gap_axis=[1.,0.],allowed_lateral_radius_m=(width or 2.)/2))
        def taper(p):
            # Synthetic flow fixture with a finite contraction and straight
            # outlet. This is not used as the Matterport Teacher.
            k=.43*np.exp(-((p[:,0]+.63)/.24)**2)
            return np.column_stack((np.ones(len(p)),-k*p[:,1]))
        world=mesh.to_world(start,goal)
        def width_channel(p, diagnostic_world=world):
            strength=2.6*np.clip((p[:,0]+.85)/.12,0,1)
            lateral=-strength*(p[:,1]-.315*np.tanh(p[:,1]/.08))
            v=np.column_stack((np.ones(len(p)),lateral))
            return np.where((clearance(diagnostic_world,p)>=.02)[:,None],v,np.nan)
        analytic=((lambda p:np.column_stack((np.ones(len(p)),np.zeros(len(p))))) if name=="empty"
                  else taper if name=="analytic-narrowing"
                  else width_channel if name=="analytic-width-channel" else None)
        yield c,world,analytic


def main():
    p=ArgumentParser(description=__doc__)
    p.add_argument("--cases",type=Path);p.add_argument("--checkpoint",type=Path)
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--methods",nargs="+",choices=["full_teacher","sector_teacher","neural"],required=True)
    p.add_argument("--split",nargs="+",choices=["train","validation","test"])
    p.add_argument("--deadline",required=True);p.add_argument("--max-steps",type=int,default=150)
    p.add_argument("--limit",type=int);p.add_argument("--device",default="cpu")
    p.add_argument("--habitat-python",type=Path,default=Path(".habitat/cofm/bin/python"))
    p.add_argument("--config",type=Path)
    a=p.parse_args()
    deadline=datetime.fromisoformat(a.deadline)
    if deadline.tzinfo is None or datetime.now(deadline.tzinfo)>=deadline:
        p.error("A future timezone-aware deadline is required")
    if "neural" in a.methods and not (a.checkpoint and a.cases):
        p.error("Neural trials require a real case manifest and a frozen policy")
    if a.cases and not a.split:
        p.error("Declare an explicit real-data split")
    cfg=ForwardEndpointConfig(**json.loads(a.config.read_text())) if a.config else ForwardEndpointConfig()
    require_headroom(Path.cwd(),reserve_bytes=2_000_000_000)
    a.output.mkdir(parents=True)
    if a.cases:
        tasks=[(c,matched_world(c),None) for c in json.loads(a.cases.read_text())["cases"] if c["split"] in a.split]
    else:
        tasks=list(synthetic())
    if a.limit:
        tasks=tasks[:a.limit]
    model=None
    if "neural" in a.methods:
        import torch
        from cofl.models.cofm import CofMPolicy
        torch.set_num_threads(2)
        model=CofMPolicy.load(a.checkpoint).to(a.device).eval()
    protocol=dict(methods=a.methods,counts=len(tasks),config=asdict(cfg),deadline=a.deadline,
        cases=str(a.cases),checkpoint=str(a.checkpoint),
        checkpoint_sha256=hashlib.sha256(a.checkpoint.read_bytes()).hexdigest() if a.checkpoint else None,
        sector_visibility="Same measured-depth floor projection for masked teacher and frozen neural field; synthetic sector purely geometric",
        safety="Single post-selection ground-truth sweep veto for all methods",
        field="Fixed canonical point field in Matterport; frozen network, current RGB-D only")
    atomic_json(a.output/"protocol.json",protocol)
    rows=[]
    for case,world,analytic in tasks:
        for method in a.methods:
            if datetime.now(deadline.tzinfo)>=deadline:
                return
            folder=a.output/case["id"]/method
            folder.mkdir(parents=True)
            result=episode(case,world,method,model,a,folder,cfg,analytic)
            atomic_json(folder/"episode.json",result)
            summary={k:v for k,v in result.items() if k not in ("records","gate")}
            print(json.dumps(summary),flush=True)
            rows.append(summary)
            counts=Counter((e["method"],e["status"]) for e in rows)
            atomic_json(a.output/"summary.json",dict(episodes=rows,expected=len(tasks)*len(a.methods),
                complete=len(rows)==len(tasks)*len(a.methods) and not any(e["status"]=="deadline" for e in rows),
                counts={f"{m}:{s}":v for (m,s),v in sorted(counts.items())}))


if __name__=="__main__":
    main()
