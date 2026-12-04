"""Same-controller field-provider comparison with genuinely re-rendered poses.

GT collision geometry is used only to score proposed execution, never to filter
candidate references or to repair a sensed map. This is not physical flight.
"""
import argparse
from collections import deque
from dataclasses import asdict
from datetime import datetime
import hashlib,json,time
from pathlib import Path
from types import SimpleNamespace
import numpy as np

from cofl.experiments.cofm_long_train import atomic_json
from cofl.experiments.cofm_map_benchmark import load_world,field_sampler,local_teacher,optimistic
from cofl.experiments.cofm_gap_closed_loop import render
from cofl.experiments.cofm_multigap_evaluate import advance_endpoint_bounded,predict
from cofl.planning.endpoint_flow import EndpointFlowConfig,EndpointFlowPlanner
from cofl.planning.point_field import PointTeacher
from cofl.planning.rgbd_local_map import MappingConfig,CameraIntrinsics,build_local_map,accumulate_local_maps
from cofl.runtime.temporal_field import polar_queries,world_vectors,rotation
from cofl.simulation.amb import AmbGeometry,AmbState,advance,transition_clearance_report


def neural_field(model,rgb,depth,valid,goal,position,yaw,x,y,device):
    """Query all sector cells, including occluded cells; NN supplies its prior.

    Workspace extent is shared; no reference free-mask or GT values enter NN.
    """
    xx,yy=np.meshgrid(x,y);xy=np.stack((xx.ravel(),yy.ravel()),-1)
    q=polar_queries(xy,position,yaw);ego=(xy-position)@rotation(yaw)
    mask=(abs(q[:,0])<=1)&(q[:,1]<=1)&(ego[:,0]>=-1e-8)
    values=np.zeros_like(xy);values[mask]=world_vectors(predict(model,rgb,depth,valid,goal,position,yaw,q[mask].astype(np.float32),device),yaw)
    return field_sampler(SimpleNamespace(x=x,y=y,vectors=values.reshape(*xx.shape,2),reachable=mask.reshape(xx.shape)))


def point_step(state,field,cfg):
    """Coarse local-navigation diagnostic, same .35m lookahead for all methods."""
    heading=state.yaw+np.pi/4
    query=state.xy+.35*np.array([np.cos(heading),np.sin(heading)])
    vector=field(query[None])[0]
    if not np.isfinite(vector).all():return None,'field_support_missing'
    length=np.linalg.norm(vector)
    if length<1e-6:return None,'field_zero'
    target=AmbState(*(state.xy+cfg.speed_m_s*cfg.period_s*vector/length),
                    np.arctan2(vector[1],vector[0])-np.pi/4,state.q)
    return advance(AmbGeometry(arm1_axis_offset_rad=np.pi/4),state,target),'ok'


def run(a):
    import torch
    from cofl.models.cofm import CofMPolicy
    end=datetime.fromisoformat(a.deadline).timestamp()
    if time.time()>=end:raise ValueError('Future deadline required')
    a.output.mkdir(parents=True,exist_ok=False)
    cases=json.loads(a.cases.read_text())['cases'][:a.max_cases]
    model=CofMPolicy.load(a.checkpoint).to(a.device).eval()
    geometry=AmbGeometry(arm1_axis_offset_rad=np.pi/4);cfg=EndpointFlowConfig()
    methods=a.methods;episodes=[]
    protocol=dict(cases=str(a.cases),cases_sha256=hashlib.sha256(a.cases.read_bytes()).hexdigest(),
        checkpoint=str(a.checkpoint),checkpoint_sha256=hashlib.sha256(a.checkpoint.read_bytes()).hexdigest(),methods=methods,
        max_steps=a.max_steps,deadline=a.deadline,controller=a.controller,planner=asdict(cfg),
        goal_tolerance_m=.1 if a.controller=='amb' else .35,
        point_lookahead_m=.35 if a.controller=='point' else None,
        planner_collision_filter='Known workspace boundary only; no GT obstacle lookup',
        collision_evaluation='Privileged raster used AFTER a reference is chosen; collision-risk proposal ends episode, no oracle reselection',
        field_memory='None; A retains previous reference but field provider is refreshed without runtime averaging',
        map='Single-frame sensed .15-.25m band; local_history5 explicitly additional observations; unknown policies separate',
        neural_queries='Entire current forward sector, including occluded queries; no GT free/support mask, no depth visibility gating',
        limitations=['Kinematic proxy only, no physical flight','Reference map is cropped floor/navmesh proxy, not full 3D mesh',
                     'Initial pose safe, but full route geometric feasibility is not certified for every case',
                     'Point controller is coarse35cm goal-neighborhood diagnostic, not docking precision'])
    atomic_json(a.output/'protocol.json',protocol)
    for case in cases:
        if time.time()>=end:break
        world=load_world(case);reference=PointTeacher(world).solve();reference_field=field_sampler(reference)
        metadata=json.loads(Path(case['scene_manifest']).read_text());service=SimpleNamespace(habitat_python=a.habitat_python)
        def clearance(p):return world.raster.point_clearance(np.asarray(p)[...,0],np.asarray(p)[...,1])
        def workspace(p):
            p=np.asarray(p);b=world.bounds
            return (p[...,0]>=b.xmin+.02)&(p[...,0]<=b.xmax-.02)&(p[...,1]>=b.ymin+.02)&(p[...,1]<=b.ymax-.02)
        for method in methods:
            for mode in (['A','B'] if a.controller=='amb' else ['point']):
                if time.time()>=end:break
                folder=a.output/(case['id']+'-'+method+'-'+mode);folder.mkdir()
                state=AmbState(**case['initial_amb']['state']);planner=EndpointFlowPlanner(cfg,continuous=mode=='A')
                history=deque(maxlen=5);records=[];status='step_limit';distance=0.
                for step in range(a.max_steps):
                    if time.time()>=end:status='deadline';break
                    if step%10==0:
                        from cofl.experiments.cofm_window_research import capacity
                        if capacity(Path.cwd())['bytes']>97_000_000_000:status='capacity_reserve';break
                    pose=geometry.camera_pose(state);goal_distance=float(np.linalg.norm(state.xy-np.asarray(case['goal'])))
                    row=dict(step=step,timestamp_s=step*.2,state=asdict(state),camera=pose,goal_distance_m=goal_distance)
                    records.append(row)
                    if goal_distance<=protocol['goal_tolerance_m']:status='goal_reached';break
                    begin=time.perf_counter()
                    # Render even the oracle branch for matched visualization, not as its input.
                    rgb,depth,valid=render(service,metadata,state.xy,pose['heading_rad'],folder/f'frame-{step:04d}')
                    row['render_s']=time.perf_counter()-begin;begin=time.perf_counter();field=reference_field
                    if method.startswith('local_'):
                        mapped=build_local_map(depth,valid,pose_xy=state.xy,yaw_rad=pose['heading_rad'],
                            intrinsics=CameraIntrinsics.from_hfov(depth.shape[1],depth.shape[0]),config=MappingConfig())
                        history.append(mapped)
                        if method=='local_optimistic':mapped=optimistic(mapped)
                        if method=='local_history5':mapped=accumulate_local_maps(history)
                        teacher,local_status=local_teacher(mapped,world,state.xy)
                        row['local_status']=local_status;row['mapping']=mapped.diagnostics
                        field=field_sampler(teacher)
                        if teacher is None:status='local_goal_unavailable';row['method_s']=time.perf_counter()-begin;break
                    elif method=='neural':
                        field=neural_field(model,rgb,depth,valid,np.asarray(case['goal']),state.xy,pose['heading_rad'],reference.x,reference.y,a.device)
                    row['method_s']=time.perf_counter()-begin
                    if a.controller=='point':nxt,reason=point_step(state,field,cfg)
                    else:
                        spans=geometry.outer_spans(state.q);pair=int(np.argmax(spans));row['selected_pair']=pair
                        ref=planner.plan(state.xy,pose['heading_rad'],float(spans[pair]),step*.2,field,workspace);row['reference']=ref
                        if ref['status']!='ok':status=ref['status'];break
                        try:
                            i=int(round(cfg.period_s/cfg.integration_dt_s));target=geometry.state_from_pair(ref['endpoints_world'][i],pair=pair,previous_yaw=state.yaw)
                        except ValueError:status='inverse_kinematics_unreachable';break
                        nxt=advance_endpoint_bounded(geometry,state,target,cfg);reason='ok'
                    if nxt is None:status=reason;break
                    row['proposed_state']=asdict(nxt)
                    if a.controller=='amb':
                        collision=transition_clearance_report(geometry,state,nxt,clearance)
                        row['collision_evaluation']=collision;unsafe=collision['clearance_lower_bound_m']<.02
                    else:
                        line=np.linspace(state.xy,nxt.xy,11);unsafe=bool(np.min(clearance(line))<.02)
                        row['collision_evaluation']=dict(point_sample_min_clearance_m=float(np.min(clearance(line))))
                    if unsafe:status='collision_risk_proposed';break
                    distance+=float(np.linalg.norm(nxt.xy-state.xy));state=nxt;row['executed_state']=asdict(state)
                    atomic_json(folder/'progress.json',dict(status='running',records=records))
                episode=dict(case=case['id'],house_id=case['house_id'],split=case['split'],method=method,mode=mode,controller=a.controller,
                    status=status,reached_goal=status=='goal_reached',records=records,travel_m=distance,
                    final_state=asdict(state),final_goal_distance_m=float(np.linalg.norm(state.xy-np.asarray(case['goal']))))
                atomic_json(folder/'episode.json',episode);episodes.append(episode)
                atomic_json(a.output/'results.json',dict(protocol=protocol,episodes=episodes))
                print(json.dumps({k:v for k,v in episode.items() if k!='records'}),flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--cases',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--checkpoint',type=Path,required=True);p.add_argument('--deadline',required=True);p.add_argument('--device',default='cuda')
    p.add_argument('--habitat-python',type=Path,default=Path('.habitat/cofm/bin/python'));p.add_argument('--max-cases',type=int,default=20)
    p.add_argument('--max-steps',type=int,default=80);p.add_argument('--controller',choices=['amb','point'],default='amb')
    p.add_argument('--methods',nargs='+',choices=['reference_teacher','neural','local_blocked','local_optimistic','local_history5'],
        default=['reference_teacher','local_blocked','neural','local_optimistic'])
    run(p.parse_args())


if __name__=='__main__':main()
