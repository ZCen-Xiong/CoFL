"""Actual-pose RGB-D, coupled AMB proxy, and original endpoint planner diagnostic.

No dynamics and no pure-vision safety claim: collision checks use privileged
planar raster geometry. Original teacher and network are not modified.
"""
import argparse
from dataclasses import asdict
from datetime import datetime
import hashlib
import json
from pathlib import Path
import time
from types import SimpleNamespace

import numpy as np
from scipy.interpolate import RegularGridInterpolator

from cofl.experiments.cofm_gap_closed_loop import observable_queries, render
from cofl.experiments.cofm_long_train import atomic_json
from cofl.planning.endpoint_flow import EndpointFlowConfig, EndpointFlowPlanner
from cofl.planning.narrow import GroundRaster
from cofl.runtime.temporal_field import WorldFieldMemory, rotation, world_vectors
from cofl.simulation.amb import (AmbGeometry, AmbState, advance, clearance_report,
                                 transition_clearance_report)


def advance_endpoint_bounded(geometry,state,target,cfg):
    """Same reference, uniformly slow geometric execution to respect solid speed.

    Translation + arm extension + R*rotation bounds every material point's
    displacement rate over the linear pose interpolation. No inertia is added.
    """
    from cofl.simulation.amb import wrap_angle
    desired=advance(geometry,state,target)
    turn=wrap_angle(desired.yaw-state.yaw)
    radius=geometry.e0_m+geometry.q_limit_m+max(geometry.rotor_radius_13_m,geometry.rotor_radius_24_m)
    bound=np.linalg.norm(desired.xy-state.xy)+abs(desired.q-state.q)+radius*abs(turn)
    scale=min(1.,cfg.max_endpoint_speed_m_s*cfg.period_s/max(bound,1e-15))
    xy=state.xy+scale*(desired.xy-state.xy)
    return AmbState(*xy,state.yaw+scale*turn,state.q+scale*(desired.q-state.q))


def path_progress(point, path):
    """Nearest segment projection; report actual path arc, not elapsed time."""
    a=path[:-1];d=np.diff(path,axis=0);length=np.linalg.norm(d,axis=1)
    t=np.clip(np.sum((point-a)*d,axis=1)/np.maximum(length**2,1e-15),0,1)
    projected=a+t[:,None]*d;k=int(np.argmin(np.linalg.norm(projected-point,axis=1)))
    return float(np.r_[0,np.cumsum(length)][k]+t[k]*length[k])


def run(a):
    cutoff=datetime.fromisoformat(a.deadline).timestamp()
    if time.time()>=cutoff:raise ValueError('No new experiment after cutoff')
    a.output.mkdir(parents=True,exist_ok=False)
    task=json.loads(a.task.read_text());manifest_path=Path(task['manifest'])
    metadata=json.loads(manifest_path.read_text());m=metadata['raster'];config=metadata['config']
    raster=GroundRaster(np.load(manifest_path.parent/'free.npy'),m['resolution_m'],-config['width']/2)
    def clearance(p):
        p=np.asarray(p);return raster.point_clearance(p[...,0],p[...,1])
    free=lambda p:clearance(p)>=.02
    geometry=AmbGeometry(arm1_axis_offset_rad=np.pi/4)
    cfg=EndpointFlowConfig(monotonic_shrink=not a.allow_expansion)
    path=np.load(task['path'])[:,:2];teacher_path=Path(task.get('teacher',str(a.task.parent/'teacher.npz')))
    with np.load(teacher_path) as f:
        interpolate=RegularGridInterpolator((f['y'],f['x']),f['field'],bounds_error=False,fill_value=np.nan)
    teacher=lambda p:interpolate(np.asarray(p)[...,::-1])
    model=None
    if a.field=='network':
        import torch
        from cofl.models.cofm import CofMPolicy
        if a.checkpoint is None:raise ValueError('Frozen model required')
        model=CofMPolicy.load(a.checkpoint).to(a.device).eval()
    protocol=dict(task=task,geometry=geometry.description(),planner=asdict(cfg),field=a.field,
        checkpoint=str(a.checkpoint),checkpoint_sha256=hashlib.sha256(a.checkpoint.read_bytes()).hexdigest() if a.checkpoint else None,
        feedback_pair=a.feedback_pair,initial_pair=1,initial_span_m=.82,deadline=a.deadline,
        enforce_endpoint_speed=a.enforce_endpoint_speed,
        max_steps=a.max_steps,device=a.device,started_at_unix=time.time(),
        evaluator_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        limitations=['Ideal kinematics, not physical flight','Privileged 2D raster safety, not full 3D furniture certification',
                     'Camera at body+45 degrees, Arm1 offset +45 degrees','All nine proxy solids checked',
                     'Expansion enabled only when independently requested; original algorithm preserved'])
    atomic_json(a.output/'protocol.json',protocol)
    episodes=[]
    heading=float(np.arctan2(*(path[1]-path[0])[::-1]))
    for mode in ['A','B']:
        if time.time()>=cutoff:break
        folder=a.output/mode;folder.mkdir();planner=EndpointFlowPlanner(cfg,continuous=mode=='A')
        memory=WorldFieldMemory(max_age_s=1. if mode=='A' else 0.)
        state=AmbState(*path[0],heading-np.pi/4,-.01)
        records=[];status='step_limit';minimum=float('inf');pair_changes=0;old_pair=None
        for step in range(a.max_steps):
            if time.time()>=cutoff:status='deadline';break
            if step % 20 == 0:
                from cofl.experiments.cofm_window_research import capacity
                if capacity(Path.cwd())['bytes'] > 97_000_000_000:
                    status='capacity_reserve';break
            pose=geometry.camera_pose(state);camera_yaw=pose['heading_rad']
            spans=geometry.outer_spans(state.q)
            pair=int(np.argmax(spans)) if a.feedback_pair=='widest' else 1
            if old_pair is not None and pair!=old_pair:pair_changes+=1
            old_pair=pair
            safety=clearance_report(geometry,state,clearance);minimum=min(minimum,safety['clearance_lower_bound_m'])
            row=dict(step=step,timestamp_s=step*.2,state=asdict(state),position=state.xy.tolist(),
                     yaw=state.yaw,width=float(spans[pair]),axis_spans_m=spans.tolist(),
                     selected_pair=pair,selected_pair_is_widest=bool(pair==np.argmax(spans)),
                     camera=pose,progress_m=path_progress(state.xy,path),safety=safety)
            records.append(row)
            if safety['clearance_lower_bound_m']<.02:status='initial_or_current_full_proxy_unsafe';break
            if np.linalg.norm(state.xy-np.asarray(task['goal']))<.1:status='goal_reached';break
            field=teacher
            if model is not None:
                rgb,depth,valid=render(SimpleNamespace(habitat_python=a.habitat_python),metadata,state.xy,camera_yaw,folder/f'frame-{step:04d}')
                labels=observable_queries(state.xy,camera_yaw,depth)
                vectors=predict(model,rgb,depth,valid,np.asarray(task['goal']),state.xy,camera_yaw,labels['query'],a.device)
                raw=world_vectors(vectors,camera_yaw)
                np.savez_compressed(folder/f'frame-{step:04d}'/'raw-prediction.npz',world_xy=labels['world_xy'],world_index=labels['world_index'],world_vectors=raw)
                memory.update(labels['world_xy'],raw,step*.2);field=memory.sample
            ref=planner.plan(state.xy,camera_yaw,float(spans[pair]),step*.2,field,free);row['reference']=ref
            if ref['status']!='ok':status=ref['status'];break
            index=int(round(cfg.period_s/cfg.integration_dt_s))
            try:target=geometry.state_from_pair(ref['endpoints_world'][index],pair=pair,previous_yaw=state.yaw)
            except ValueError as exc:status='inverse_kinematics_unreachable';row['failure']=str(exc);break
            nxt=advance_endpoint_bounded(geometry,state,target,cfg) if a.enforce_endpoint_speed else advance(geometry,state,target)
            transition=transition_clearance_report(geometry,state,nxt,clearance);row['transition']=transition
            if transition['clearance_lower_bound_m']<.02:status='full_proxy_collision_risk';break
            row['executed_state']=asdict(nxt);state=nxt
            atomic_json(folder/'progress.json',dict(status='running',records=records))
        final_progress=path_progress(state.xy,path)
        gaps=[dict(gap=g,passed=bool(final_progress>=g['arc_m']+.25)) for g in task['gaps']]
        result=dict(mode=mode,status=status,records=records,final_state=asdict(state),gaps=gaps,
                    passed_all_gap_exit_planes=all(g['passed'] for g in gaps),
                    minimum_clearance_lower_bound_m=minimum,pair_changes=pair_changes,
                    scope='Coupled full planar proxy, no dynamics; path progress alone is not full gate crossing certification')
        atomic_json(folder/'episode.json',result);episodes.append(result)
        atomic_json(a.output/'results.json',dict(protocol=protocol,episodes=episodes))


def predict(model,rgb,depth,valid,goal,position,yaw,query,device):
    import torch
    inputs=dict(rgb=torch.as_tensor(rgb.copy(),device=device).permute(2,0,1)[None].float()/255,
                depth=torch.as_tensor(depth,device=device)[None,None],valid_mask=torch.as_tensor(valid,device=device,dtype=torch.bool)[None,None],
                goal_ego=torch.as_tensor((goal-position)@rotation(yaw),device=device,dtype=torch.float32)[None])
    with torch.no_grad():
        context=model.decoder.prepare_context(model.encode(**inputs));q=torch.as_tensor(query,device=device)[None]
        return np.concatenate([model.decoder.decode(chunk,context)[0].cpu().numpy() for chunk in q.split(4096,dim=1)]) if len(query) else np.empty((0,2))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--task',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--field',choices=['teacher','network'],required=True);p.add_argument('--checkpoint',type=Path)
    p.add_argument('--deadline',required=True);p.add_argument('--max-steps',type=int,default=200)
    p.add_argument('--device',default='cuda');p.add_argument('--habitat-python',type=Path,default=Path('.habitat/cofm/bin/python'))
    p.add_argument('--feedback-pair',choices=['widest','fixed24'],default='widest');p.add_argument('--allow-expansion',action='store_true')
    p.add_argument('--enforce-endpoint-speed',action='store_true',help='Independent executor correction: bound all proxy material points to original .5 m/s limit')
    run(p.parse_args())


if __name__=='__main__':main()
