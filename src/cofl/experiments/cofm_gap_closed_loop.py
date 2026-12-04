"""Ideal planar pursuit with actual-pose observations; chord proxy, not AMB flight."""
import argparse,json,subprocess,time,hashlib
from dataclasses import asdict
from pathlib import Path
from datetime import datetime
import numpy as np
from scipy.interpolate import RegularGridInterpolator
from cofl.app.config import load_config
from cofl.app.cofm import CofMService
from cofl.planning.endpoint_flow import EndpointFlowPlanner,EndpointFlowConfig,angle_error
from cofl.runtime.temporal_field import WorldFieldMemory,rotation,world_vectors
from cofl.experiments.matterport_routes import local_labels
from cofl.experiments.cofm_long_train import atomic_json
from cofl.experiments.cofm_window_research import capacity,independent_child_environment


def observable_queries(position,yaw,depth,resolution=.025,radius=5.,height=.2):
    """Pose-aligned world lattice and measured-depth mask; no teacher/map access."""
    from cofl.generation.sector.fields.sector_gt import _build_visible_bev_mask_3d
    axes=[np.arange(int(np.floor((c-radius)/resolution)),int(np.ceil((c+radius)/resolution))+1,dtype=np.int64) for c in position]
    ix,iy=np.meshgrid(*axes);x=ix*resolution;y=iy*resolution
    delta=np.stack((x-position[0],y-position[1]),-1)@rotation(yaw);dx,dy=delta[...,0],delta[...,1]
    distance=np.hypot(dx,dy);angle=np.arctan2(dy,dx)
    visible=_build_visible_bev_mask_3d(dx,dy,np.zeros(dx.shape),np.array([0,height,0]),np.array([1,0,0]),np.array([0,0,1]),
        np.pi/2,radius,depth,depth_visibility_tol_m=0.)
    mask=visible&(distance<=radius)&(abs(angle)<=np.pi/4)
    return dict(query=np.stack((angle[mask]/(np.pi/4),distance[mask]/radius),-1).astype(np.float32),
        world_xy=np.stack((x[mask],y[mask]),-1).astype(np.float32),world_index=(ix[mask]<<32)^(iy[mask]&0xffffffff))


def actual_chord(position,yaw,width):
    normal=np.array([-np.sin(yaw),np.cos(yaw)])
    return position+np.linspace(-width/2,width/2,max(3,int(np.ceil(width/.02))+1))[:,None]*normal


def execute_period(position,yaw,width,reference,free,cfg):
    """Explicit finite-speed connector; never teleport COG to the seed pair."""
    index=int(round(cfg.period_s/cfg.integration_dt_s))
    target=np.asarray(reference['cog_world'][index]);delta=target-position;length=np.linalg.norm(delta)
    new_position=position+delta*min(1.,cfg.speed_m_s*cfg.period_s/max(length,1e-12))
    new_width=float(reference['width_m'][index])
    # Undirected chord orientation has period pi; camera follows its nearest normal.
    turn=.5*angle_error(2*reference['yaw_rad'][index],2*yaw)
    new_yaw=yaw+float(np.clip(turn,-cfg.max_yaw_rate_rad_s*cfg.period_s,cfg.max_yaw_rate_rad_s*cfg.period_s))
    if new_width<cfg.min_width_m-1e-6 or abs(new_width-width)>cfg.max_width_rate_m_s*cfg.period_s+1e-6:
        return None,'executed_span_rate_or_minimum'
    if cfg.monotonic_shrink and new_width>width+1e-6:return None,'executed_expansion'
    for fraction in np.linspace(0,1,index+1):
        p=position+fraction*(new_position-position);w=width+fraction*(new_width-width);y=yaw+fraction*(new_yaw-yaw)
        if not np.all(free(actual_chord(p,y,w))):return None,'executed_chord_collision'
    return (new_position,new_yaw,new_width),'ok'


def render(service,metadata,position,yaw,folder):
    from cofl.generation import matterport_worker
    m=metadata['raster'];folder.mkdir(parents=True,exist_ok=False)
    poses=[dict(position_habitat=[-(position[1]+m['origin_y']),m['floor_y']+.2,-(position[0]+m['origin_x'])],
        rotation_xyzw_habitat=[0,float(np.sin(yaw/2)),0,float(np.cos(yaw/2))])]
    atomic_json(folder/'requested-poses.json',poses)
    command=[str(service.habitat_python.absolute()),str(Path(matterport_worker.__file__).resolve()),'--mode','render',
        '--scene',metadata['source_scene'],'--poses',str(folder/'requested-poses.json'),'--output',str(folder)]
    if metadata.get('scene_dataset'):command+=['--scene-dataset',metadata['scene_dataset']]
    value=subprocess.run(command,capture_output=True,text=True,timeout=90,env=independent_child_environment())
    (folder/'render.log').write_text(value.stdout+'\n'+value.stderr)
    if value.returncode:raise RuntimeError('Habitat render failed: '+value.stderr[-800:])
    from PIL import Image
    return np.asarray(Image.open(folder/'000000-rgb.png').convert('RGB')),np.load(folder/'000000-depth.npy'),np.load(folder/'000000-valid.npy')


def run(a):
    end=datetime.fromisoformat(a.deadline)
    if end.tzinfo is None or time.time()>=end.timestamp():raise ValueError('Future timezone-aware deadline required')
    a.output.mkdir(parents=True,exist_ok=False)
    manifest=json.loads((a.dataset/'dataset.json').read_text());service=CofMService(load_config(Path(manifest['config'])))
    routes=[];seen=set();starts=json.loads(a.starts.read_text()) if a.starts else None
    selected_starts={r['route']:r['frame'] for r in starts['selected']} if starts else {}
    for route in manifest['routes']:
        if route['split']!='validation' or route['house_id'] in seen:continue
        if starts is not None and route['directory'] not in selected_starts:continue
        routes.append(route);seen.add(route['house_id'])
    model=None
    if a.field=='network':
        import torch
        from cofl.models.cofm import CofMPolicy
        if a.checkpoint is None:raise ValueError('Network evaluation requires a frozen checkpoint')
        model=CofMPolicy.load(a.checkpoint).to(a.device).eval()
    cfg=EndpointFlowConfig(candidate_spacing_m=a.candidate_spacing);results=[]
    atomic_json(a.output/'protocol.json',dict(field=a.field,checkpoint=str(a.checkpoint),routes=[r['directory'] for r in routes],
        initial_span_m=.82,max_steps=a.max_steps,deadline=a.deadline,starts=starts,planner_config=asdict(cfg),query_support=a.query_support,
        checkpoint_sha256=hashlib.sha256(a.checkpoint.read_bytes()).hexdigest() if a.checkpoint else None,
        entry_exit_half_distance_m=.25,crossing_center_tolerance_m=.15,
        scope='Ideal finite-speed pursuit and span/yaw feedback, oracle raster chord safety; teacher uses privileged world field, network uses newly rendered actual-pose RGB-D; query_support explicitly identifies measured-depth-only or oracle reachable support; not flight or full AMB dynamics'))
    for route in routes:
        if time.time()>=end.timestamp():break
        if capacity(Path(__file__).resolve().parents[3])['bytes']>98_000_000_000:raise RuntimeError('Storage headroom exhausted')
        _,metadata,_,world,_=service._load(route['scene_id'])
        with np.load(a.dataset/route['teacher']/'teacher.npz') as f:teacher={k:f[k] for k in ['x','y','field','reachable','terminal']}
        interpolate=RegularGridInterpolator((teacher['y'],teacher['x']),teacher['field'],bounds_error=False,fill_value=np.nan)
        poses=json.loads((a.dataset/route['directory']/'poses.json').read_text());start_frame=selected_starts.get(route['directory'],0);first=poses[start_frame]
        path=np.load(a.dataset/route['teacher']/'path.npy')[:,:2];gap=np.asarray(route['measured_gap_point_fine_xy'])
        index=int(np.argmin(np.linalg.norm(path-gap,axis=1)));axis=path[min(len(path)-1,index+2)]-path[max(0,index-2)]
        if np.linalg.norm(axis)<1e-8:raise ValueError('Gap crossing axis is unmeasurable')
        axis/=np.linalg.norm(axis)
        for mode in ('A','B'):
            if time.time()>=end.timestamp():break
            position=np.asarray(first['state_xy'],float);yaw=first['heading_rad'];width=.82
            planner=EndpointFlowPlanner(cfg,continuous=mode=='A');memory=WorldFieldMemory(max_age_s=1. if mode=='A' else 0.)
            free=lambda p:world.raster.point_clearance(p[...,0],p[...,1])>=route['clearance_m']
            records=[];status='max_steps';entered=(position-gap)@axis<=-.25;crossed=False;folder=a.output/(route['house_id']+'-'+mode);folder.mkdir()
            if not np.all(free(actual_chord(position,yaw,width))):status='initial_chord_unsafe'
            else:
                for step in range(a.max_steps):
                    if time.time()>=end.timestamp():status='deadline';break
                    started=time.perf_counter();observation_seconds=None;inference_seconds=None
                    if model is None:field=lambda p:interpolate(np.asarray(p)[...,::-1])
                    else:
                        import torch
                        rgb,depth,valid=render(service,metadata,position,yaw,folder/f'frame-{step:04d}')
                        observation_seconds=time.perf_counter()-started;infer_start=time.perf_counter()
                        labels=observable_queries(position,yaw,depth) if a.query_support=='sensor' else local_labels(teacher,position,heading=yaw,depth=depth,height=.2)
                        inputs=dict(rgb=torch.as_tensor(rgb.copy(),device=a.device).permute(2,0,1)[None].float()/255,
                            depth=torch.as_tensor(depth,device=a.device)[None,None],valid_mask=torch.as_tensor(valid,device=a.device,dtype=torch.bool)[None,None],
                            goal_ego=torch.as_tensor((np.asarray(route['goal'])-position)@rotation(yaw),device=a.device,dtype=torch.float32)[None])
                        with torch.no_grad():
                            context=model.decoder.prepare_context(model.encode(**inputs));q=torch.as_tensor(labels['query'],device=a.device)[None]
                            vectors=np.concatenate([model.decoder.decode(chunk,context)[0].cpu().numpy() for chunk in q.split(4096,dim=1)]) if len(labels['query']) else np.empty((0,2))
                        inference_seconds=time.perf_counter()-infer_start
                        np.savez_compressed(folder/f'frame-{step:04d}'/'raw-prediction.npz',world_xy=labels['world_xy'],world_index=labels['world_index'],world_vectors=world_vectors(vectors,yaw))
                        memory.update(labels['world_xy'],world_vectors(vectors,yaw),step*.2);field=memory.sample
                    reference=planner.plan(position,yaw,width,step*.2,field,free)
                    row=dict(step=step,position=position.tolist(),yaw=float(yaw),width=float(width),reference=reference,
                        gap_progress_m=float((position-gap)@axis),
                        observation_render_s=observation_seconds,input_preparation_and_inference_s=inference_seconds,
                        processing_s=time.perf_counter()-started);records.append(row)
                    if reference['status']!='ok':status=reference['status'];break
                    result,reason=execute_period(position,yaw,width,reference,free,cfg)
                    if result is None:status=reason;break
                    new_position,new_yaw,new_width=result;s0=(position-gap)@axis;s1=(new_position-gap)@axis
                    if s0<=0<s1:
                        at=position+(-s0/(s1-s0))*(new_position-position)
                        crossed=crossed or np.linalg.norm(at-gap)<=.15
                    position,yaw,width=new_position,new_yaw,new_width
                    row['executed_position']=position.tolist();row['executed_yaw']=float(yaw);row['executed_width']=float(width)
                    if entered and crossed and (position-gap)@axis>=.25:status='passed_gap_proxy';break
                    if np.linalg.norm(position-route['goal'])<.1:status='goal_without_verified_gap_crossing';break
            value=dict(house=route['house_id'],route=route['directory'],width_bucket=route['width_bucket'],mode=mode,field=a.field,
                status=status,passed_gap_proxy=status=='passed_gap_proxy',start_frame=start_frame,steps=len(records),final_position=position.tolist(),records=records,
                started_on_approach=bool(entered),entry_plane_reached=bool(any(r['gap_progress_m']>=-.25 for r in records) or (position-gap)@axis>=-.25),
                crossed_gap_center_plane=bool(crossed),exit_plane_reached=bool(crossed and (position-gap)@axis>=.25))
            from cofl.experiments.cofm_reference_eval import reference_join_metrics
            value['reference_joins']=reference_join_metrics([dict(r['reference'],route=route['directory']) for r in records])
            atomic_json(folder/'episode.json',value);results.append(value)
            atomic_json(a.output/'results.json',dict(episodes=results,passed=sum(r['passed_gap_proxy'] for r in results),
                scope='Closed-loop ideal execution with chord proxy, not physical AMB or real flight'))
            print(json.dumps({k:v for k,v in value.items() if k!='records'}),flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--dataset',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--field',choices=['teacher','network'],default='teacher');p.add_argument('--checkpoint',type=Path)
    p.add_argument('--device',default='cuda');p.add_argument('--max-steps',type=int,default=80);p.add_argument('--deadline',required=True)
    p.add_argument('--starts',type=Path,help='Predeclared model-independent valid approach starts, validation only')
    p.add_argument('--query-support',choices=['sensor','oracle'],default='sensor',help='Sensor default uses measured depth and pose only, no teacher reachability mask')
    p.add_argument('--candidate-spacing',type=float,default=.1,help='Independent proposal-density diagnostic; default preserves the original 10cm search')
    run(p.parse_args())


if __name__=='__main__':main()
