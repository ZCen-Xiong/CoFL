"""Matched RGB-D observation benchmark: sensed map, reference-map teacher, NN.

No training. Reference geometry is the existing cropped floor/navmesh proxy,
not a certified horizontal mesh slice. Mapping never receives reference labels.
"""
import argparse
from collections import defaultdict,deque
from dataclasses import asdict,replace
import hashlib,json,time
from pathlib import Path
import numpy as np
from PIL import Image
from scipy.interpolate import RegularGridInterpolator

from cofl.experiments.cofm_long_train import atomic_json
from cofl.experiments.cofm_map_metrics import field_metrics,temporal_metrics
from cofl.experiments.cofm_multigap_evaluate import predict
from cofl.generation.sector.fields.sector_gt import _build_visible_bev_mask_3d
from cofl.planning.configuration_field import Box2D,PlanarWorld
from cofl.planning.narrow import GroundRaster
from cofl.planning.point_field import PointTeacher
from cofl.planning.rgbd_local_map import MappingConfig,CameraIntrinsics,LocalOccupancyMap,build_local_map,accumulate_local_maps
from cofl.runtime.temporal_field import rotation,world_vectors


def load_world(case):
    m=json.loads(Path(case['scene_manifest']).read_text());cfg=m['config']
    raster=GroundRaster(np.load(case['free_raster']),m['raster']['resolution_m'],-cfg['width']/2)
    return PlanarWorld(case['scene_id'],Box2D(0,cfg['length'],-cfg['width']/2,cfg['width']/2),(),tuple(case['start']),tuple(case['goal']),raster)


def field_sampler(teacher):
    if teacher is None:return lambda xy:np.full((*np.asarray(xy).shape[:-1],2),np.nan)
    x,y=teacher.x,teacher.y
    values=teacher.vectors.copy();values[~teacher.reachable]=0.
    interpolator=RegularGridInterpolator((y,x),values,bounds_error=False,fill_value=np.nan)
    support=RegularGridInterpolator((y,x),teacher.reachable.astype(float),bounds_error=False,fill_value=0.)
    def sample(xy):
        p=np.asarray(xy)[...,::-1];v=interpolator(p)
        return np.where((support(p)>1.-1e-7)[...,None],v,np.nan)
    return sample


def queries(x,y,position,yaw,depth,max_queries=4096):
    """Common workspace lattice + measured visibility; no occupancy/teacher labels."""
    xx,yy=np.meshgrid(x,y);world=np.stack((xx,yy),-1);ego=(world-position)@rotation(yaw)
    distance=np.linalg.norm(ego,axis=-1);angle=np.arctan2(ego[...,1],ego[...,0])
    visible=_build_visible_bev_mask_3d(ego[...,0],ego[...,1],np.zeros(xx.shape),np.array([0,.2,0]),
        np.array([1,0,0]),np.array([0,0,1]),np.pi/2,5.,depth,depth_visibility_tol_m=.1)
    mask=visible&(distance<=5)&(abs(angle)<=np.pi/4)&(distance>.05)
    indices=np.flatnonzero(mask)
    if len(indices)>max_queries:indices=indices[np.linspace(0,len(indices)-1,max_queries,dtype=int)]
    xy=world.reshape(-1,2)[indices];ix=np.rint(xy[:,0]/.025).astype(np.int64);iy=np.rint(xy[:,1]/.025).astype(np.int64)
    return dict(world_xy=xy,world_index=(ix<<32)^(iy&0xffffffff),query=np.stack((angle.ravel()[indices]/(np.pi/4),distance.ravel()[indices]/5),-1).astype(np.float32))


def local_teacher(local_map,world,position):
    """All methods know workspace bounds; no reference occupancy enters this path."""
    status=local_map.goal_status(world.goal_xy)
    status['start_status']=local_map.point_status(position)
    if not status['can_plan']:return None,status
    measured_world=PlanarWorld('sensed-map',world.bounds,(),tuple(position),world.goal_xy,local_map.raster)
    try:
        teacher=PointTeacher(measured_world,resolution=.025,clearance_m=.02,safety_band_m=.02,safety_weight=5.).solve()
        goal=teacher.locate(world.goal_xy)
        if not teacher.reachable[goal]:return None,dict(status,status='goal_fails_hard_clearance',can_plan=False)
        status.update(reachable_cells=int(teacher.reachable.sum()),field_generated=True)
        return teacher,status
    except ValueError as error:return None,dict(status,status='local_teacher_unavailable',can_plan=False,reason=str(error))


def optimistic(local_map):
    return LocalOccupancyMap(local_map.x.copy(),local_map.y.copy(),local_map.free_voxels,local_map.occupied_voxels,
        replace(local_map.config,unknown_policy='optimistic'),dict(local_map.diagnostics))


def run(a):
    import torch
    from cofl.models.cofm import CofMPolicy
    a.output.mkdir(parents=True,exist_ok=False)
    selection=json.loads(a.cases.read_text());cases=selection['cases'][:a.max_cases]
    checkpoints={'neural':a.checkpoint}
    if a.old_checkpoint:checkpoints['old_neural']=a.old_checkpoint
    models={key:CofMPolicy.load(path).to(a.device).eval() for key,path in checkpoints.items()}
    cfg=MappingConfig(radius_m=3.)
    protocol=dict(cases_sha256=hashlib.sha256(a.cases.read_bytes()).hexdigest(),cases_file=str(a.cases),case_count=len(cases),
        model_sha256={k:hashlib.sha256(p.read_bytes()).hexdigest() for k,p in checkpoints.items()},mapping=asdict(cfg),
        teacher=dict(resolution_m=.025,hard_clearance_m=.02,safety_band_m=.02,safety_weight=5.,v_norm=5.),
        primary_methods=['local_blocked','reference_teacher','neural'],auxiliary=['local_optimistic','local_history5','old_neural','goal_only_negative'],
        input_budget='Primary local map and NN use same single RGB-D frame; history5 has extra observations and is separate',
        reference_geometry='Existing cropped floor/navmesh raster, not horizontal mesh-band ground truth',
        geometry_difference='Sensed .15-.25m height band differs from reference floor/navmesh proxy; differences are not pure sensor noise',
        query_source='Shared workspace extent and measured floor-projected depth visibility only; no reference free-mask passed to mapping or NN',
        unknown='Primary unknown blocked; optimistic separately declares unknown assumed free; unavailable goals yield missing vectors, never zero error',
        metric_scope='Raw world fields, no runtime memory; previously used test split never used for tuning',
        timing='Cached sensor acquisition/IO excluded for all; include method preprocessing/solve; reference cold solve separately amortized',
        source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    atomic_json(a.output/'protocol.json',protocol);all_cases=[];group_frames=defaultdict(list)
    for case in cases:
        from cofl.experiments.cofm_window_research import capacity
        if capacity(Path.cwd())['bytes']>97_000_000_000:raise RuntimeError('Keep 3GB storage headroom')
        folder=a.output/case['id'];folder.mkdir();world=load_world(case)
        start=time.perf_counter();reference=PointTeacher(world).solve();cold=time.perf_counter()-start;reference_field=field_sampler(reference)
        with np.load(case['teacher']) as f:
            identity_error=float(np.max(np.abs(reference.vectors-f['field']))) if reference.vectors.shape==f['field'].shape else None
        if identity_error is None or identity_error>1e-6:raise RuntimeError('Recomputed same-teacher reference differs from frozen field')
        history=deque(maxlen=5);rows=[];frames=[]
        for frame in case['frames']:
            pose=frame['pose'];position=np.asarray(pose['state_xy']);yaw=pose['heading_rad']
            rgb=np.asarray(Image.open(frame['rgb']).convert('RGB'));depth=np.load(frame['depth']);valid=np.load(frame['valid'])
            begin=time.perf_counter();measured=build_local_map(depth,valid,pose_xy=position,yaw_rad=yaw,config=cfg,
                intrinsics=CameraIntrinsics.from_hfov(depth.shape[1],depth.shape[0]));mapping_s=time.perf_counter()-begin
            measured.save(folder/f"frame-{frame['index']:06d}-map.npz");history.append(measured)
            fusion_start=time.perf_counter();fused=accumulate_local_maps(history);fusion_s=time.perf_counter()-fusion_start
            # Build both maps BEFORE creating the evaluation query list.
            maps={'local_blocked':measured,'local_optimistic':optimistic(measured),'local_history5':fused}
            solved={};statuses={};latency={}
            for key,mapped in maps.items():
                start=time.perf_counter();solved[key],statuses[key]=local_teacher(mapped,world,position)
                latency[key]=dict(mapping_s=mapping_s,fusion_s=fusion_s if key=='local_history5' else 0.,teacher_s=time.perf_counter()-start)
            q=queries(reference.x,reference.y,position,yaw,depth,a.max_queries)
            start=time.perf_counter();target=reference_field(q['world_xy']);reference_query_s=time.perf_counter()-start
            predictions={'reference_teacher':target.copy(),'goal_only_negative':(np.asarray(case['goal'])-q['world_xy'])/5}
            predictions.update({key:field_sampler(teacher)(q['world_xy']) for key,teacher in solved.items()})
            for key,model in models.items():
                if a.device.startswith('cuda'):torch.cuda.synchronize()
                start=time.perf_counter();raw=predict(model,rgb,depth,valid,np.asarray(case['goal']),position,yaw,q['query'],a.device)
                if a.device.startswith('cuda'):torch.cuda.synchronize()
                latency[key]=dict(preprocessing_and_inference_s=time.perf_counter()-start)
                predictions[key]=world_vectors(raw,yaw)
            reference_valid=np.isfinite(target).all(-1)
            direct=predictions['goal_only_negative'];den=np.linalg.norm(target,axis=1)*np.linalg.norm(direct,axis=1)
            turn=np.rad2deg(np.arccos(np.clip(np.sum(target*direct,axis=1)/np.maximum(den,1e-12),-1,1)))
            critical=reference_valid&(den>1e-8)&(turn>=30)
            raw_frame=dict(case_id=case['id'],house_id=case['house_id'],split=case['split'],world_index=q['world_index'],
                target=target,predictions=predictions,reference_valid=reference_valid,critical=critical)
            frames.append(raw_frame)
            for key in ['all','split/'+case['split'],'house/'+case['house_id']]:group_frames[key].append(raw_frame)
            np.savez_compressed(folder/f"frame-{frame['index']:06d}-predictions.npz",world_xy=q['world_xy'],world_index=q['world_index'],
                target=target,reference_valid=reference_valid,critical=critical,**predictions)
            row=dict(frame_index=frame['index'],timestamp_s=frame['timestamp_s'],mapping=measured.diagnostics,local_status=statuses,
                methods={key:dict(overall=field_metrics(target,pred,reference_valid),critical=field_metrics(target,pred,critical)) for key,pred in predictions.items()},
                latency=latency,reference_query_s=reference_query_s,reference_cold_s=cold,query_count=len(target),reference_valid_points=int(reference_valid.sum()))
            rows.append(row);atomic_json(folder/'frames.json',rows)
        case_result=dict(case=case,reference_identity_max_abs=identity_error,reference_cold_s=cold,frames=rows,
            temporal={key:temporal_metrics(frames,key) for key in models.keys()|{'reference_teacher','local_blocked','local_optimistic','local_history5'}})
        atomic_json(folder/'results.json',case_result);all_cases.append(case_result)
        atomic_json(a.output/'progress.json',dict(completed_cases=len(all_cases),total_cases=len(cases),last_house=case['house_id']))
        print(json.dumps(dict(house=case['house_id'],split=case['split'],frames=len(rows),neural_rmse=rows[0]['methods']['neural']['overall']['component_rmse'],map_status=rows[0]['local_status'])),flush=True)
    aggregate={};aggregate_common={};aggregate_critical={}
    for group,frames in group_frames.items():
        target=np.concatenate([f['target'] for f in frames]);mask=np.concatenate([f['reference_valid'] for f in frames])
        aggregate[group]={key:field_metrics(target,np.concatenate([f['predictions'][key] for f in frames]),mask) for key in frames[0]['predictions']}
        common=mask.copy()
        for key in ['local_blocked','reference_teacher','neural']:
            common &= np.isfinite(np.concatenate([f['predictions'][key] for f in frames])).all(-1)
        aggregate_common[group]={key:field_metrics(target,np.concatenate([f['predictions'][key] for f in frames]),common) for key in frames[0]['predictions']}
        critical=np.concatenate([f['critical'] for f in frames])
        aggregate_critical[group]={key:field_metrics(target,np.concatenate([f['predictions'][key] for f in frames]),critical) for key in frames[0]['predictions']}
    atomic_json(a.output/'results.json',dict(protocol=protocol,cases=all_cases,aggregate=aggregate,aggregate_common=aggregate_common,aggregate_critical=aggregate_critical,
        note='Coverage and conditional errors must be read together; oracle reference zero fit error is expected by construction'))


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--cases',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--checkpoint',type=Path,required=True);p.add_argument('--old-checkpoint',type=Path);p.add_argument('--device',default='cuda')
    p.add_argument('--max-cases',type=int,default=20);p.add_argument('--max-queries',type=int,default=4096);run(p.parse_args())


if __name__=='__main__':main()
