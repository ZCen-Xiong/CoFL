"""Visible dense queries and independent two-endpoint reference join measurements."""
import copy,time
from collections import Counter
from pathlib import Path
import numpy as np
import torch
from cofl.experiments.matterport_routes import local_labels


def reference_subset(data,per_house=1):
    """Fixed first-route coverage by house, independent of model success."""
    chosen=set();counts=Counter()
    for r in data.manifest['routes']:
        h=r.get('house_id',r['scene_id'])
        if counts[h]<per_house:chosen.add(r['directory']);counts[h]+=1
    view=copy.copy(data);indices=[];routes=[];offset=0
    for r in data.manifest['routes']:
        if r['directory'] in chosen:indices.extend(range(offset,offset+r['frames']));routes.append(r)
        offset+=r['frames']
    mapping={old:new for new,old in enumerate(indices)};view.frames=[data.frames[i] for i in indices]
    view.manifest=dict(data.manifest,routes=routes);view.validation_ids=list(range(len(indices)));view.train_ids=[]
    view.pairs=[(mapping[a],mapping[b],ia,ib) for a,b,ia,ib in data.pairs if a in mapping and b in mapping];view.train_pairs=[]
    return view


def visible_near_labels(teacher,pose,depth,height=.2,radius_m=2.):
    # The network was trained on r/5, even when only nearby points are requested.
    labels=local_labels(teacher,pose['state_xy'],heading=pose['heading_rad'],depth=depth,height=height,radius=5.)
    keep=labels['query'][:,1]<=radius_m/5+1e-7
    return {k:v[keep] for k,v in labels.items()}


@torch.no_grad()
def dense_visible_fields(data,model,radius_m=2.):
    model.eval();device=next(model.parameters()).device;view=copy.copy(data);view.frames=[]
    teacher_fields=[];predictions=[];timings=[];offset=0
    for route in data.manifest['routes']:
        with np.load(data.root/route['teacher']/'teacher.npz') as archive:
            teacher={k:archive[k] for k in ['x','y','field','reachable','terminal']}
        folder=data.root/route['directory']
        for i in range(route['frames']):
            frame=data.frames[offset+i];pose=frame['pose'];start=time.perf_counter()
            labels=visible_near_labels(teacher,pose,np.load(folder/f'{i:06d}-depth.npy'),data.manifest.get('camera_height_m',.2),radius_m)
            stored=frame['labels'];inside=stored['query'][:,1]<=radius_m/5+1e-7
            missing=np.setdiff1d(stored['world_index'][inside],labels['world_index'])
            if len(missing):raise ValueError('Dense replay visibility differs from stored supervision')
            preparation=time.perf_counter()-start
            if device.type=='cuda':torch.cuda.synchronize(device)
            start=time.perf_counter()
            if len(labels['query']):
                context=model.decoder.prepare_context(model.encode(**data.inputs([offset+i])))
                query=torch.as_tensor(labels['query'],device=device)[None]
                chunks=[model.decoder.decode(q,context)[0].cpu().numpy() for q in query.split(4096,dim=1)]
                field=np.concatenate(chunks)
            else:field=np.empty((0,2),np.float32)
            if device.type=='cuda':torch.cuda.synchronize(device)
            timings.append(dict(route=route['directory'],frame=i,queries=len(field),stored_queries_in_radius=int(inside.sum()),query_preparation_s=preparation,model_input_and_inference_s=time.perf_counter()-start))
            view.frames.append(dict(pose=pose,labels=labels));teacher_fields.append(labels['field']);predictions.append(field)
        offset+=route['frames']
    view.manifest=dict(data.manifest,planning_query_support=dict(radius_m=radius_m,spacing_m=.025,visibility='same depth mask as supervision; no 4096-point training-label cap',normalization='theta/(pi/4),r/5'))
    return view,teacher_fields,predictions,timings


def _reference_at(record,elapsed):
    trajectory=np.asarray(record['endpoints_world']);step=record['integration_dt_s'];index=elapsed/step
    if index<0 or index>len(trajectory)-1+1e-7:return None
    index=min(index,len(trajectory)-1);lo=int(np.floor(index+1e-9));hi=min(lo+1,len(trajectory)-1)
    return trajectory[lo]+(index-lo)*(trajectory[hi]-trajectory[lo])


def reference_join_metrics(records):
    previous={};positions=[];velocities=[];consecutive=0;consecutive_velocity=0;missing=0;status=Counter();failures=Counter()
    for record in records:
        status[record['status']]+=1;failures.update(record.get('integration_failures',{}))
        if record['status']!='ok':continue
        old=previous.get(record['route']);dt=record['integration_dt_s'];current=np.asarray(record['endpoints_world'])
        if old is not None:
            elapsed=record['timestamp_s']-old['timestamp_s'];start=_reference_at(old,elapsed)
            if start is None:missing+=1
            else:
                positions.append(float(np.linalg.norm(current[0]-start,axis=1).max()))
                consecutive+=int(abs(elapsed-.2)<1e-6)
                following=_reference_at(old,elapsed+dt)
                if following is not None:
                    velocities.append(float(np.linalg.norm((current[1]-current[0]-(following-start))/dt,axis=1).max()))
                    consecutive_velocity+=int(abs(elapsed-.2)<1e-6)
        previous[record['route']]=record
    return dict(successful_reference_frames=status['ok'],total_frames=len(records),status_frame_counts=dict(status),
        checked_reference_links=len(positions),checked_consecutive_02s_links=consecutive,uncovered_previous_reference_links=missing,
        checked_velocity_links=len(velocities),checked_consecutive_02s_velocity_links=consecutive_velocity,
        position_links_without_velocity_support=len(positions)-len(velocities),
        unmeasured_velocity_links=missing+len(positions)-len(velocities),
        endpoint_position_jump_max_m=max(positions) if positions else None,
        endpoint_position_jump_p95_m=float(np.percentile(positions,95)) if positions else None,
        endpoint_velocity_jump_max_m_s=max(velocities) if velocities else None,
        integration_candidate_failure_counts=dict(failures),
        interpretation='Reference-to-reference comparison at the same timestamp; no matching reference means unmeasured, never zero error')


def attach_pipeline_timing(summary,records,timings,include_model):
    lookup={(r['route'],r['frame']):r for r in timings};durations=[]
    for r in records:
        t=lookup[(r['route'],r['frame'])]
        duration=t['query_preparation_s']+r['memory_update_seconds']+r['planning_seconds']
        if include_model:duration+=t['model_input_and_inference_s']
        durations.append(duration)
    summary['offline_frame_compute_p95_s']=float(np.percentile(durations,95))
    summary['offline_frame_compute_median_s']=float(np.median(durations))
    summary['offline_frame_compute_max_s']=float(max(durations))
    period=summary.get('config',{}).get('period_s',.2)
    summary['offline_compute_fraction_exceeding_period']=float(np.mean(np.asarray(durations)>period))
    summary['timing_scope']='Depth/query preparation + optional RGB-D loading/model inference + memory + planning, no sensor acquisition or flight controller'
