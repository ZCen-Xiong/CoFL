"""Raw fields on cached ACTUAL initial poses of geometry-authored tasks.

No motion, rendering, training, GT filling, or runtime field averaging.
"""
import argparse
import hashlib
import json
import time
from collections import defaultdict
from datetime import datetime
from pathlib import Path

import numpy as np
from PIL import Image

from cofl.experiments.cofm_feedback_audit import array, observation_audit, state_error
from cofl.experiments.cofm_long_train import atomic_json
from cofl.experiments.cofm_map_benchmark import field_sampler, local_teacher, optimistic
from cofl.experiments.cofm_map_metrics import field_metrics
from cofl.experiments.cofm_multigap_evaluate import predict
from cofl.experiments.cofm_research_bounded_adapters import matched_world
from cofl.experiments.cofm_storage import require_headroom
from cofl.models.cofm import CofMPolicy
from cofl.planning.point_field import PointTeacher
from cofl.planning.rgbd_local_map import CameraIntrinsics, MappingConfig, build_local_map
from cofl.runtime.temporal_field import polar_queries, world_vectors
from cofl.simulation.amb import AmbGeometry, AmbState


def magnitude_support(target,prediction):
    ref=np.isfinite(target).all(1)&(np.linalg.norm(target,axis=1)>.01)
    supported=ref&np.isfinite(prediction).all(1);n=int(supported.sum());total=int(ref.sum())
    lengths=np.linalg.norm(prediction[supported],axis=1)
    return dict(reference_directions=total,supported_directions=n,
                missing_direction_fraction=(total-n)/total if total else None,
                supported_near_zero_fraction=float((lengths<=1e-4).mean()) if n else None,
                supported_magnitude_mean=float(lengths.mean()) if n else None,
                supported_magnitude_rms=float(np.sqrt(np.square(lengths).mean())) if n else None,
                near_zero_threshold=1e-4)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ['cases','episodes-root','checkpoint','other-checkpoint','output']:
        p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--deadline',required=True);p.add_argument('--max-queries',type=int,default=4096)
    p.add_argument('--max-cases',type=int);p.add_argument('--device',default='cuda')
    p.add_argument('--selection-report',type=Path)
    p.add_argument('--diagnostic-control',type=Path)
    p.add_argument('--diagnostic-treatment',type=Path)
    a=p.parse_args();end=datetime.fromisoformat(a.deadline)
    if end.tzinfo is None or time.time()>=end.timestamp() or a.max_queries<1:raise ValueError('Future timezone-aware deadline and positive query count required')
    require_headroom(Path.cwd(),reserve_bytes=3_000_000_000);a.output.mkdir(exist_ok=False,parents=True)
    source=a.episodes_root/'results.json';raw=source.read_bytes();data=json.loads(raw)
    cases_bytes=a.cases.read_bytes();cases=json.loads(cases_bytes)['cases']
    if a.max_cases is not None:
        if a.max_cases<1:raise ValueError('Positive max-cases required')
        cases=cases[:a.max_cases]
    if hashlib.sha256(cases_bytes).hexdigest()!=data['protocol']['cases_sha256']:raise ValueError('Source rollout task identity mismatch')
    checkpoints={'frozen50228':a.checkpoint,'prior73900':a.other_checkpoint}
    hashes={k:hashlib.sha256(v.read_bytes()).hexdigest() for k,v in checkpoints.items()}
    if hashes['frozen50228']!=data['protocol']['checkpoint_sha256']:raise ValueError('Source rollout model identity mismatch')
    candidate=dict(status='Not requested')
    if a.selection_report:
        if not a.selection_report.exists():candidate=dict(status='Study selection missing; old frozen fields still evaluated',path=str(a.selection_report))
        else:
            selected=json.loads(a.selection_report.read_text());candidate=dict(status='No qualified new model',path=str(a.selection_report),sha256=hashlib.sha256(a.selection_report.read_bytes()).hexdigest())
            if selected.get('qualified_new_model') is True:
                path=Path(selected['selected_checkpoint']);digest=hashlib.sha256(path.read_bytes()).hexdigest()
                if digest!=selected['selected_checkpoint_sha256']:raise ValueError('Selected candidate checkpoint changed')
                if digest not in hashes.values():
                    checkpoints['near_aligned_candidate']=path;hashes['near_aligned_candidate']=digest;candidate['status']='Qualified validation-selected candidate included'
    if bool(a.diagnostic_control)!=bool(a.diagnostic_treatment):raise ValueError('Paired diagnostic control and treatment required')
    if a.diagnostic_control:
        for label,path in [('matched_control600_diagnostic',a.diagnostic_control),('near600_UNQUALIFIED_diagnostic',a.diagnostic_treatment)]:
            digest=hashlib.sha256(path.read_bytes()).hexdigest()
            if digest in hashes.values():raise ValueError('Duplicate diagnostic model must not be counted twice')
            checkpoints[label]=path;hashes[label]=digest
        candidate['diagnostics']='Explicit unqualified paired models; NOT selected/deployable and not used to tune parameters. Same cached inputs/queries. Original teacher geometry differs from mesh reference.'
    if a.device=='cpu':
        import torch
        torch.set_num_threads(2)
    models={k:CofMPolicy.load(v).to(a.device).eval() for k,v in checkpoints.items()}
    protocol=dict(scope='Actual cached initial RGBD only; same input, goal, workspace and2cm PointTeacher',
        source_rollout=str(source),source_rollout_sha256=hashlib.sha256(raw).hexdigest(),
        cases_sha256=hashlib.sha256(cases_bytes).hexdigest(),checkpoint_sha256=hashes,
        max_queries=a.max_queries,selected_cases=len(cases),device=a.device,camera_height_m=.2,camera_body_yaw_rad=float(np.pi/4),candidate=candidate,
        teacher=dict(grid_m=.025,hard_clearance_m=.02,safety_band_m=.02,safety_weight=5.,v_norm=5.),
        reference='Matched15–25cm scan SURFACE, not watertight physical truth; frozenNN trained originalfloor/navmesh labels',
        mapping='Single current depth frame, free/occupied/unknown preserved; optimistic unknown is an assumption, not measured free',
        queries='Uniform core up to max_queries from shared25mm forward90deg radius(.05,5]m, plus ALL geometric.05–.25m nearcells. Reportcore/near separately; no GT free/reachability used toselect queries or build maps/NNinputs',
        NN='SingleRGBD+goal+queries; query-independent existingdecoder need_self_attn=False, no history',
        validity='Finite NN vectors on reference-free evaluation points are NOT an occupied/free/unknown prediction or safety certificate',
        identity_reference='Same teacher against itself is zero byconstruction, not independent correctness',
        temporal='One actualinitialframe/case: temporal errors unmeasurable/null, never zero',
        groups='Initial distance group and inherited width probe only; not new matchedheight physical door calibration',
        training_authorized=False,source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    atomic_json(a.output/'protocol.json',protocol)
    completed=[];failures=[];groups=defaultdict(list);geometry=AmbGeometry(arm1_axis_offset_rad=np.pi/4)
    for c in cases:
        if time.time()>=end.timestamp():break
        require_headroom(Path.cwd(),reserve_bytes=3_000_000_000)
        matches=[e for e in data['episodes'] if e['case']==c['id'] and e['method']=='neural' and e['mode']=='A']
        if len(matches)!=1 or not matches[0]['records']:
            failures.append(dict(case=c['id'],reason='Missing/duplicate actual initial neuralA observation'));continue
        e=matches[0];row=e['records'][0]
        proof=observation_audit(row,c,e,a.episodes_root,.1)
        state=AmbState(**row['state'])
        if proof['issues'] or state_error(state,AmbState(**c['initial_amb']['state']))>1e-7:
            failures.append(dict(case=c['id'],reason='Actual initial pose/observation audit failed',proof=proof));continue
        folder=Path(proof['folder']);rgb=np.asarray(Image.open(folder/'000000-rgb.png').convert('RGB'))
        depth,valid=array(folder/'000000-depth.npy'),array(folder/'000000-valid.npy')
        heading=geometry.camera_pose(state)['heading_rad'];world=matched_world(c)
        reference=PointTeacher(world).solve();ref=field_sampler(reference)
        # Map construction is independent of the later evaluation query set.
        measured=build_local_map(depth,valid,pose_xy=state.xy,yaw_rad=heading,
            intrinsics=CameraIntrinsics.from_hfov(depth.shape[1],depth.shape[0]),config=MappingConfig())
        local,status=local_teacher(measured,world,state.xy)
        opt,opt_status=local_teacher(optimistic(measured),world,state.xy)
        xx,yy=np.meshgrid(reference.x,reference.y);xy=np.stack([xx.ravel(),yy.ravel()],-1)
        q=polar_queries(xy,state.xy,heading);radius=np.linalg.norm(xy-state.xy,axis=1)
        geometry_mask=(np.abs(q[:,0])<=1)&(radius>.05)&(radius<=5)
        uniform=np.flatnonzero(geometry_mask)
        if len(uniform)>a.max_queries:uniform=uniform[np.linspace(0,len(uniform)-1,a.max_queries,dtype=int)]
        near_indices=np.flatnonzero(geometry_mask&(radius<=.25))
        indices=np.union1d(uniform,near_indices);core_mask=np.isin(indices,uniform);near_mask=np.isin(indices,near_indices)
        xy=xy[indices];q=q[indices].astype(np.float32);target=ref(xy)
        predictions={'reference_identity':target.copy(),'local_blocked':field_sampler(local)(xy),
                     'local_optimistic':field_sampler(opt)(xy),'goal_negative':(np.asarray(c['goal'])-xy)/5}
        for name,model in models.items():
            predictions[name]=world_vectors(predict(model,rgb,depth,valid,np.asarray(c['goal']),state.xy,heading,q,a.device),heading)
        reference_valid=np.isfinite(target).all(1);direct=predictions['goal_negative']
        denominator=np.linalg.norm(target,axis=1)*np.linalg.norm(direct,axis=1)
        angle=np.degrees(np.arccos(np.clip(np.sum(target*direct,axis=1)/np.maximum(denominator,1e-12),-1,1)))
        critical=reference_valid&(denominator>1e-8)&(angle>=30)
        ix,iy=np.rint(xy/.025).astype(np.int64).T;world_index=(ix<<32)^(iy&0xffffffff)
        case_out=a.output/c['id'];case_out.mkdir();measured.save(case_out/'measured-map.npz')
        np.savez_compressed(case_out/'raw-fields.npz',world_xy=xy,world_index=world_index,target=target,
                            reference_valid=reference_valid,critical=critical,uniform_core_mask=core_mask,near_mask=near_mask,**predictions)
        frame=dict(target=target,predictions=predictions,reference_valid=reference_valid,critical=critical,core_mask=core_mask,near_mask=near_mask)
        cohort=c.get('distance_cohort','unspecified_initial_distance')
        item=dict(case=c['id'],house=c['house_id'],split=c['split'],distance_cohort=cohort,
            observation_folder=str(folder),RGB_sha256=hashlib.sha256((folder/'000000-rgb.png').read_bytes()).hexdigest(),
            local_status=status,optimistic_status=opt_status,query_count=len(xy),uniform_core_queries=int(core_mask.sum()),near_queries=int(near_mask.sum()),
            metrics={k:dict(all=field_metrics(target[core_mask],v[core_mask],reference_valid[core_mask]),critical=field_metrics(target,v,critical&core_mask),near=field_metrics(target[near_mask],v[near_mask]),magnitude=magnitude_support(target[core_mask],v[core_mask])) for k,v in predictions.items()},
            temporal=None,temporal_reason='Only oneactualinitialframe; no overlap/time pair measured')
        completed.append(item);atomic_json(case_out/'metrics.json',item)
        for name in ['all','split/'+c['split'],'house/'+c['house_id'],'distance/'+cohort,'inherited_width/'+c.get('width_bucket','unknown')]:groups[name].append(frame)
        atomic_json(a.output/'progress.json',dict(completed=len(completed),expected=len(cases),failures=failures));print(c['id'],len(xy),flush=True)
    aggregate={}
    for name,frames in groups.items():
        target=np.concatenate([f['target'] for f in frames]);valid=np.concatenate([f['reference_valid'] for f in frames]);critical=np.concatenate([f['critical'] for f in frames])
        core=np.concatenate([f['core_mask'] for f in frames]);near=np.concatenate([f['near_mask'] for f in frames])
        values={k:np.concatenate([f['predictions'][k] for f in frames]) for k in frames[0]['predictions']}
        common=valid&core
        for key in ['local_blocked','frozen50228']:common&=np.isfinite(values[key]).all(1)
        aggregate[name]={k:dict(all=field_metrics(target[core],v[core],valid[core]),critical=field_metrics(target,v,critical&core),near=field_metrics(target[near],v[near]),shared_blocked_support=field_metrics(target,v,common),magnitude=magnitude_support(target[core],v[core])) for k,v in values.items()}
    atomic_json(a.output/'results.json',dict(protocol=protocol,completed_cases=completed,failures=failures,
        complete=len(completed)==len(cases) and not failures,aggregate=aggregate,temporal=None,
        note='P95 calculated over concatenated point errors, not averaged caseP95s; unsupported errors null. No new model trained.'))


if __name__=='__main__':main()
