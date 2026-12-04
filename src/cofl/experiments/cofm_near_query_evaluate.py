"""Fixed validation-only visible/near fit and raw world temporal evaluation."""
import argparse
import hashlib
import json
import time
from collections import defaultdict
from datetime import datetime
from pathlib import Path

import numpy as np
import torch

from cofl.experiments.cofm_actual_frame_fields import magnitude_support
from cofl.experiments.cofm_long_train import atomic_json
from cofl.experiments.cofm_map_metrics import field_metrics
from cofl.experiments.cofm_storage import require_headroom
from cofl.models.cofm import CofMPolicy
from cofl.runtime.temporal_field import world_vectors,rotation
from cofl.training.cofm_near_query import NearQueryOverlay
from cofl.training.cofm_near_evaluation_metrics import pooled_temporal_metrics
from cofl.training.cofm_temporal import SequenceData
from cofl.training.cofm_window import WindowIndex


def validation_windows(data):
    """Two routes/validation house, first/middle/last VALID contiguous5frames."""
    windows=WindowIndex(data,5).validation;selected=[]
    for house in sorted({w.house_id for w in windows}):
        routes=list(dict.fromkeys(w.route for w in windows if w.house_id==house))[:2]
        for route in routes:
            pool=[w for w in windows if w.house_id==house and w.route==route]
            for i in sorted(set(np.linspace(0,len(pool)-1,min(3,len(pool)),dtype=int))):selected.append(pool[i])
    return selected


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ['dataset','overlay','checkpoint','output','study-config']:p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--deadline',required=True);p.add_argument('--device',default='cuda');a=p.parse_args()
    end=datetime.fromisoformat(a.deadline)
    if end.tzinfo is None or time.time()>=end.timestamp():raise ValueError('Future timezone-aware deadline required')
    require_headroom(Path.cwd(),reserve_bytes=3_000_000_000);a.output.mkdir(exist_ok=False,parents=True)
    study_bytes=a.study_config.read_bytes();study=json.loads(study_bytes)
    if study['source_dataset_sha256']!=hashlib.sha256((a.dataset/'dataset.json').read_bytes()).hexdigest():raise ValueError('Validation data identity mismatch')
    if a.device=='cpu':torch.set_num_threads(2)
    model=CofMPolicy.load(a.checkpoint).to(a.device).eval()
    data=SequenceData(a.dataset,a.device,model.config.image_size);overlay=NearQueryOverlay(a.overlay,data)
    windows=validation_windows(data)
    if len({w.house_id for w in windows})!=3:raise ValueError('All3originalvalidationhouses required')
    plan=dict(study_config_sha256=hashlib.sha256(study_bytes).hexdigest(),checkpoint=str(a.checkpoint),
        checkpoint_sha256=hashlib.sha256(a.checkpoint.read_bytes()).hexdigest(),overlay_manifest_sha256=overlay.manifest_sha256,
        windows=[dict(route=w.route,house=w.house_id,split=w.split,frame_ids=w.frame_ids) for w in windows],
        scope='Validationonly;2routes/house,3valid5framewindows/route. Original visible labels and independenthiddennear TARGET fit separate.',
        query_context='Queryindependent existingdecoder; padding cropped out. No GT validity/teacher features supplied to image/goal encoder.',
        temporal='Original stored actuallyvisible worldpointIDs ONLY; hiddennear targets excluded; rawworld predictions no runtime averaging',
        limitations='Visibility is originalfloorprojection withgrid dilation, not complete physicalvisibility; target is originalfloor teacher, not relabelled mesh',
        source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),selection='Fixedrule before pairedtraining; no testloader/modelselection',training=False)
    atomic_json(a.output/'plan.json',plan)
    values=defaultdict(list);sequences=[];reports=[];frames_count=0
    for number,window in enumerate(windows):
        if time.time()>=end.timestamp():break
        ids=window.frame_ids;old=[data.frames[i]['labels'] for i in ids];near=[overlay(i) for i in ids]
        queries=[np.concatenate([o['query'],n['query']]) for o,n in zip(old,near)];size=max(len(q) for q in queries)
        padded=np.zeros((len(ids),size,2),np.float32)
        for i,q in enumerate(queries):padded[i,:len(q)]=q
        with torch.no_grad():pred=model(torch.as_tensor(padded,device=a.device),**data.inputs(ids)).cpu().numpy()
        sequence=[]
        for t,(frame_id,o,n) in enumerate(zip(ids,old,near)):
            ov=pred[t,:len(o['query'])];nv=pred[t,len(o['query']):len(queries[t])]
            pose=data.frames[frame_id]['pose'];yaw=pose['heading_rad'];goal=np.asarray(pose['state_xy'])+np.asarray(pose['goal_ego'])@rotation(yaw).T
            target_world=world_vectors(o['field'],yaw);pred_world=world_vectors(ov,yaw)
            direct=(goal-o['world_xy'])/5;denominator=np.linalg.norm(target_world,axis=1)*np.linalg.norm(direct,axis=1)
            angle=np.degrees(np.arccos(np.clip(np.sum(target_world*direct,axis=1)/np.maximum(denominator,1e-12),-1,1)))
            critical=(denominator>1e-8)&(angle>=30)
            for key,value in [('visible_target',o['field']),('visible_prediction',ov),('near_target',n['field']),('near_prediction',nv),('critical_mask',critical)]:values[key].append(value)
            sequence.append(dict(case_id=window.route,route_id=window.route,house_id=window.house_id,split=window.split,
                world_index=o['world_index'],target=target_world,predictions={'network':pred_world},reference_valid=np.ones(len(ov),bool)))
            np.savez_compressed(a.output/f'window-{number:02d}-frame-{t}.npz',world_index=o['world_index'],
                target_world=target_world,prediction_world=pred_world,visible_target=o['field'],visible_prediction=ov,
                near_query=n['query'],near_target=n['field'],near_prediction=nv,near_source_visible=n['source_visible'],critical=critical)
            frames_count+=1
        sequences.append(sequence);reports.append(dict(route=window.route,house=window.house_id,frame_ids=ids))
        atomic_json(a.output/'progress.json',dict(windows_done=len(sequences),expected_windows=len(windows),frame_encodes=frames_count))
    if not sequences:
        atomic_json(a.output/'results.json',dict(plan=plan,complete=False,reason='No validation window completed',near=None,visible=None,critical=None,temporal=None));return
    combined={k:np.concatenate(v) for k,v in values.items()}
    temporal=pooled_temporal_metrics(sequences,'network')
    result=dict(plan=plan,complete=len(sequences)==len(windows),windows=reports,frame_encodes=frames_count,
        near=field_metrics(combined['near_target'],combined['near_prediction']),
        visible=field_metrics(combined['visible_target'],combined['visible_prediction']),
        critical=field_metrics(combined['visible_target'],combined['visible_prediction'],combined['critical_mask']),
        visible_magnitude=magnitude_support(combined['visible_target'],combined['visible_prediction']),
        temporal=temporal,scope='Pooled point-level metrics; no averaging caseP95s or crossing windows. Hiddennear target labels NOTactualvisible temporal observations.')
    atomic_json(a.output/'results.json',result)
    print(json.dumps(dict(complete=result['complete'],frames=frames_count,near_rmse=result['near']['component_rmse'],near_angle=result['near']['direction_mean_deg'],visible_rmse=result['visible']['component_rmse'])))


if __name__=='__main__':main()
