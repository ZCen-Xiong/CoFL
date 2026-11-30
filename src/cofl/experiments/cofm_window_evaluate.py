"""Full stored-query world consistency at multiple lags, with no memory averaging."""
import argparse,hashlib,json,math,shutil,time
from pathlib import Path
import numpy as np
import torch
from cofl.training.cofm_temporal import SequenceData
from cofl.runtime.temporal_field import world_vectors
from cofl.experiments.cofm_multiscene_evaluate import evaluate
from cofl.experiments.cofm_long_train import atomic_json
from cofl.training.cofm_checkpoint_selection import world_consistency_score


class PairAccumulator:
    def __init__(self):
        self.power=0.;self.points=0;self.angles=[];self.possible=0;self.measured=0;self.union_points=0
    def add(self,a,b):
        if not len(a):return
        self.measured+=1;self.points+=len(a);self.power+=float(np.square(a-b).sum())
        denominator=np.linalg.norm(a,axis=1)*np.linalg.norm(b,axis=1);good=denominator>1e-8
        self.angles.append(np.rad2deg(np.arccos(np.clip((a[good]*b[good]).sum(1)/denominator[good],-1,1))))
    def result(self):
        angle=np.concatenate(self.angles) if self.angles else np.empty(0)
        return dict(aligned_pair_rmse=math.sqrt(self.power/(self.points*2)) if self.points else None,
            aligned_pair_angle_mean_deg=float(angle.mean()) if len(angle) else None,
            aligned_pair_angle_p95_deg=float(np.percentile(angle,95)) if len(angle) else None,
            evaluated_world_pairs=self.points,evaluated_pair_directions=len(angle),
            pair_direction_coverage=len(angle)/self.points if self.points else 0.,
            union_world_point_observations=self.union_points,
            common_world_point_coverage=self.points/self.union_points if self.union_points else None,
            possible_frame_pairs=self.possible,evaluated_frame_pairs=self.measured,
            frame_pair_coverage=self.measured/self.possible if self.possible else 0.)


def lag_metrics(data,predictions,lags=(1,2,4),near_radius=.75):
    result={}
    for lag in lags:
        groups={};offset=0
        def get(key):
            if key not in groups:groups[key]=[PairAccumulator(),PairAccumulator()]
            return groups[key]
        for route in data.manifest['routes']:
            keys=['all','house/'+route['house_id'],'bucket/'+route['width_bucket']]
            for key in keys:
                for a in get(key):a.possible+=max(0,route['frames']-lag)
            for i in range(route['frames']-lag):
                a,b=offset+i,offset+i+lag;fa,fb=data.frames[a],data.frames[b]
                _,ia,ib=np.intersect1d(fa['labels']['world_index'],fb['labels']['world_index'],return_indices=True)
                union=np.union1d(fa['labels']['world_index'],fb['labels']['world_index'])
                na=np.linalg.norm(fa['labels']['world_xy']-route['measured_gap_point_fine_xy'],axis=1)<=near_radius
                nb=np.linalg.norm(fb['labels']['world_xy']-route['measured_gap_point_fine_xy'],axis=1)<=near_radius
                near_union=np.union1d(fa['labels']['world_index'][na],fb['labels']['world_index'][nb])
                for key in keys:
                    get(key)[0].union_points+=len(union);get(key)[1].union_points+=len(near_union)
                if not len(ia):continue
                wa=world_vectors(predictions[a][ia],fa['pose']['heading_rad'])
                wb=world_vectors(predictions[b][ib],fb['pose']['heading_rad'])
                near=np.linalg.norm(fa['labels']['world_xy'][ia]-route['measured_gap_point_fine_xy'],axis=1)<=near_radius
                for key in keys:
                    total,local=get(key);total.add(wa,wb);local.add(wa[near],wb[near])
            offset+=route['frames']
        def finish(key):
            total,local=groups[key];v=total.result();v['near_gap']=dict(local.result(),radius_from_measured_gap_m=near_radius)
            return v
        v=finish('all');v.update(lag_frames=lag,dt_s=lag*.2,
            by_house={key[6:]:finish(key) for key in groups if key.startswith('house/')},
            by_width_bucket={key[7:]:finish(key) for key in groups if key.startswith('bucket/')})
        result[str(lag)]=v
    return result


def amplitude_metrics(data,predictions):
    count=power=target_power=near_count=near_error=near_target=0.;nonterminal=near_zero=0;offset=0
    for route in data.manifest['routes']:
        for i in range(route['frames']):
            labels=data.frames[offset+i]['labels'];p=predictions[offset+i].astype(np.float64);t=labels['field'].astype(np.float64)
            count+=p.size;power+=float(np.square(p).sum());target_power+=float(np.square(t).sum())
            directed=np.linalg.norm(t,axis=1)>.01;nonterminal+=int(directed.sum())
            near_zero+=int((directed&(np.linalg.norm(p,axis=1)<.001)).sum())
            near=np.linalg.norm(labels['world_xy']-route['measured_gap_point_fine_xy'],axis=1)<=.75
            near_count+=int(near.sum())*2;near_error+=float(np.square(p[near]-t[near]).sum());near_target+=float(np.square(t[near]).sum())
        offset+=route['frames']
    return dict(amplitude_rms_ratio=math.sqrt(power/target_power),nonterminal_count=nonterminal,
        near_zero_prediction_fraction=near_zero/nonterminal if nonterminal else None,
        near_teacher_field_rmse=math.sqrt(near_error/near_count) if near_count else None,
        zero_prediction_teacher_component_rmse=math.sqrt(target_power/count),
        near_zero_prediction_teacher_component_rmse=math.sqrt(near_target/near_count) if near_count else None)


def multiframe_score(value,lags=(1,2,4)):
    values=[]
    for lag in lags:
        item=value['lag_metrics'][str(lag)]
        groups=list(item['by_house'].values()) or [item]
        if any(h['aligned_pair_angle_mean_deg'] is None or h['aligned_pair_angle_p95_deg'] is None for h in groups):return float('inf')
        values.append(world_consistency_score(item))
    return sum(values)/len(values)


def window_guard(value,baseline,lags=(1,2,4)):
    def finite(x):return x is not None and math.isfinite(x)
    for key in ['heldout_field_rmse','heldout_direction_error_deg']:
        if not finite(value[key]) or not finite(baseline[key]):return False
    if value['heldout_field_rmse']>1.1*baseline['heldout_field_rmse']:return False
    if value['heldout_direction_error_deg']>1.1*baseline['heldout_direction_error_deg']:return False
    a=value['amplitude'];b=baseline['amplitude']
    for key in ['amplitude_rms_ratio','near_zero_prediction_fraction','near_teacher_field_rmse']:
        if not finite(a[key]) or not finite(b[key]):return False
    if not .7<=a['amplitude_rms_ratio']<=1.3 or a['near_zero_prediction_fraction']>.01:return False
    if a['near_teacher_field_rmse']>1.1*b['near_teacher_field_rmse']:return False
    for lag in lags:
        x=value['lag_metrics'][str(lag)];y=baseline['lag_metrics'][str(lag)]
        if x['pair_direction_coverage']<.99 or x['aligned_pair_rmse'] is None:return False
        if x['aligned_pair_rmse']>1.1*y['aligned_pair_rmse']:return False
        if any(h['pair_direction_coverage']<.99 for h in x['by_house'].values()):return False
    return math.isfinite(multiframe_score(value,lags))


def augment(dataset,output,*,reuse=None):
    """Only add metrics in a NEW output; never alter old prediction artifacts."""
    output=Path(output);output.mkdir(parents=True,exist_ok=True)
    if reuse is not None:
        reuse=Path(reuse).resolve()
        if output.resolve()==reuse:raise ValueError('Cannot overwrite reused evaluation')
        value=json.loads((reuse/'evaluation.json').read_text());prediction_dir=Path(value.get('prediction_artifacts',reuse/'predictions'))
        snapshot=Path(value['checkpoint_artifact']);shutil.copy2(snapshot,output/'evaluated-policy.pt')
        value=dict(value,reused_inference_from=str(reuse),checkpoint_artifact=str((output/'evaluated-policy.pt').resolve()))
    else:
        value=json.loads((output/'evaluation.json').read_text());prediction_dir=output/'predictions'
    expected=hashlib.sha256((Path(dataset)/'dataset.json').read_bytes()).hexdigest()
    if value['dataset_manifest_sha256']!=expected:raise ValueError('Different dataset manifest')
    if hashlib.sha256(Path(value['checkpoint_artifact']).read_bytes()).hexdigest()!=value['checkpoint_sha256']:
        raise ValueError('Checkpoint snapshot mismatch')
    data=SequenceData(dataset,'cpu',evaluation_split=value['evaluation_split'])
    if len(data.frames)!=value['frames']:raise ValueError('Evaluation frame count mismatch')
    predictions=[]
    for i,frame in enumerate(data.frames):
        with np.load(prediction_dir/f'{i:06d}.npz') as f:
            if not np.array_equal(f['world_index'],frame['labels']['world_index']):raise ValueError('Prediction query ID mismatch')
            predictions.append(f['field'])
    value['lag_metrics']=lag_metrics(data,predictions);value['amplitude']=amplitude_metrics(data,predictions)
    score=multiframe_score(value)
    value['multiframe_equal_house_score']=score if math.isfinite(score) else None
    value['prediction_artifacts']=str(prediction_dir.resolve())
    value['temporal_scope']='Raw single-frame predictions, world-aligned matched stored points at 0.2/0.4/0.8s; no memory averaging'
    atomic_json(output/'evaluation.json',value);atomic_json(output/'complete.json',dict(checkpoint_sha256=value['checkpoint_sha256'],dataset_manifest_sha256=expected))
    print(json.dumps({k:value[k] for k in ['evaluation_split','frames','multiframe_equal_house_score','amplitude']}),flush=True)
    return value


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset',type=Path,required=True);parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--checkpoint',type=Path);parser.add_argument('--reuse',type=Path)
    parser.add_argument('--split',choices=['validation','test'],default='validation');parser.add_argument('--planning',action='store_true')
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    if bool(args.checkpoint)==bool(args.reuse):parser.error('Choose exactly one of --checkpoint or --reuse')
    source=Path(args.reuse/'evaluated-policy.pt') if args.reuse else args.checkpoint
    identity=dict(dataset_manifest_sha256=hashlib.sha256((args.dataset/'dataset.json').read_bytes()).hexdigest(),
        checkpoint_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),split=args.split,planning=args.planning,
        reused_inference_from=str(args.reuse.resolve()) if args.reuse else None,protocol='cofm_window_evaluation_v1')
    request=args.output/'evaluation-request.json'
    if request.exists():
        if json.loads(request.read_text())!=identity:raise ValueError('Cannot reuse output for a different evaluation')
        if (args.output/'complete.json').exists():
            print('Already completed matching evaluation',flush=True);return
    else:
        if any(args.output.iterdir()):raise FileExistsError('Evaluation output must be empty or have a matching request')
        atomic_json(request,identity)
    if args.reuse:
        if json.loads((args.reuse/'evaluation.json').read_text())['evaluation_split']!=args.split:raise ValueError('Reuse split mismatch')
        augment(args.dataset,args.output,reuse=args.reuse)
    else:
        if args.checkpoint is None:parser.error('--checkpoint or --reuse required')
        raw=args.output/'evaluation.json'
        if raw.exists():
            cached=json.loads(raw.read_text())
            if cached['checkpoint_sha256']!=identity['checkpoint_sha256']:raise ValueError('Cached inference checksum mismatch')
        else:evaluate(args.dataset,args.checkpoint,args.output,args.split,planning=args.planning)
        augment(args.dataset,args.output)


if __name__=='__main__':main()
