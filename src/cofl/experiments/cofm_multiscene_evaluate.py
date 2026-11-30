"""Auditable unseen-house/world-aligned evaluation and bounded endpoint replay."""
import argparse,json,time,hashlib,shutil
import copy
from pathlib import Path
import numpy as np
import torch
from cofl.models.cofm import CofMPolicy
from cofl.training.cofm_temporal import SequenceData,predict_all,metrics
from cofl.experiments.cofm_temporal import replay
from cofl.experiments.cofm_long_train import atomic_json
from cofl.runtime.temporal_field import world_vectors
from cofl.experiments.cofm_reference_eval import reference_subset,dense_visible_fields,reference_join_metrics,attach_pipeline_timing


def freeze(source,destination):
 source=Path(source).resolve();destination=Path(destination).resolve();destination.mkdir(parents=True,exist_ok=True)
 manifest=json.loads((source/'dataset.json').read_text())
 for r in manifest['routes']:
  for k in ['directory','teacher']:r[k]=str((source/r[k]).resolve())
 manifest['frozen_at_unix']=time.time();manifest['source_manifest']=str(source/'dataset.json')
 atomic_json(destination/'dataset.json',manifest);return manifest


def grouped_metrics(data,predictions,key):
 groups={};offset=0
 for route in data.manifest['routes']:
  groups.setdefault(route[key],[]).extend(range(offset,offset+route['frames']));offset+=route['frames']
 result={}
 for name,indices in groups.items():
  mapping={old:new for new,old in enumerate(indices)};view=copy.copy(data)
  view.frames=[data.frames[i] for i in indices];view.validation_ids=list(range(len(indices)))
  view.pairs=[(mapping[a],mapping[b],ia,ib) for a,b,ia,ib in data.pairs if a in mapping and b in mapping]
  view.manifest=dict(data.manifest,routes=[r for r in data.manifest['routes'] if r[key]==name])
  subset=[predictions[i] for i in indices];result[name]=metrics(view,subset)
  result[name]['near_gap']=near_gap_metrics(view,subset)
 return result


def near_gap_metrics(data,predictions,radius=.75):
 centers=[]
 for route in data.manifest['routes']:centers.extend([route['measured_gap_point_fine_xy']]*route['frames'])
 errors=[];angles=[];frames_with_support=set()
 for a,b,ia,ib in data.pairs:
  labels=data.frames[a]['labels'];near=np.linalg.norm(labels['world_xy'][ia]-centers[a],axis=1)<=radius
  if not near.any():continue
  ia,ib=ia[near],ib[near];frames_with_support.update([a,b])
  wa=world_vectors(predictions[a][ia],data.frames[a]['pose']['heading_rad'])
  wb=world_vectors(predictions[b][ib],data.frames[b]['pose']['heading_rad']);errors.append(wa-wb)
  norm=np.linalg.norm(wa,axis=1)*np.linalg.norm(wb,axis=1);good=norm>1e-8
  angles.append(np.rad2deg(np.arccos(np.clip(np.sum(wa[good]*wb[good],axis=1)/norm[good],-1,1))))
 error=np.concatenate(errors) if errors else np.empty((0,2));angle=np.concatenate(angles) if angles else np.empty(0)
 return dict(radius_from_measured_gap_m=radius,world_pair_count=len(error),frames_with_pair_support=len(frames_with_support),
  aligned_pair_rmse=float(np.sqrt(np.mean(error**2))) if len(error) else None,
  aligned_pair_angle_mean_deg=float(np.mean(angle)) if len(angle) else None,
  aligned_pair_angle_p95_deg=float(np.percentile(angle,95)) if len(angle) else None,
  valid_direction_count=len(angle))


def evaluate(dataset,checkpoint,output,split='test',device='cuda',planning=True):
 output=Path(output);output.mkdir(parents=True,exist_ok=True);torch.set_num_threads(4)
 snapshot=output/'evaluated-policy.pt'
 if Path(checkpoint).resolve()!=snapshot.resolve():
  temporary=output/'evaluated-policy.part.pt';shutil.copy2(checkpoint,temporary);temporary.replace(snapshot)
 model=CofMPolicy.load(snapshot).to(device).eval()
 data=SequenceData(dataset,device,model.config.image_size,evaluation_split=split)
 predictions=predict_all(model,data,output/'predictions');result=metrics(data,predictions)
 result['by_house']=grouped_metrics(data,predictions,'house_id')
 result['by_width_bucket']=grouped_metrics(data,predictions,'width_bucket')
 result['near_gap']=near_gap_metrics(data,predictions)
 result.update(checkpoint=str(Path(checkpoint).resolve()),dataset=str(Path(dataset).resolve()),
  checkpoint_sha256=hashlib.sha256(snapshot.read_bytes()).hexdigest(),checkpoint_artifact=str(snapshot.resolve()),
  dataset_manifest_sha256=hashlib.sha256((Path(dataset)/'dataset.json').read_bytes()).hexdigest(),
  evaluation_split=split,frames=len(data.frames),validation_frames=len(data.validation_ids),
  houses=sorted({r.get('house_id',r['scene_id']) for r in data.manifest['routes']}),
  evaluation='All reserved test houses, excluded from training and checkpoint selection' if split=='test' else 'All frozen validation houses only',
  pair_scope='all shared world_index points in the stored visible-label files; no 2048-pair training cap')
 if planning:
  selected=reference_subset(data)
  view,teacher,fields,timings=dense_visible_fields(selected,model,radius_m=5.)
  result['planning']={};atomic_json(output/'planning-query-timing.json',timings)
  for name,vectors in [('teacher',teacher),('trained',fields)]:
   for mode in ['A','B']:
    summary,refs=replay(view,vectors,continuous=mode=='A')
    summary['independent_endpoint_joins']=reference_join_metrics(refs)
    summary['field_support']='all depth-visible raster queries within 5m; no training-label sample cap'
    attach_pipeline_timing(summary,refs,timings,include_model=name=='trained')
    result['planning'][name+'_'+mode]=summary;atomic_json(output/(name+'_'+mode+'-references.json'),refs)
  result['planning_scope']='First collected route per validation/test house, complete 5m depth-visible query grid; recorded COG playback and ideal span feedback; no flight success claim'
 atomic_json(output/'evaluation.json',result)
 print(json.dumps({k:v for k,v in result.items() if k!='planning'}),flush=True);return result


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--dataset',type=Path,required=True)
 p.add_argument('--checkpoint',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
 p.add_argument('--split',choices=['validation','test'],default='test');p.add_argument('--device',default='cuda')
 p.add_argument('--no-planning',action='store_true');a=p.parse_args()
 evaluate(a.dataset,a.checkpoint,a.output,a.split,a.device,not a.no_planning)


if __name__=='__main__':main()
