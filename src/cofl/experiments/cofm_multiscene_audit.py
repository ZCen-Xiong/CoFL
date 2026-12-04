"""Audit real house splits, bottleneck coverage, canonical labels and storage."""
import argparse,json,hashlib
from collections import Counter
from pathlib import Path
import numpy as np
from cofl.experiments.cofm_multiscene_collect import house_split,directory_bytes
from cofl.runtime.temporal_field import world_vectors
from cofl.experiments.cofm_storage import measure_storage
from cofl.experiments.cofm_long_train import atomic_json
from cofl.experiments.cofm_screen import PROBE_VERSION


def audit(root):
 root=Path(root).resolve();source=root/'dataset';m=json.loads((source/'dataset.json').read_text())
 houses={};buckets=Counter();frames=0;failures=[];max_teacher_error=0.;max_position_error=0.;pair_points=0;assets={};unpaired=[];paired=0
 for r in m['routes']:
  h=r['house_id'];s=r['split'];houses.setdefault(h,dict(split=s,routes=0,frames=0))
  scene_manifest=root/'fine-scenes'/h/f"gap-{r['candidate_index']:02d}"/'scene.json'
  scene=json.loads(scene_manifest.read_text());asset=Path(scene['source_scene']).resolve()
  if asset!=(root/'assets'/h/(h+'.glb')).resolve():failures.append([h,'crop source does not match canonical original house asset'])
  if h not in assets:
   with asset.open('rb') as f:digest=hashlib.file_digest(f,'sha256').hexdigest()
   assets[h]=dict(source_glb=str(asset),sha256=digest,bytes=asset.stat().st_size)
  if houses[h]['split']!=s or s!=house_split(h):failures.append([h,'split mismatch'])
  houses[h]['routes']+=1;houses[h]['frames']+=r['frames'];frames+=r['frames'];buckets[r['width_bucket']]+=1
  if not .65<=r['measured_width_m']<=1.1:failures.append([h,'width out of band'])
  if r.get('measurement_version')!=PROBE_VERSION:failures.append([h,'outdated single-angle width measurement'])
  folder=source/r['directory'];poses=json.loads((folder/'poses.json').read_text())
  if len(poses)!=r['frames']:failures.append([h,'frame count mismatch'])
  xy=np.array([p['state_xy'] for p in poses]);arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(xy,axis=0),axis=1))]
  gap=np.asarray(r['measured_gap_point_fine_xy']);i=int(np.argmin(np.linalg.norm(xy-gap,axis=1)))
  if np.linalg.norm(xy[i]-gap)>.15 or arc[i]<.25 or arc[-1]-arc[i]<.25:failures.append([h,'missing approach/crossing/exit'])
  previous=None;route_paired=0
  for j,p in enumerate(poses):
   if j and abs(p['timestamp_s']-poses[j-1]['timestamp_s']-.2)>1e-7:failures.append([h,'time step mismatch'])
   for suffix in ['rgb.png','depth.npy','valid.npy','field.npz']:
    if not (folder/f'{j:06d}-{suffix}').exists():failures.append([h,'missing '+suffix])
   with np.load(folder/f'{j:06d}-field.npz') as f:labels={k:f[k] for k in ['world_index','world_xy','field']}
   if previous:
    ids,ia,ib=np.intersect1d(previous[0]['world_index'],labels['world_index'],return_indices=True)
    if len(ids)<16:unpaired.append(dict(house_id=h,route=r['directory'],frames=[j-1,j],shared_world_points=len(ids),reason='insufficient shared stored world IDs for paired loss; not a zero-error observation'))
    else:paired+=1;route_paired+=1
    if len(ids):
     error=world_vectors(previous[0]['field'][ia],previous[1])-world_vectors(labels['field'][ib],p['heading_rad'])
     position_error=float(np.abs(previous[0]['world_xy'][ia]-labels['world_xy'][ib]).max())
     max_position_error=max(max_position_error,position_error)
     if position_error>1e-6:failures.append([h,'world_index addresses different world positions'])
     max_teacher_error=max(max_teacher_error,float(np.abs(error).max()));pair_points+=len(ids)
   previous=(labels,p['heading_rad'])
  if not route_paired:failures.append([h,'route has no usable temporal supervision'])
 splits={s:sorted(h for h,v in houses.items() if v['split']==s) for s in ['train','validation','test']}
 if len({v['sha256'] for v in assets.values()})!=len(assets):failures.append(['assets','different house IDs share identical source GLB bytes'])
 result=dict(houses=houses,original_assets=assets,split_houses=splits,house_count=len(houses),routes=len(m['routes']),frames=frames,
  width_buckets=dict(buckets),primary_fraction=buckets['65-85cm']/max(1,len(m['routes'])),
  canonical_teacher_max_abs_world_difference=max_teacher_error,overlapping_world_points=pair_points,
  same_world_id_max_position_difference_m=max_position_error,
  paired_transition_count=paired,unpaired_transition_count=len(unpaired),unpaired_transitions=unpaired,
  paired_transition_coverage=paired/max(1,paired+len(unpaired)),
  new_root_bytes=directory_bytes(root),all_cofm_artifact_bytes=directory_bytes(root.parent),
  failures=failures,passed=not failures and max_teacher_error<1e-5 and measure_storage(Path.cwd(),refresh=True)['under_limit'])
 atomic_json(root/'dataset-audit.json',result);print(json.dumps(result),flush=True);return result


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True);a=p.parse_args()
 if not audit(a.root)['passed']:raise SystemExit('Dataset audit failed')


if __name__=='__main__':main()
