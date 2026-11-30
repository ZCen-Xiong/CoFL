"""Recheck pre-correction route geometry before resuming collection/training."""
import argparse,fcntl,hashlib,json
from pathlib import Path
import numpy as np
from cofl.experiments.cofm_long_train import atomic_json
from cofl.experiments.cofm_screen import probe,PROBE_VERSION


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True);a=p.parse_args()
 root=a.root.resolve();lock=(root/'research.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 path=root/'dataset/dataset.json';manifest=json.loads(path.read_text());backup=root/'dataset-before-width-v2.json'
 if not backup.exists():atomic_json(backup,manifest)
 kept=[];rejected=[]
 for r in manifest['routes']:
  crop=root/'fine-scenes'/r['house_id']/f"gap-{r['candidate_index']:02d}"
  meta=json.loads((crop/'scene.json').read_text());fm=meta['raster']
  teacher=root/'dataset'/r['teacher'];trajectory=np.load(teacher/'path.npy')
  target=np.asarray(r['measured_gap_point_fine_xy']);nearest=int(np.argmin(np.linalg.norm(trajectory-target,axis=1)))
  delta=trajectory[min(nearest+2,len(trajectory)-1)]-trajectory[max(0,nearest-2)]
  c=dict(center=trajectory[nearest].tolist(),heading=float(np.arctan2(delta[1],delta[0])))
  key=hashlib.sha256(json.dumps(c,sort_keys=True).encode()).hexdigest()[:16]
  folder=crop/('path-probe-'+key);cache=folder/('verified-'+PROBE_VERSION+'.json')
  if cache.exists():verified=json.loads(cache.read_text())
  else:
   verified=probe(Path(meta['source_scene']),Path(meta['scene_dataset']),fm['floor_y'],fm,[c],folder);atomic_json(cache,verified)
  if not verified:
   rejected.append(dict(route=r,reason='Angular opposing-facing surface probe outside width bands or unsupported',width_probe=str(cache)))
   print('REJECT',r['house_id'],r['candidate_index'],r['variant'],flush=True);continue
  actual=verified[0];r=dict(r,previous_measured_width_m=r['measured_width_m'],
   measured_width_m=actual['measured_width_m'],width_bucket=actual['width_bucket'],measurement=actual['measurement'],
   measurement_version=PROBE_VERSION,width_probe=str(cache),label=actual['width_bucket']+' '+PROBE_VERSION)
  kept.append(r);print('KEEP',r['house_id'],r['candidate_index'],r['variant'],round(r['measured_width_m'],4),flush=True)
 manifest.update(routes=kept,width_measurement_version=PROBE_VERSION)
 atomic_json(root/'width-revalidation.json',dict(before=len(manifest['routes'])+len(rejected),kept=len(kept),rejected=rejected,
  version=PROBE_VERSION,retention='Unreferenced failed packs retained for audit; excluded from dataset manifest'))
 atomic_json(path,manifest)
 with (root/'collection-rejections.jsonl').open('a') as f:
  for rejected_route in rejected:
   r=rejected_route['route'];f.write(json.dumps(dict(key=[r['house_id'],r['candidate_index'],r['variant']],error=PROBE_VERSION+' revalidation rejected'))+'\n')
 # A graceful controller stop can produce a phase marker although collection was intentionally interrupted.
 for name in ['expanded-collection-success.json','dataset-audit-success.json']:
  (root/name).unlink(missing_ok=True)
 print(json.dumps(dict(before=len(kept)+len(rejected),kept=len(kept),rejected=len(rejected))),flush=True)


if __name__=='__main__':main()
