"""Survey downloaded MP3D houses, coarse-route screen, actual low-height gap probes."""
import argparse,json,math,shutil,subprocess,time
from datetime import datetime,timezone
from pathlib import Path
import numpy as np
import yaml
from cofl.app.config import load_config
from cofl.app.cofm import CofMService,MTaskRequest
from cofl.experiments.cofm_long_train import atomic_json
from cofl.generation import matterport_worker

ROOT=Path(__file__).resolve().parents[3]
HAB=ROOT/'.habitat/cofm/bin/python'


def worker(args,output):
 output=Path(output);output.mkdir(parents=True,exist_ok=True)
 cmd=[str(HAB),str(Path(matterport_worker.__file__).resolve()),*args,'--output',str(output)]
 r=subprocess.run(cmd,capture_output=True,text=True,timeout=240)
 (output/'worker.log').write_text(r.stdout+r.stderr)
 if r.returncode:raise RuntimeError(f'Habitat worker failed: {output}/worker.log')


PROBE_VERSION='angular-facing-v2'
PROBE_OFFSETS=np.array([-.04,-.02,0,.02,.04])
PROBE_ANGLES=np.deg2rad(np.arange(-45,46,5))
PROBE_LOCAL=np.deg2rad(np.array([-2.,0.,2.]))


def classify_width_probe(depths,heading):
 """Reject oblique inflation and unrelated perpendicular walls near a corner."""
 depths=np.asarray(depths).reshape(5,len(PROBE_ANGLES),2,3)
 ray_angles=heading+math.pi/2+PROBE_ANGLES[:,None]+np.array([0,math.pi])[None,:]
 angles=ray_angles[...,None]+PROBE_LOCAL
 directions=np.stack((np.cos(angles),np.sin(angles)),-1)
 endpoints=depths[...,None]*directions[None]
 tangent=endpoints[...,2,:]-endpoints[...,0,:]
 norm=np.linalg.norm(tangent,axis=-1)
 alignment=np.abs(np.sum(tangent*directions[None,...,1,:],axis=-1))/np.maximum(norm,1e-12)
 facing=np.all((alignment<=math.sin(math.radians(25)))&(norm>1e-5),axis=-1)
 valid=np.all((depths>.002)&(depths<2.99),axis=(-1,-2))&facing
 widths=depths[...,1].sum(-1)
 per_section=np.min(np.where(valid,widths,np.inf),axis=1)
 finite=np.isfinite(per_section)
 if not finite.any():return None
 minimum=float(per_section[finite].min())
 if minimum<.65 or minimum>1.1:return None
 primary=finite&(per_section>=.65)&(per_section<=.85)
 secondary=finite&(per_section>.85)&(per_section<=1.1)
 mask=primary if minimum<=.85 else secondary
 if not np.any(mask[:-1]&mask[1:]):return None
 section=int(np.argmin(np.where(mask,per_section,np.inf)))
 angle=int(np.argmin(np.where(valid[section],widths[section],np.inf)))
 return dict(measured_width_m=float(per_section[section]),width_bucket='65-85cm' if minimum<=.85 else '85-110cm',
  section_index=section,normal_offset_deg=float(np.rad2deg(PROBE_ANGLES[angle])),
  cross_section_minima_m=[float(v) if np.isfinite(v) else None for v in per_section],
  measurement_version=PROBE_VERSION,measurement='minimum opposing-facing-surface width across +/-45deg and five sections at floor+0.2m; adjacent sections required')


def probe(scene,dataset,floor,origin,candidates,output):
 poses=[]
 for c in candidates:
  for offset in PROBE_OFFSETS:
   xy=np.asarray(c['center'])+offset*np.array([math.cos(c['heading']),math.sin(c['heading'])])
   for delta in PROBE_ANGLES:
    for angle in [c['heading']+math.pi/2+delta,c['heading']-math.pi/2+delta]:
     for nearby in PROBE_LOCAL:
      theta=angle+nearby
      poses.append(dict(position_habitat=[-(xy[1]+origin['origin_y']),floor+.2,-(xy[0]+origin['origin_x'])],
       rotation_xyzw_habitat=[0,math.sin(theta/2),0,math.cos(theta/2)]))
 path=Path(output)/'poses.json';path.parent.mkdir(parents=True,exist_ok=True);atomic_json(path,poses)
 worker(['--mode','probe','--scene',str(scene),'--scene-dataset',str(dataset),'--poses',str(path)],output)
 values=json.load(open(Path(output)/'probe-depths.json'));accepted=[]
 for i,c in enumerate(candidates):
  size=5*len(PROBE_ANGLES)*2*3;depths=np.asarray(values[i*size:(i+1)*size]).reshape(5,len(PROBE_ANGLES),2,3)
  measured=classify_width_probe(depths,c['heading'])
  if measured is None:continue
  shift=PROBE_OFFSETS[measured['section_index']]
  c=dict(c,center=(np.asarray(c['center'])+shift*np.array([math.cos(c['heading']),math.sin(c['heading'])])).tolist(),
    depth_samples_m=depths.tolist(),**measured)
  accepted.append(c)
 return accepted


def screen_house(scene,dataset,out,attempts=96):
 out=Path(out);out.mkdir(parents=True,exist_ok=True)
 worker(['--mode','survey','--scene',str(scene),'--scene-dataset',str(dataset),'--height','.2','--resolution','.05'],out/'survey')
 survey=json.load(open(out/'survey/survey.json'));all_candidates=[]
 for index,level in enumerate(survey['floors'][:2]):
  floor=level['floor_y'];folder=out/f'floor-{index}'
  if not (folder/'scene.json').exists():
   cmd=[str(ROOT/'.venv/bin/python'),'-m','cofl.generation.matterport_scene','--scene',str(scene),
    '--scene-dataset',str(dataset),'--floor-y',str(floor),'--height','.2','--resolution','.05',
    '--habitat-python',str(HAB),'--output',str(folder)]
   r=subprocess.run(cmd,capture_output=True,text=True,timeout=240)
   if r.returncode:
    (out/f'floor-{index}-failure.txt').write_text(r.stdout+r.stderr);continue
  config=yaml.safe_load((folder/'studio.yaml').read_text());config.update(cofm_field_resolution_m=.05,
    cofm_point_clearance_m=.02,cofm_output=str(folder/'sampling'))
  (folder/'studio.yaml').write_text(yaml.safe_dump(config));service=CofMService(load_config(folder/'studio.yaml'))
  try:graph=service._graph('mp3d-floor')
  except ValueError as e:(folder/'screen-failure.txt').write_text(str(e));continue
  free=graph.states[graph.free];rng=np.random.default_rng(42);candidates=[];seen=set()
  for attempt in range(attempts):
   start,goal=free[rng.integers(len(free),size=2)]
   if not 1.5<np.linalg.norm(start-goal)<7:continue
   try:t=service.teacher(MTaskRequest(scene_id='mp3d-floor',start=start.tolist(),goal=goal.tolist(),min_narrow_length_m=.05))
   except ValueError:continue
   path=np.asarray(t.path);widths=t.narrow.get('widths_m',[])
   if len(path)<8:
    shutil.rmtree(service.output/t.artifact_id);continue
   possible=[i for i,w in enumerate(widths) if w is not None and .55<=w<=1.2 and 3<=i<len(path)-3]
   for i in sorted(possible,key=lambda j:abs(widths[j]-.75)):
    cell=tuple(np.rint(path[i]/.5).astype(int))
    if cell in seen:continue
    d=path[min(i+2,len(path)-1)]-path[max(0,i-2)]
    if np.linalg.norm(d)<.01:continue
    seen.add(cell);candidates.append(dict(center=path[i].tolist(),heading=float(np.arctan2(d[1],d[0])),
      path=path.tolist(),path_index=i,raster_width_m=widths[i],floor_index=index,floor_y=floor,
      coarse_manifest=str(folder/'scene.json')))
    break
   shutil.rmtree(service.output/t.artifact_id)
   if len(candidates)>=12:break
  if candidates:
   m=json.load(open(folder/'raster.json'))
   accepted=probe(scene,dataset,floor,m,candidates,folder/'probes');all_candidates.extend(accepted)
  if len(all_candidates)>=4:break
 result=dict(scene_id=scene.stem,source_scene=str(scene),candidates=all_candidates,
  primary=sum(c['width_bucket']=='65-85cm' for c in all_candidates),
  secondary=sum(c['width_bucket']=='85-110cm' for c in all_candidates),
  qualified=len(all_candidates)>=2,checked_at_utc=datetime.now(timezone.utc).isoformat())
 atomic_json(out/'screen.json',result);return result


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True);p.add_argument('--target',type=int,default=20)
 a=p.parse_args();root=a.root.resolve();assets=root/'assets';dataset=assets/'mp3d.scene_dataset_config.json'
 if not dataset.exists():shutil.copy2(ROOT/'artifacts/cof-m/mp3d-example-assets/mp3d.scene_dataset_config.json',dataset)
 done=set();results=[]
 for f in (root/'screening').glob('*/screen.json'):
  r=json.load(open(f));done.add(r['scene_id']);results.append(r)
 deadline=datetime.fromisoformat('2026-11-25T09:00:00+09:00').timestamp()
 while time.time()<deadline and sum(r['qualified'] for r in results)<a.target:
  ready=[f for f in assets.glob('*/*.glb') if f.stem not in done and f.with_suffix('.house').exists()]
  if not ready:
   status=json.load(open(assets/'status.json')) if (assets/'status.json').exists() else {}
   if status.get('stage')=='completed':break
   time.sleep(10);continue
  for scene in ready:
   print('Screening',scene.stem,flush=True)
   try:r=screen_house(scene,dataset,root/'screening'/scene.stem)
   except Exception as e:r=dict(scene_id=scene.stem,qualified=False,error=repr(e))
   results.append(r);done.add(scene.stem)
   atomic_json(root/'screening-status.json',dict(stage='screening',checked=len(results),qualified=sum(x['qualified'] for x in results),houses=results))
   print(json.dumps({k:v for k,v in r.items() if k!='candidates'}),flush=True)
   if sum(x['qualified'] for x in results)>=a.target:break
 atomic_json(root/'screening-status.json',dict(stage='screened',checked=len(results),qualified=sum(x['qualified'] for x in results),houses=results))


if __name__=='__main__':main()
