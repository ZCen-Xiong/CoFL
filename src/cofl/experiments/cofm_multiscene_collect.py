"""Fine local MP3D crops and immutable house-split RGB-D sequences."""
import argparse,hashlib,json,shutil,subprocess,time,signal
from datetime import datetime
from pathlib import Path
import numpy as np
import yaml
from cofl.app.config import load_config
from cofl.app.cofm import CofMService,MTaskRequest
from cofl.experiments.cofm_temporal import collect
from cofl.experiments.cofm_screen import ROOT,HAB,probe,PROBE_VERSION
from cofl.experiments.cofm_long_train import atomic_json


def studio_scene_id(scene,candidate_index):
 return f'mp3d-{scene.lower()}-gap-{candidate_index:02d}'


def house_split(scene):
 if scene=='17DRP5sb8fy':return 'train'  # Warm-start checkpoint has already seen this house.
 n=int(hashlib.sha256(('cofm-house-split-v1:'+scene).encode()).hexdigest()[:8],16)%20
 return 'train' if n<14 else 'validation' if n<17 else 'test'


def crop_and_collect(root,house,candidate_index,variant,manifest):
 scene=house['scene_id'];c=house['candidates'][candidate_index];path=np.array(c['path']);i=c['path_index']
 arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(path,axis=0),axis=1))]
 before=.7+.15*(variant%4);after=.7+.15*((variant//4)%4)
 a=int(np.argmin(abs(arc-(arc[i]-before))));b=int(np.argmin(abs(arc-(arc[i]+after))))
 if a>=i or b<=i or arc[b]-arc[a]<.8:raise ValueError('Insufficient approach/exit context')
 coarse=json.load(open(c['coarse_manifest']));m=coarse['raster']
 crop=root/'fine-scenes'/scene/f'gap-{candidate_index:02d}';scene_id=studio_scene_id(scene,candidate_index)
 if not (crop/'scene.json').exists():
  near=path[(arc>=arc[i]-1.4)&(arc<=arc[i]+1.4)]
  low=near.min(0)-.8;high=near.max(0)+.8
  bounds=[-(high[1]+m['origin_y']),-(low[1]+m['origin_y']),-(high[0]+m['origin_x']),-(low[0]+m['origin_x'])]
  command=[str(ROOT/'.venv/bin/python'),'-m','cofl.generation.matterport_scene',
   '--scene',house['source_scene'],'--scene-dataset',str(root/'assets/mp3d.scene_dataset_config.json'),
   '--floor-y',str(c['floor_y']),'--height','.2','--resolution','.01','--crop-habitat',*map(str,bounds),
   '--habitat-python',str(HAB),'--navmesh-cache',str(root/'navmesh-cache'/f'{scene}-01.navmesh'),'--output',str(crop)]
  result=subprocess.run(command,capture_output=True,text=True,timeout=240)
  if result.returncode:raise RuntimeError(f'Fine import failed: {result.stdout[-200:]} {result.stderr[-200:]}')
 fine=json.load(open(crop/'scene.json'));fm=fine['raster']
 offset=np.array([m['origin_x']-fm['origin_x'],m['origin_y']-fm['origin_y']])
 target=np.asarray(c['center'])+offset
 start=np.rint((path[a]+offset)/.025)*.025;goal=np.rint((path[b]+offset)/.025)*.025
 catalog_path=root/'studio.yaml'
 catalog=yaml.safe_load(catalog_path.read_text()) if catalog_path.exists() else dict(device='cpu',
   cofm_habitat_python=str(HAB),cofm_point_clearance_m=.02,cofm_field_resolution_m=.025,scenes={})
 catalog['scenes'][scene_id]=dict(path=str(crop/'scene.json'),domain_id='cofm',label=scene+' real MP3D gap')
 catalog_path.write_text(yaml.safe_dump(catalog,sort_keys=False))
 config=load_config(catalog_path);config.cofm_output=root/'fine-checks';service=CofMService(config)
 # Sampling endpoints may be adjusted by <=5cm to align with the fine free-space lattice.
 def endpoint(p):
  for delta in sorted((np.array([dx,dy])*.025 for dx in range(-2,3) for dy in range(-2,3)),key=np.linalg.norm):
   point=p+delta
   if service.validate(scene_id,point).valid:return point
  raise ValueError('Fine endpoint not free')
 start,goal=endpoint(start),endpoint(goal)
 task=dict(scene_id=scene_id,start=start.tolist(),goal=goal.tolist(),label=c['width_bucket']+' actual-depth-verified')
 checked=service.teacher(MTaskRequest(**{k:v for k,v in task.items() if k!='label'}))
 distance=float(np.linalg.norm(np.asarray(checked.path)-target,axis=1).min()) if checked.reachable else 1e6
 fine_path=np.asarray(checked.path)
 shutil.rmtree(config.cofm_output/checked.artifact_id)
 if distance>.1:raise ValueError(f'Fine shortest path bypasses measured gap: {distance:.3f}m')
 nearest=int(np.argmin(np.linalg.norm(fine_path-target,axis=1)))
 delta=fine_path[min(nearest+2,len(fine_path)-1)]-fine_path[max(0,nearest-2)]
 heading=float(np.arctan2(delta[1],delta[0]))
 fine_candidate=dict(center=fine_path[nearest].tolist(),heading=heading)
 cache_key=hashlib.sha256(json.dumps(fine_candidate,sort_keys=True).encode()).hexdigest()[:16]
 probe_folder=crop/('path-probe-'+cache_key);cache=probe_folder/('verified-'+PROBE_VERSION+'.json')
 if cache.exists():verified=json.load(open(cache))
 else:
  verified=probe(Path(house['source_scene']),root/'assets/mp3d.scene_dataset_config.json',c['floor_y'],fm,[fine_candidate],probe_folder)
  atomic_json(cache,verified)
 if not verified:raise ValueError('Fine path actual mesh cross-section is not in requested width bands')
 actual=verified[0]
 task['label']=actual['width_bucket']+' '+PROBE_VERSION
 task['window_anchor_xy']=target.tolist()
 pack=root/'dataset'/f'pack-{scene}-{candidate_index:02d}-{variant:02d}';task_path=root/'active-task.json';atomic_json(task_path,[task])
 try:
  data=collect(catalog_path,task_path,pack,max_frames=32,max_label_queries=4096,yaw_phase=variant*.7)
 except Exception:
  if pack.exists():shutil.rmtree(pack)
  raise
 route=data['routes'][0]
 route['directory']=str(Path(pack.name)/route['directory']);route['teacher']=str(Path(pack.name)/route['teacher'])
 route.update(house_id=scene,split=house_split(scene),candidate_index=candidate_index,variant=variant,
  measured_width_m=actual['measured_width_m'],width_bucket=actual['width_bucket'],measurement=actual['measurement'],
  measurement_version=actual['measurement_version'],width_probe=str(cache),
  measured_gap_point_fine_xy=target.tolist(),fine_path_distance_to_gap_m=distance)
 # Check that the ACTUAL captured window, not only the full path, traverses the gap.
 poses=json.load(open(pack/'route-0000/poses.json'));captured=np.array([p['state_xy'] for p in poses])
 if np.linalg.norm(captured-target,axis=1).min()>.15:
  shutil.rmtree(pack);raise ValueError('Captured window misses verified gap')
 gap_frame=int(np.argmin(np.linalg.norm(captured-target,axis=1)))
 capture_arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(captured,axis=0),axis=1))]
 if capture_arc[gap_frame]<.25 or capture_arc[-1]-capture_arc[gap_frame]<.25:
  shutil.rmtree(pack);raise ValueError('Captured window lacks 25cm approach or exit')
 route.update(gap_frame=gap_frame,approach_m=float(capture_arc[gap_frame]),exit_m=float(capture_arc[-1]-capture_arc[gap_frame]))
 return route


def directory_bytes(root):
 total=0
 for p in root.rglob('*'):
  try:
   if p.is_file():total+=p.stat().st_size
  except FileNotFoundError:pass
 return total


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True)
 p.add_argument('--routes-per-house',type=int,default=2);p.add_argument('--pilot',action='store_true')
 p.add_argument('--deadline',default='2026-11-25T00:45:00+09:00',help='Stop starting collections at this ISO timestamp')
 a=p.parse_args()
 root=a.root.resolve();(root/'dataset').mkdir(exist_ok=True)
 mf=root/'dataset/dataset.json'
 manifest=json.load(open(mf)) if mf.exists() else dict(format='cofm_temporal_rgbd_v1',config=str(root/'studio.yaml'),
  teacher='fixed world teacher; real-gap depth probe; fine crop path verified',period_s=.2,camera_height_m=.2,
  split='immutable SHA256 house split; test excluded from training loader',routes=[])
 attempts_file=root/'collection-attempts.json'
 completed={tuple(x) for x in json.load(open(attempts_file))} if attempts_file.exists() else {(r['house_id'],r['candidate_index'],r['variant']) for r in manifest['routes']}
 successes={(r['house_id'],r['candidate_index'],r['variant']) for r in manifest['routes']}
 rejected={tuple(json.loads(line)['key']) for line in (root/'collection-rejections.jsonl').read_text().splitlines()} if (root/'collection-rejections.jsonl').exists() else set()
 pending=completed-successes-rejected
 for scene,ci,variant in pending:
  pack=root/'dataset'/f'pack-{scene}-{ci:02d}-{variant:02d}'
  if pack.exists():shutil.rmtree(pack)
  crop=root/'fine-scenes'/scene/f'gap-{ci:02d}'
  if crop.exists() and not (crop/'scene.json').exists():shutil.rmtree(crop)
 if pending:
  with (root/'recovery.jsonl').open('a') as f:f.write(json.dumps(dict(interrupted_attempts=sorted(pending),action='retry; removed incomplete own outputs'))+'\n')
  completed-=pending;atomic_json(attempts_file,sorted(completed))
 banned_file=root/'fine-rejected-houses.json';banned=set(json.load(open(banned_file))) if banned_file.exists() else set()
 deadline=datetime.fromisoformat(a.deadline).timestamp()
 stopping=[False]
 signal.signal(signal.SIGTERM,lambda *_:stopping.__setitem__(0,True))
 signal.signal(signal.SIGINT,lambda *_:stopping.__setitem__(0,True))
 counts={s:sum(any(r['house_id']==h and r['split']==s for r in manifest['routes']) for h in {r['house_id'] for r in manifest['routes']}) for s in ['train','validation','test']}
 while time.time()<deadline and not stopping[0]:
  houses=[]
  for f in (root/'screening').glob('*/screen.json'):
   h=json.load(open(f))
   if h['qualified'] and h['scene_id'] not in banned:houses.append(h)
  houses.sort(key=lambda h:(-h['primary'],-h['secondary'],h['scene_id']))
  groups={s:[] for s in ['train','validation','test']}
  selected_file=root/'selected-houses.json'
  selected=json.load(open(selected_file)) if selected_file.exists() else {}
  # Append immutable houses, never move a pilot-validation house into test.
  for h in houses:
   s=house_split(h['scene_id']);limit={'train':14,'validation':3,'test':3}[s]
   if h['scene_id'] not in selected and sum(x['split']==s for x in selected.values())<limit:
    selected[h['scene_id']]=dict(split=s,primary=h['primary'],secondary=h['secondary'])
  atomic_json(selected_file,selected)
  progress=False
  for h in houses:
   scene=h['scene_id']
   if scene not in selected:continue
   existing=sum(r['house_id']==scene for r in manifest['routes'])
   if existing>=a.routes_per_house:continue
   pass_quota=min(a.routes_per_house,existing+4)
   order=sorted(range(len(h['candidates'])),key=lambda i:(h['candidates'][i]['width_bucket']!='65-85cm',abs(h['candidates'][i]['measured_width_m']-.75)))
   for trial in range(len(order)*16):
    if time.time()>=deadline or stopping[0]:return
    ci=order[trial%len(order)];variant=trial//len(order);key=(scene,ci,variant)
    if key in completed:continue
    secondary=sum(r['house_id']==scene and r['width_bucket']=='85-110cm' for r in manifest['routes'])
    if h['candidates'][ci]['width_bucket']=='85-110cm' and secondary>=max(1,int(a.routes_per_house*.25)):continue
    completed.add(key);atomic_json(attempts_file,sorted(completed))
    from cofl.experiments.cofm_storage import measure_storage
    reserved=measure_storage(Path.cwd())['bytes']+max(0,7100000000-directory_bytes(root/'assets'))+1000000000
    if reserved>100000000000:
     atomic_json(root/'collection-stop.json',dict(reason='capacity reserve reached',reserved_bytes=reserved));return
    print('Collecting',key,house_split(scene),flush=True)
    try:route=crop_and_collect(root,h,ci,variant,manifest)
    except (ValueError,RuntimeError) as exc:
     with (root/'collection-rejections.jsonl').open('a') as f:f.write(json.dumps(dict(key=key,error=str(exc)))+'\n')
     continue
    manifest['routes'].append(route);atomic_json(mf,manifest);progress=True;existing+=1
    status=dict(stage='collecting',houses=len({r['house_id'] for r in manifest['routes']}),routes=len(manifest['routes']),
       frames=sum(r['frames'] for r in manifest['routes']),bytes=directory_bytes(root),selected=selected)
    atomic_json(root/'collection-status.json',status);print(json.dumps(status),flush=True)
    if existing>=pass_quota:break
   if existing==0 and all((scene,ci,v) in completed for ci in order for v in range(16)):
    banned.add(scene);selected.pop(scene,None);atomic_json(banned_file,sorted(banned));atomic_json(selected_file,selected)
   if a.pilot and any(r['split']=='train' for r in manifest['routes']) and any(r['split']=='validation' for r in manifest['routes']):return
  if len(selected)==20 and all(sum(r['house_id']==s for r in manifest['routes'])>=a.routes_per_house for s in selected):return
  if not progress:time.sleep(15)


if __name__=='__main__':main()
