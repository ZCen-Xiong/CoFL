"""Quota-bounded MP3D route expansion followed by eight hours of A1 training."""
import argparse
from datetime import datetime,timedelta,timezone
from zoneinfo import ZoneInfo
import json,os,shutil,subprocess,sys,time
from pathlib import Path
import numpy as np
from cofl.app.config import load_config
from cofl.app.cofm import CofMService,MTaskRequest
from cofl.experiments.cofm_temporal import collect
from cofl.experiments.cofm_long_train import atomic_json


def size(folder):
 total=0
 for p in folder.rglob('*'):
  try:
   if p.is_file():total+=p.stat().st_size
  except FileNotFoundError:pass  # Atomic checkpoint replacement can race a quota scan.
 return total


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
 p.add_argument('--routes',type=int,default=256);p.add_argument('--hours',type=float,default=8.)
 p.add_argument('--pilot-only',action='store_true');a=p.parse_args()
 out=a.output.resolve()
 if out.exists() and any(out.iterdir()):raise FileExistsError('Use a new empty output')
 out.mkdir(parents=True,exist_ok=True);dataset=out/'dataset';dataset.mkdir()
 config_path=Path('artifacts/cof-m/matterport-point-020/studio.yaml').resolve()
 cfg=load_config(config_path);cfg.cofm_output=out/'sampling-teachers';service=CofMService(cfg)
 graph=service._graph('mp3d-floor');free=graph.states[graph.free];rng=np.random.default_rng(20261124)
 manifest=dict(format='cofm_temporal_rgbd_v1',config=str(config_path),period_s=.2,speed_m_s=.25,
  teacher='fixed world field; depth masks supervision only',camera_height_m=.2,
  frame_relation='same world_index across adjacent frames',routes=[],source_scenes=['17DRP5sb8fy'],
  split='held-out routes with goal 0.5m spatial-cell hashing; no cross-scene generalization claim',
  max_bytes=100000000000,data_budget_bytes=40000000000)
 used_goals=set();used_tasks=set();attempts=0
 def status(stage,**extra):
  atomic_json(out/'pipeline-status.json',dict(stage=stage,pid=os.getpid(),routes=len(manifest['routes']),
   frames=sum(r['frames'] for r in manifest['routes']),bytes=size(out),updated_at_utc=datetime.now(timezone.utc).isoformat(),**extra))
 try:
  status('collecting')
  while len(manifest['routes'])<a.routes and attempts<max(1000,a.routes*30):
   attempts+=1
   from cofl.experiments.cofm_storage import measure_storage
   if measure_storage(Path.cwd())['bytes']+512000000>98_000_000_000:break
   start,goal=free[rng.integers(len(free),size=2)]
   distance=np.linalg.norm(start-goal)
   if not 1.5<=distance<=7.:continue
   key=tuple(np.rint(np.r_[start,goal]/.25).astype(int))
   if key in used_tasks:continue
   goal_key=tuple(np.floor(goal/.5).astype(int));split='validation' if (goal_key[0]*73856093+goal_key[1]*19349663)%5==0 else 'train'
   task=dict(scene_id='mp3d-floor',start=start.tolist(),goal=goal.tolist())
   try:
    t=service.teacher(MTaskRequest(**task))
    narrow=t.narrow['accepted']
    length=float(np.linalg.norm(np.diff(np.asarray(t.path),axis=0),axis=1).sum()) if t.reachable else 0
    shutil.rmtree(cfg.cofm_output/t.artifact_id)
    # Mostly bottleneck routes; keep some open paths rather than train only positives.
    if not 1.5<=length<=14 or (not narrow and rng.random()>.2):continue
   except ValueError:continue
   used_tasks.add(key);n=len(manifest['routes']);pack=dataset/f'pack-{n:04d}'
   task['label']='narrow-path sample' if narrow else 'open-context sample'
   tasks=out/'current-task.json';atomic_json(tasks,[task]);begin=time.monotonic()
   try:
    m=collect(config_path,tasks,pack,max_frames=32,max_label_queries=8192)
   except (ValueError,RuntimeError) as exc:
    with (out/'rejections.jsonl').open('a') as f:f.write(json.dumps(dict(task=task,error=str(exc)))+'\n')
    if pack.exists():shutil.rmtree(pack)
    continue
   route=m['routes'][0];route['directory']=str(Path(pack.name)/route['directory']);route['teacher']=str(Path(pack.name)/route['teacher'])
   route.update(split=split,goal_spatial_group=list(map(int,goal_key)));manifest['routes'].append(route)
   atomic_json(dataset/'dataset.json',manifest)
   status('collecting',last_route_seconds=time.monotonic()-begin,train_routes=sum(r['split']=='train' for r in manifest['routes']),
          validation_routes=sum(r['split']=='validation' for r in manifest['routes']))
   print(json.dumps(dict(routes=n+1,frames=sum(r['frames'] for r in manifest['routes']),bytes=size(out),split=split)),flush=True)
   if a.pilot_only and n>=1:status('pilot_completed');return
  if len(manifest['routes'])<16 or len({r['split'] for r in manifest['routes']})<2:
   raise RuntimeError('Insufficient diverse routes/splits; training was not started')
  train=out/'train';command=[sys.executable,'-u','-m','cofl.experiments.cofm_long_train','--dataset',str(dataset),
   '--initial',str(Path('artifacts/cof-m/temporal-a-12h-20261123/run/policy.pt').resolve()),
   '--output',str(train),'--epochs','100000','--hours',str(a.hours),'--validate-every','1']
  with (out/'training.log').open('a') as log:
   child=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL)
   status('training',training_pid=child.pid,command=command,
    approximate_finish_jst=(datetime.now(timezone.utc)+timedelta(hours=a.hours)).astimezone(ZoneInfo('Asia/Tokyo')).isoformat())
   while child.poll() is None:
    if measure_storage(Path.cwd())['bytes']>99_000_000_000:
     child.terminate();raise RuntimeError('99GB guard reached; training terminated with space for final checkpoints')
    time.sleep(30)
   if child.returncode:raise RuntimeError(f'Training failed: exit {child.returncode}; inspect training.log')
  status('completed')
 except BaseException as exc:status('failed',error=repr(exc));raise


if __name__=='__main__':main()
