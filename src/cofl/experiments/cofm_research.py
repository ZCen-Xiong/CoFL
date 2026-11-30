"""Visible-terminal research continuation with frozen data and a hard JST deadline."""
import argparse,fcntl,json,os,shutil,signal,subprocess,threading,time,hashlib
from datetime import datetime,timezone
from pathlib import Path
from cofl.experiments.cofm_long_train import atomic_json
from cofl.experiments.cofm_multiscene_evaluate import freeze
from cofl.training.cofm_checkpoint_selection import world_consistency_score,world_consistency_guard

ROOT=Path(__file__).resolve().parents[3]
PYTHON=str(ROOT/'.venv/bin/python')
FINAL=datetime.fromisoformat('2026-11-25T09:00:00+09:00').timestamp()
TRAIN_END=datetime.fromisoformat('2026-11-25T08:25:00+09:00').timestamp()


def process_table():
 result={}
 for path in Path('/proc').iterdir():
  if not path.name.isdigit():continue
  try:
   command=(path/'cmdline').read_bytes().decode().strip('\0').split('\0')
   parent=int((path/'status').read_text().split('PPid:')[1].split()[0])
   result[int(path.name)]=(parent,command)
  except (OSError,ValueError,IndexError,UnicodeError):pass
 return result


def stop_tree(pid,force=False):
 table=process_table();descendants={pid}
 while True:
  expanded=descendants|{p for p,(parent,_) in table.items() if parent in descendants}
  if expanded==descendants:break
  descendants=expanded
 for p in descendants:
  try:os.kill(p,signal.SIGKILL if force else signal.SIGTERM)
  except ProcessLookupError:pass


class Research:
 def __init__(self,root):
  self.root=root.resolve();self.lock=(root/'research.lock').open('a');fcntl.flock(self.lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
  self.stopping=False;self.child=None
  signal.signal(signal.SIGTERM,self.stop);signal.signal(signal.SIGINT,self.stop)
 def stop(self,*_):
  self.stopping=True
  if self.child and self.child.poll() is None:self.child.send_signal(signal.SIGTERM)
 def event(self,stage,**details):
  value=dict(stage=stage,at_utc=datetime.now(timezone.utc).isoformat(),goal_complete=False,**details)
  atomic_json(self.root/'research-status.json',value)
  with (self.root/'research-events.jsonl').open('a') as f:f.write(json.dumps(value)+'\n')
  print(json.dumps(value),flush=True)
 def execute(self,name,module,arguments,deadline=FINAL):
  marker=self.root/(name+'-success.json')
  if marker.exists():return
  if self.stopping or time.time()>=deadline:raise RuntimeError('Research stopped or deadline reached before '+name)
  command=[PYTHON,'-u','-m',module,*map(str,arguments)];self.event(name,command=command)
  log=(self.root/(name+'-console.log')).open('a')
  self.child=subprocess.Popen(command,cwd=ROOT,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1)
  atomic_json(self.root/'research-child.json',dict(pid=self.child.pid,name=name,command=command))
  def stream():
   for line in self.child.stdout:log.write(line);log.flush();print(line,end='',flush=True)
  thread=threading.Thread(target=stream);thread.start();signaled=None
  while self.child.poll() is None:
   if (self.stopping or time.time()>=deadline) and signaled is None:
    self.child.send_signal(signal.SIGTERM);signaled=time.time()
   if signaled and time.time()-signaled>180:stop_tree(self.child.pid,force=True)
   time.sleep(1)
  thread.join();log.close();code=self.child.returncode;self.child=None
  if code:raise RuntimeError(f'{name} exited with code {code}; inspect its console log')
  if self.stopping:raise RuntimeError('User or deadline stop saved')
  atomic_json(marker,dict(completed_at_utc=datetime.now(timezone.utc).isoformat(),command=command))
 def evaluate(self,name,checkpoint,split,planning=True):
  output=self.root/name
  args=['--dataset',self.root/'frozen-dataset','--checkpoint',checkpoint,'--output',output,'--split',split]
  if not planning:args+=['--no-planning']
  self.execute(name,'cofl.experiments.cofm_multiscene_evaluate',args)
  return json.loads((output/'evaluation.json').read_text())
 def run(self):
  # A pilot was collected, benchmarked online and evaluated before entering here.
  pilot=self.root/'pilot-benchmark/benchmark.json'
  if not pilot.exists() or not (self.root/'pilot-evaluation-short/evaluation.json').exists():raise RuntimeError('Pilot gate incomplete')
  correction=self.root/'pilot-correction-gate.json'
  if not correction.exists() or not json.loads(correction.read_text())['passed']:raise RuntimeError('Corrected width pilot gate incomplete')
  self.execute('expanded-collection','cofl.experiments.cofm_multiscene_collect',[
   '--root',self.root,'--routes-per-house','32','--deadline','2026-11-25T00:30:00+09:00'],
   datetime.fromisoformat('2026-11-25T00:35:00+09:00').timestamp())
  self.execute('dataset-audit','cofl.experiments.cofm_multiscene_audit',['--root',self.root])
  report=json.loads((self.root/'dataset-audit.json').read_text())
  if not all(report['split_houses'][s] for s in ['train','validation','test']):raise RuntimeError('Need distinct houses in each split')
  if not (self.root/'frozen-dataset/dataset.json').exists():freeze(self.root/'dataset',self.root/'frozen-dataset')
  initial=ROOT/'artifacts/cof-m/scale-a-20261124/experiment/train/policy.pt'
  baseline=self.evaluate('validation-baseline',initial,'validation',planning=False)
  self.execute('expanded-benchmark','cofl.experiments.cofm_long_train',[
   '--dataset',self.root/'frozen-dataset','--initial',initial,'--output',self.root/'expanded-benchmark',
   '--epochs','1','--hours','1','--benchmark','--wandb-mode','online',
   '--wandb-entity','zicenxiong42-the-university-of-tokyo','--deadline','2026-11-25T01:00:00+09:00'])
  benchmark=json.loads((self.root/'expanded-benchmark/benchmark.json').read_text())
  selected=self.root/'selected-policy.pt'
  if not selected.exists():shutil.copy2(initial,selected)
  selection_file=self.root/'selection.json'
  rule='minimize equal-house mean(angle mean + angle P95); pooled vector RMSE <=1.1x baseline and teacher-field RMSE <=1.25x baseline'
  selection=json.loads(selection_file.read_text()) if selection_file.exists() else dict(source=str(initial),validation=baseline,rule=rule)
  score=world_consistency_score
  # Calibration is a real trained candidate, not merely a timing side effect.
  for name in ['validation-after-one-epoch',*[f'validation-round-{i}' for i in range(1,5)],*[f'validation-world-round-{i}' for i in range(1,5)]]:
   candidate_file=self.root/name/'evaluation.json'
   if not candidate_file.exists():continue
   value=json.loads(candidate_file.read_text())
   if value['dataset_manifest_sha256']!=baseline['dataset_manifest_sha256'] or value['frames']!=baseline['frames'] or value['evaluation_split']!='validation':
    raise RuntimeError('Candidate evaluation scope mismatch: '+name)
   artifact=Path(value['checkpoint_artifact'])
   if hashlib.sha256(artifact.read_bytes()).hexdigest()!=value['checkpoint_sha256']:raise RuntimeError('Candidate checkpoint changed: '+name)
   guard=world_consistency_guard(value,baseline)
   if guard and score(value)<score(selection['validation']):
    shutil.copy2(artifact,selected);selection=dict(source=str(artifact),candidate_origin=name,validation=value,rule=rule)
    atomic_json(selection_file,selection);self.event('candidate-pool-update',candidate=name,selected_sha256=value['checkpoint_sha256'])
  train=self.root/'multihouse-train';stagnant=0
  for round_id,total_hours in enumerate([2.,4.,6.,8.],1):
   assessment=self.root/('round-assessment-'+str(round_id)+'.json')
   if assessment.exists():
    previous_assessment=json.loads(assessment.read_text());stagnant=previous_assessment['stagnant'];continue
   if time.time()>=TRAIN_END or self.stopping:break
   previous=json.loads((train/'status.json').read_text())['elapsed_s']/3600 if (train/'status.json').exists() else 0.
   budget=min(total_hours,previous+max(0,(TRAIN_END-time.time())/3600))
   args=['--dataset',self.root/'frozen-dataset','--initial',initial,'--output',train,'--epochs','100000',
    '--hours',budget,'--validate-every','1','--wandb-mode','online',
    '--wandb-entity','zicenxiong42-the-university-of-tokyo','--deadline','2026-11-25T08:25:00+09:00']
   if (train/'resume.pt').exists():args+=['--resume']
   self.event('hypothesis',round=round_id,hypothesis='Broader house-disjoint RGB-D training with fixed-world paired supervision improves world-aligned overlap consistency',
    control='same frozen data evaluation of original single-house weights',epoch_seconds=benchmark['epoch_seconds_median'])
   self.execute('training-round-'+str(round_id),'cofl.experiments.cofm_long_train',args,TRAIN_END+180)
   result=self.evaluate('validation-round-'+str(round_id),train/'policy.pt','validation',planning=False)
   candidates={'composite_objective':result}
   if (train/'policy-world.pt').exists():
    candidates['sampled_world_consistency']=self.evaluate('validation-world-round-'+str(round_id),train/'policy-world.pt','validation',planning=False)
   passing=[v for v in candidates.values() if world_consistency_guard(v,baseline)]
   if passing:result=min(passing,key=score)
   guard=world_consistency_guard(result,baseline)
   improved=guard and score(result)<score(selection['validation'])
   if improved:
    artifact=Path(result['checkpoint_artifact'])
    if hashlib.sha256(artifact.read_bytes()).hexdigest()!=result['checkpoint_sha256']:raise RuntimeError('Candidate snapshot changed during evaluation')
    shutil.copy2(artifact,selected);selection=dict(source=str(artifact),round=round_id,validation=result,rule=rule)
    atomic_json(selection_file,selection);stagnant=0
   else:stagnant+=1
   atomic_json(assessment,dict(improved=improved,guard_passed=guard,stagnant=stagnant,validation=result,candidates=candidates))
   self.event('round-assessment',round=round_id,improved=improved,guard_passed=guard,validation=result,selected=selection['source'])
   if stagnant>=2:
    self.event('training-plateau',reason='Two long rounds failed to improve guarded world-consistency score; no further blind continuation')
    break
  if not selection_file.exists():atomic_json(selection_file,selection)
  final_validation=self.evaluate('validation-selected',selected,'validation',planning=True)
  initial_test=self.evaluate('test-baseline',initial,'test',planning=True)
  selected_test=self.evaluate('test-selected',selected,'test',planning=True)
  atomic_json(self.root/'results.json',dict(dataset=report,selection=selection,baseline_validation=baseline,
   selected_validation=final_validation,baseline_test=initial_test,selected_test=selected_test,
   target_houses_achieved=report['house_count']>=20,
   limitations=['Offline recorded camera trajectory, not flight closed loop','Two-endpoint/chord replay is not full AMB collision certification'],
   deadline='2026-11-25T09:00:00+09:00',research_agent_review_required=True))
  self.event('results-ready-for-review',results=str(self.root/'results.json'))


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True);a=p.parse_args();r=Research(a.root)
 try:r.run()
 except BaseException as e:
  r.event('interrupted-or-failed',error=repr(e),recovery='Inspect latest console; correct issue; rerun same visible command. Completed phases skip; training resumes.')
  raise


if __name__=='__main__':main()
