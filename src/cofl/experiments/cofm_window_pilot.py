"""Bounded matched-budget learning-curve pilot, independent of a long-run deadline."""
import argparse
import fcntl
import hashlib
import json
from pathlib import Path
import subprocess
import sys

from cofl.experiments.cofm_long_train import atomic_json
from cofl.experiments.cofm_window_research import capacity,live_experiment_children,round_checkpoint,log_validation,independent_child_environment
from cofl.experiments.cofm_window_evaluate import window_guard


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True);p.add_argument('--steps',type=int,default=600)
    p.add_argument('--max-seconds',type=float,default=240)
    a=p.parse_args()
    if not 1<=a.steps<=1200 or not 0<a.max_seconds<=300:
        raise ValueError('This independent pilot is bounded to <=1200 updates and <=300 training seconds per arm')
    root=a.root.absolute();repo=Path(__file__).resolve().parents[3]
    dataset=root.parent/'multiscene-20261124/frozen-dataset';initial=root.parent/'multiscene-20261124/selected-policy.pt'
    alive=live_experiment_children(root)
    if alive:raise RuntimeError('An existing experiment is live: '+json.dumps(alive))
    folder=root/f'pilot-step{a.steps}';folder.mkdir(parents=True,exist_ok=True)
    lock=(folder/'pilot.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    plan=dict(steps_per_arm=a.steps,frame_encodes_per_arm=a.steps*10,max_training_seconds_per_arm=a.max_seconds,
              windows=[2,5],frame_batch=10,queries=512,temporal_weight=2.,seed=17,
              initial=str(initial),initial_sha256=hashlib.sha256(initial.read_bytes()).hexdigest(),
              manifest_sha256=hashlib.sha256((dataset/'dataset.json').read_bytes()).hexdigest(),
              scope='Bounded learning-curve pilot only; no final test or final model selection; fixed settings identical to step60 pilot')
    path=folder/'plan.json'
    if path.exists() and json.loads(path.read_text())!=plan:raise ValueError('Pilot plan mismatch')
    atomic_json(path,plan)
    py=str(Path(sys.executable).absolute())
    def call(module,args):
        usage=capacity(repo);atomic_json(folder/'capacity-latest.json',usage)
        if usage['bytes']>=48_000_000_000:raise RuntimeError('Storage headroom exhausted')
        subprocess.run([py,'-u','-m',module,*map(str,args)],check=True,env=independent_child_environment())
    baseline=json.loads((root/'coverage-baseline/evaluation.json').read_text());results={}
    for length in (2,5):
        arm=folder/f'train-{length}';state_path=arm/'resume.pt';done=0
        if state_path.exists():
            import torch
            done=torch.load(state_path,map_location='cpu',weights_only=True)['step']
        if done<a.steps:
            call('cofl.experiments.cofm_window_train',['--dataset',dataset,'--initial',initial,'--output',arm,
                '--window-length',length,'--steps',a.steps,'--max-seconds',a.max_seconds]+(['--resume'] if state_path.exists() else []))
        checkpoint,status=round_checkpoint(arm,initial,a.steps)
        evaluation=folder/f'validation-{length}'
        call('cofl.experiments.cofm_window_evaluate',['--dataset',dataset,'--checkpoint',checkpoint,
             '--output',evaluation,'--split','validation'])
        value=json.loads((evaluation/'evaluation.json').read_text());log_validation(arm,value,baseline,a.steps)
        results[str(length)]=dict(metrics=value,status=status,guards_pass=window_guard(value,baseline))
        atomic_json(folder/'progress.json',dict(completed_arms=list(results),plan=plan))
    if results['2']['status']['frame_encodes']!=results['5']['status']['frame_encodes']:
        raise RuntimeError('Cannot compare unequal frame budgets')
    atomic_json(folder/'comparison.json',dict(plan=plan,arms=results,baseline=baseline,
        capacity=capacity(repo),test_accessed=False,formal_training_started=False))


if __name__=='__main__':main()
