"""Visible-terminal coordinator: matched training, guarded validation, fixed final tests."""
import argparse
from datetime import datetime, timezone
import fcntl
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from cofl.experiments.cofm_long_train import atomic_json,atomic_torch
from cofl.experiments.cofm_window_evaluate import multiframe_score, window_guard
from cofl.training.cofm_tracking import CofMTracker


def capacity(root):
    """Conservative upper bound includes entire Python/Habitat environments."""
    paths=[root/'artifacts/cof-m',root/'.venv',root/'.habitat',root/'src',root/'docs',root/'reproduce']
    values={}
    for path in paths:
        if path.exists():values[str(path)]=int(subprocess.check_output(['du','-sb',str(path)],text=True).split()[0])
    return dict(bytes=sum(values.values()),limit_bytes=50_000_000_000,components=values,
                scope='All CoF-M artifacts plus entire venv/Habitat environments, source, docs and tests; conservative apparent bytes')


def independent_child_environment():
    # W&B publishes its service socket in this env variable. A trainer inheriting
    # its coordinator's socket dies if that coordinator/service exits.
    result=dict(os.environ);result.pop('WANDB_SERVICE',None)
    return result


def live_experiment_children(output,proc_root=Path('/proc')):
    """Inspect actual processes, including an orphan surviving its coordinator."""
    result=[];output=output.resolve()
    for entry in proc_root.iterdir():
        if not entry.name.isdigit() or int(entry.name)==os.getpid():continue
        try:
            args=(entry/'cmdline').read_bytes().decode().strip('\0').split('\0')
            module=args[args.index('-m')+1] if '-m' in args else None
            if module not in ('cofl.experiments.cofm_window_train','cofl.experiments.cofm_window_evaluate'):continue
            destination=Path(args[args.index('--output')+1]).resolve()
            if destination.is_relative_to(output):result.append(dict(pid=int(entry.name),module=module,output=str(destination)))
        except (OSError,ValueError,IndexError,UnicodeDecodeError):continue
    return result


def round_checkpoint(arm,initial,target):
    """resume.pt owns progress even if killed before policy/status publication."""
    import torch
    state=torch.load(arm/'resume.pt',map_location='cpu',weights_only=True)
    if state['step']!=target:raise ValueError('Cannot evaluate a different optimizer-step checkpoint')
    path=arm/f'policy-checkpoint-step-{target:07d}.pt'
    if path.exists():
        saved=torch.load(path,map_location='cpu',weights_only=True)['state_dict']
        if saved.keys()!=state['state_dict'].keys() or any(not torch.equal(saved[k],v) for k,v in state['state_dict'].items()):
            raise ValueError('Immutable round checkpoint differs from resume state')
    else:
        policy_config=torch.load(initial,map_location='cpu',weights_only=True)['config']
        atomic_torch(path,dict(format='cofm_point_rgbd_v2',config=policy_config,state_dict=state['state_dict']))
    status_path=arm/'status.json';status=json.loads(status_path.read_text()) if status_path.exists() else {}
    status.update(status_recovered_from_checkpoint=status.get('step')!=state['step'],
        step=state['step'],frame_encodes=state['frames_seen'],windows_seen=state['windows_seen'],
        elapsed_s=state['elapsed_s'],authoritative_checkpoint=str(arm/'resume.pt'))
    status['wandb']=json.loads((arm/'wandb-run.json').read_text())
    return path,status


def choose(candidates,baseline):
    """Never silently select an untrained initialization as a new trained result."""
    qualified=[v for v in candidates if window_guard(v['metrics'],baseline)]
    pool=qualified or candidates
    if not pool:raise ValueError('No trained validation candidate')
    selected=min(pool,key=lambda v:multiframe_score(v['metrics']))
    return dict(selected,qualified=bool(qualified),
                improves_initial_validation=bool(qualified and multiframe_score(selected['metrics'])<multiframe_score(baseline)),
                role='trained candidate' if qualified else 'diagnostic only: failed fitting/coverage guards')


def preformal_candidates(output,request):
    """Retain the same pre-existing short checkpoint for BOTH study arms.

    A longer run must not discard an already better validation control. These
    measurements predate formal training and use exactly the same method config.
    """
    path=output/'pilot-step600/comparison.json'
    result={'2':[],'5':[]}
    if not path.exists():return result
    if path.stat().st_mtime>(output/'coordinator-request.json').stat().st_mtime:
        raise ValueError('Only a pilot completed before the formal study may enter this candidate pool')
    pilot=json.loads(path.read_text());plan=pilot['plan']
    if plan['manifest_sha256']!=request['dataset_sha256'] or plan['initial_sha256']!=request['initial_sha256']:
        raise ValueError('Prior pilot has a different dataset or initialization')
    if pilot['test_accessed']:raise ValueError('Pilot candidate must not depend on a test evaluation')
    for arm in ('2','5'):
        formal=output/f'train-{arm}/config.json';prior=output/f'pilot-step600/train-{arm}/config.json'
        if formal.exists() and json.loads(formal.read_text())!=json.loads(prior.read_text()):
            raise ValueError('Prior pilot and formal method configurations differ')
        item=pilot['arms'][arm];status=item['status'];metrics=item['metrics']
        if status['step']!=600 or status['frame_encodes']!=6000:raise ValueError('Prior pilot arms must have the same 600-step budget')
        if __import__('hashlib').sha256(Path(metrics['checkpoint_artifact']).read_bytes()).hexdigest()!=metrics['checkpoint_sha256']:
            raise ValueError('Prior pilot checkpoint checksum mismatch')
        result[arm].append(dict(step=600,frame_encodes=6000,checkpoint=metrics['checkpoint_artifact'],
            evaluation=str(output/f'pilot-step600/validation-{arm}/evaluation.json'),metrics=metrics,
            wandb=status['wandb'],training_status=status,origin='pre-existing matched 600-step pilot, completed before formal study'))
    return result


def log_validation(arm,metrics,baseline,step):
    """Append full-validation measurements to the same online training run."""
    config=json.loads((arm/'config.json').read_text())
    tracker=CofMTracker(arm,config,mode='online',project='CoF-M',entity='zicenxiong42-the-university-of-tokyo',resume=True)
    values={'validation/multiframe_score':multiframe_score(metrics),
            'validation/fit_guards_pass':int(window_guard(metrics,baseline)),
            'validation/teacher_field_rmse':metrics['heldout_field_rmse'],
            'validation/teacher_direction_deg':metrics['heldout_direction_error_deg']}
    for lag,item in metrics['lag_metrics'].items():
        for key in ['aligned_pair_angle_mean_deg','aligned_pair_angle_p95_deg','aligned_pair_rmse',
                    'pair_direction_coverage','common_world_point_coverage','frame_pair_coverage']:
            if item.get(key) is not None:values[f'validation/lag{lag}/{key}']=item[key]
        for house,group in item['by_house'].items():
            for key in ['aligned_pair_angle_mean_deg','aligned_pair_angle_p95_deg','aligned_pair_rmse']:
                if group.get(key) is not None:values[f'validation/house/{house}/lag{lag}/{key}']=group[key]
        for key,value in item['near_gap'].items():
            if isinstance(value,(float,int)):values[f'validation/near_gap/lag{lag}/{key}']=value
    for key,value in metrics['amplitude'].items():
        if isinstance(value,(float,int)):values['validation/'+key]=value
    try:tracker.log(values,step)
    finally:tracker.finish()


def run(a):
    end=datetime.fromisoformat(a.deadline)
    if end.tzinfo is None or end.timestamp()<=time.time():raise ValueError('A future timezone-aware deadline is required')
    if a.rounds<1 or a.round_steps<1 or a.patience<1 or a.reserve_seconds<0:raise ValueError('Invalid experiment bounds')
    root=Path(__file__).resolve().parents[3];out=a.output.absolute();out.mkdir(parents=True,exist_ok=True)
    lock=(out/'coordinator.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    alive=live_experiment_children(out)
    if alive:raise RuntimeError('Existing experiment child is still live; do not duplicate or stop it: '+json.dumps(alive))
    request=dict(dataset=str(a.dataset.absolute()),initial=str(a.initial.absolute()),deadline=a.deadline,
        rounds=a.rounds,round_steps=a.round_steps,patience=a.patience,reserve_seconds=a.reserve_seconds,
        dataset_sha256=__import__('hashlib').sha256((a.dataset/'dataset.json').read_bytes()).hexdigest(),
        initial_sha256=__import__('hashlib').sha256(a.initial.read_bytes()).hexdigest(),
        test_reference_reuse=str(a.test_reference_reuse.absolute()) if a.test_reference_reuse else None,
        protocol='2 vs 5, same initialization, frame batch 10, queries512, constant lambda2, fixed BN, validation-only selection')
    request_file=out/'coordinator-request.json'
    if request_file.exists():
        if json.loads(request_file.read_text())!=request:raise ValueError('Coordinator configuration mismatch')
    else:atomic_json(request_file,request)
    py=str(Path(sys.executable).absolute());state_file=out/'coordinator-state.json'
    state=json.loads(state_file.read_text()) if state_file.exists() else dict(completed_rounds=0,history=[],phase='created',pid=os.getpid())
    state['pid']=os.getpid()
    def save(phase,**kwargs):
        state.update(phase=phase,updated_at_utc=datetime.now(timezone.utc).isoformat(),**kwargs)
        atomic_json(state_file,state)
    def command(module,args):
        if time.time()>=end.timestamp():raise TimeoutError('Deadline reached: no new experiment started')
        usage=capacity(root);atomic_json(out/'capacity-latest.json',usage)
        if usage['bytes']>48_000_000_000:raise RuntimeError('Less than 2GB headroom: preserve data and baselines; inspect only this run temporary predictions')
        cmd=[py,'-u','-m',module,*map(str,args)]
        print('EXEC '+subprocess.list2cmdline(cmd),flush=True)
        child=subprocess.Popen(cmd,env=independent_child_environment())
        save('child_running',child_pid=child.pid,command=cmd)
        code=child.wait()
        save('child_exited',child_pid=None,exit_code=code)
        if code:raise RuntimeError(f'Child exited with {code}: {module}')
    def evaluation(checkpoint,folder,split='validation',reuse=None,planning=False):
        args=['--dataset',a.dataset,'--output',folder,'--split',split]
        args+=['--reuse',reuse] if reuse else ['--checkpoint',checkpoint]
        if planning:args+=['--planning']
        command('cofl.experiments.cofm_window_evaluate',args)
        return json.loads((folder/'evaluation.json').read_text())
    baseline_folder=out/'baseline-validation'
    baseline=evaluation(a.initial,baseline_folder,reuse=a.baseline_reuse) if not (baseline_folder/'complete.json').exists() else json.loads((baseline_folder/'evaluation.json').read_text())
    if baseline['checkpoint_sha256']!=__import__('hashlib').sha256(a.initial.read_bytes()).hexdigest():raise ValueError('Baseline initial model mismatch')
    priors=preformal_candidates(out,request)
    state['prior_candidates']=priors
    atomic_json(out/'prior-validation-candidates.json',dict(candidates=priors,
        rule='Same preformal step600 candidate admitted in BOTH arms; original validation score/guards unchanged; no test-based selection'))
    try:
        pending_rounds=range(state['completed_rounds']+1,a.rounds+1) if not (out/'final-selection.json').exists() else []
        for r in pending_rounds:
            # Reserve validation/test/report time; never start long training without an explicit bound.
            if time.time()>=end.timestamp()-a.reserve_seconds:break
            results={}
            for length in (2,5):
                arm=out/f'train-{length}';target=r*a.round_steps
                # resume.pt is authoritative if an interruption occurred between checkpoint and status writes.
                if (arm/'resume.pt').exists():
                    import torch
                    done=torch.load(arm/'resume.pt',map_location='cpu',weights_only=True)['step']
                else:done=0
                if done<target:
                    seconds=end.timestamp()-a.reserve_seconds-time.time()
                    if seconds<=0:break
                    args=['--dataset',a.dataset,'--initial',a.initial,'--output',arm,'--window-length',length,
                          '--steps',target,'--max-seconds',seconds,'--deadline',a.deadline]
                    if (arm/'resume.pt').exists():args+=['--resume']
                    command('cofl.experiments.cofm_window_train',args)
                import torch
                checkpoint_state=torch.load(arm/'resume.pt',map_location='cpu',weights_only=True)
                if checkpoint_state['step']!=target:break
                checkpoint,status=round_checkpoint(arm,a.initial,target)
                folder=out/f'validation-{length}-step-{target:07d}'
                value=evaluation(checkpoint,folder)
                log_validation(arm,value,baseline,target)
                results[str(length)]=dict(step=target,frame_encodes=status['frame_encodes'],
                    checkpoint=str(folder/'evaluated-policy.pt'),evaluation=str(folder/'evaluation.json'),metrics=value,
                    wandb=status['wandb'],training_status=status)
            if len(results)!=2:
                save('incomplete_matched_round',incomplete_round=r)
                break
            if results['2']['frame_encodes']!=results['5']['frame_encodes']:raise RuntimeError('Frame budgets differ')
            state['history'].append(dict(round=r,arms=results));state['completed_rounds']=r
            selections={str(length):choose(priors[str(length)]+[h['arms'][str(length)] for h in state['history']],baseline) for length in (2,5)}
            current=selections['5'];best_score=multiframe_score(current['metrics'])
            prior=state.get('best_treatment_score')
            stagnant=state.get('stagnant_rounds',0)+1 if prior is not None and best_score>=prior-1e-6 else 0
            save('round_validated',selections=selections,best_treatment_score=best_score,stagnant_rounds=stagnant)
            if stagnant>=a.patience:break
        if not state['history']:
            save('awaiting_training_time',reason='No complete matched round; no test or improvement claim');return
        selected=state['selections']
        # Immutable selection is saved before accessing the previously used test set.
        final=dict(selected=selected,selection_split='validation',test_previously_used=True,
                   preformal_common_candidate_pool=str(out/'prior-validation-candidates.json'),
                   initial_baseline=str(baseline_folder/'evaluation.json'),configuration_frozen_at_utc=datetime.now(timezone.utc).isoformat())
        selection_file=out/'final-selection.json'
        if selection_file.exists():
            if json.loads(selection_file.read_text())['selected']!=selected:raise ValueError('Final selection already frozen')
        else:atomic_json(selection_file,final)
        tests={}
        if time.time()<end.timestamp():
            tests['initial']=evaluation(a.initial,out/'test-initial',split='test',reuse=a.test_reference_reuse,planning=True)
        for length in (2,5):
            if time.time()>=end.timestamp():break
            tests[str(length)]=evaluation(Path(selected[str(length)]['checkpoint']),out/f'test-{length}',split='test',planning=True)
        comparison=dict(selection=str(selection_file),matched_history=state['history'],test_results=tests,
            capacity=capacity(root),scope='Recorded COG and ideal span feedback offline replay; no real flight; raw predictions without memory averaging',
            completed=all(key in tests for key in ('initial','2','5')),deadline=a.deadline)
        atomic_json(out/'comparison.json',comparison)
        save('experiments_complete' if comparison['completed'] else 'deadline_partial',report=str(out/'comparison.json'))
    except TimeoutError:
        save('deadline_partial',reason='Deadline reached; no new experiments started')
    except BaseException as exc:
        save('failed',reason=repr(exc));raise


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--dataset',type=Path,required=True);p.add_argument('--initial',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--deadline',required=True)
    p.add_argument('--baseline-reuse',type=Path);p.add_argument('--round-steps',type=int,default=600)
    p.add_argument('--test-reference-reuse',type=Path)
    p.add_argument('--rounds',type=int,default=6);p.add_argument('--patience',type=int,default=2)
    p.add_argument('--reserve-seconds',type=float,default=1800)
    run(p.parse_args())


if __name__=='__main__':main()
