"""Resumable, online-only, frame-budget-matched rolling-window training."""
import argparse
from copy import deepcopy
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import torch
from cofl.models.cofm import CofMPolicy
from cofl.training.cofm_temporal import SequenceData
from cofl.training.cofm_tracking import CofMTracker
from cofl.training.cofm_window import FieldLoss, WindowIndex, sample_window, freeze_batch_norm_statistics, backward_window_batch, deterministic_training_pooling
from cofl.experiments.cofm_long_train import atomic_json, atomic_torch, save_policy
from cofl.experiments.cofm_storage import require_headroom


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def source_identity():
    root=Path(__file__).resolve().parents[3]
    files=[Path(__file__),root/'src/cofl/training/cofm_window.py',
           root/'src/cofl/training/cofm_temporal.py',root/'src/cofl/models/cofm.py']
    return dict(commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=root,text=True).strip(),
                files={str(p.relative_to(root)):sha(p) for p in files})


def run(a):
    require_headroom(Path.cwd(),reserve_bytes=2_000_000_000)
    if a.resume and a.resume_from:raise ValueError('Choose an in-place resume or a checkpoint fork')
    if a.frame_batch%a.window_length:raise ValueError('Effective frame batch must be divisible by window length')
    if a.steps<1 or a.max_seconds<=0:raise ValueError('Explicit positive update and time bounds required')
    if a.max_seconds>600 and not a.deadline:raise ValueError('Long training requires an explicit timezone-aware deadline')
    deadline=datetime.fromisoformat(a.deadline) if a.deadline else None
    if deadline and deadline.tzinfo is None:raise ValueError('Deadline must include timezone')
    if deadline and deadline.timestamp()<=time.time():raise ValueError('Deadline has already passed')
    out=a.output.absolute();out.mkdir(parents=True,exist_ok=True)
    lock=(out/'run.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    if (out/'config.json').exists() and not a.resume:raise FileExistsError('Use a fresh output or --resume')
    config=dict(format='cofm_window_training_v2',dataset=str(a.dataset.absolute()),
        dataset_manifest_sha256=sha(a.dataset/'dataset.json'),initial=str(a.initial.absolute()),initial_sha256=sha(a.initial),
        window_length=a.window_length,stride=1,frame_batch=a.frame_batch,queries=a.queries,seed=a.seed,
        lr=a.lr,weight_decay=1e-4,temporal_weight=a.temporal_weight,gradient_clip=1.,
        field_loss=dict(mse=a.loss_mse,direction=a.loss_direction,magnitude=a.loss_magnitude,turn_weight=a.loss_turn_weight),
        batch_norm='fixed running statistics, trainable affine; identical in control and treatment',
        optimizer='new AdamW initially; exact state restored on resume',code=source_identity(),
        deterministic_algorithms=True,cublas_workspace_config=':4096:8',
        training_pooling='mathematically equivalent disjoint avg pooling for divisible adaptive pool stages; unchanged checkpoint keys',
        deployment='unchanged single-frame RGB-D + numeric goal + query; no history input')
    metadata=out/'resume-origin.json'
    if a.resume_from:
        if (out/'resume.pt').exists():raise FileExistsError('Fork must use a fresh output')
        config['source_checkpoint_sha256']=sha(a.resume_from)
    elif a.resume and metadata.exists():
        config['source_checkpoint_sha256']=json.loads(metadata.read_text())['sha256']
    if a.resume and json.loads((out/'config.json').read_text())!=config:
        raise ValueError('Immutable training configuration/source mismatch; preserve run and create a new experiment')
    os.environ['CUBLAS_WORKSPACE_CONFIG']=':4096:8'
    torch.use_deterministic_algorithms(True)
    torch.backends.cudnn.benchmark=False
    torch.set_num_threads(4);torch.manual_seed(a.seed)
    model=CofMPolicy.load(a.initial).to(a.device)
    deterministic_training_pooling(model)
    data=SequenceData(a.dataset,a.device,model.config.image_size)
    windows=WindowIndex(data,a.window_length).train
    if not windows:raise ValueError('No training windows')
    optimizer=torch.optim.AdamW(model.parameters(),lr=a.lr,weight_decay=1e-4)
    order_rng=np.random.default_rng(a.seed);query_rng=np.random.default_rng(a.seed+1)
    step=cursor=epoch=windows_seen=frames_seen=0;order=[];elapsed_before=0.;unique_frames=set()
    if a.resume or a.resume_from:
        state=torch.load(a.resume_from or out/'resume.pt',map_location='cpu',weights_only=True)
        if a.resume_from:
            source=state['config']; ignored={'code','initial','initial_sha256','source_checkpoint_sha256'}
            if (state['format']!='cofm_window_resume_v1' or state['scheduler'] is not None
                    or {k:v for k,v in source.items() if k not in ignored} != {k:v for k,v in config.items() if k not in ignored}):
                raise ValueError('Source checkpoint training or data configuration mismatch')
            for path,digest in source['code']['files'].items():
                if path!=str(Path(__file__).resolve().relative_to(Path(__file__).resolve().parents[3])) and config['code']['files'].get(path)!=digest:
                    raise ValueError(f'Source checkpoint code mismatch: {path}')
            if not all(torch.equal(value.cpu(),state['state_dict'][name]) for name,value in model.state_dict().items()):
                raise ValueError('Provide the policy snapshot paired with the source resume')
            if sorted(state['order'])!=list(range(len(windows))) or not 0<=state['cursor']<=len(windows):
                raise ValueError('Invalid source window sampler state')
            atomic_json(metadata,dict(path=str(a.resume_from.absolute()),sha256=config['source_checkpoint_sha256'],
                step=state['step'],cursor=state['cursor'],original_configuration=source))
        elif state['config']!=config:raise ValueError('Checkpoint identity mismatch')
        model.load_state_dict(state['state_dict']);optimizer.load_state_dict(state['optimizer'])
        order_rng.bit_generator.state=state['order_rng'];query_rng.bit_generator.state=state['query_rng']
        torch.set_rng_state(state['torch_rng'])
        if a.device.startswith('cuda'):torch.cuda.set_rng_state_all(state['cuda_rng'])
        step,cursor,epoch=state['step'],state['cursor'],state['epoch'];order=state['order']
        windows_seen,frames_seen=state['windows_seen'],state['frames_seen']
        elapsed_before=state['elapsed_s'];unique_frames=set(state['unique_frames'])
    if step>=a.steps:raise ValueError('Target steps already reached; increase target to resume')
    # Never silently fall back to offline logging. No optimizer update precedes successful initialization.
    tracker=CofMTracker(out,config,mode='online',project='CoF-M',entity=a.wandb_entity,resume=a.resume)
    atomic_json(out/'config.json',config)
    with (out/'requests.jsonl').open('a') as f:
        f.write(json.dumps(dict(target_steps=a.steps,max_seconds=a.max_seconds,deadline=a.deadline,
            started_at_utc=datetime.now(timezone.utc).isoformat(),pid=os.getpid()))+'\n')
    stop=[False]
    def signal_stop(signum,frame):stop[0]=True
    signal.signal(signal.SIGINT,signal_stop);signal.signal(signal.SIGTERM,signal_stop)
    model.train();freeze_batch_norm_statistics(model)
    if a.device.startswith('cuda'):torch.cuda.reset_peak_memory_stats()
    started=time.monotonic();last_save=started;initial_step=step;last={}
    def elapsed():return elapsed_before+time.monotonic()-started
    def snapshot(kind):
        require_headroom(Path.cwd(),reserve_bytes=1_000_000_000)
        if a.device.startswith('cuda'):torch.cuda.synchronize()
        atomic_torch(out/'resume.pt',dict(format='cofm_window_resume_v1',config=config,
            state_dict=model.state_dict(),optimizer=optimizer.state_dict(),
            scheduler=None,order_rng=order_rng.bit_generator.state,query_rng=query_rng.bit_generator.state,
            torch_rng=torch.get_rng_state(),cuda_rng=torch.cuda.get_rng_state_all() if a.device.startswith('cuda') else [],
            step=step,cursor=cursor,epoch=epoch,order=order,windows_seen=windows_seen,frames_seen=frames_seen,
            unique_frames=sorted(unique_frames),elapsed_s=elapsed()))
        save_policy(model,out/'policy-last.pt')
        measured=max(time.monotonic()-started,1e-9);updates=step-initial_step
        status=dict(status=kind,pid=os.getpid(),step=step,windows_seen=windows_seen,frame_encodes=frames_seen,
            unique_frames=len(unique_frames),completed_window_epochs=epoch,window_cursor=cursor,
            training_windows=len(windows),elapsed_s=elapsed(),invocation_training_s=measured,
            invocation_updates=updates,seconds_per_update=measured/updates if updates else None,
            estimated_full_window_epoch_s=measured/updates*len(windows)*a.window_length/a.frame_batch if updates else None,
            peak_allocated_bytes=torch.cuda.max_memory_allocated() if a.device.startswith('cuda') else None,
            peak_reserved_bytes=torch.cuda.max_memory_reserved() if a.device.startswith('cuda') else None,
            last_batch=last,wandb=json.loads((out/'wandb-run.json').read_text()),
            resume_command=f'python -m cofl.experiments.cofm_window_train --dataset {a.dataset} --initial {a.initial} --output {a.output} --window-length {a.window_length} --frame-batch {a.frame_batch} --queries {a.queries} --seed {a.seed} --lr {a.lr} --temporal-weight {a.temporal_weight} --loss-mse {a.loss_mse} --loss-direction {a.loss_direction} --loss-magnitude {a.loss_magnitude} --loss-turn-weight {a.loss_turn_weight} --steps <larger-cumulative-target> --max-seconds <bounded-seconds> --deadline <ISO-with-timezone> --resume',
            updated_at_utc=datetime.now(timezone.utc).isoformat())
        atomic_json(out/'status.json',status);print(json.dumps(status),flush=True)
    failed=False
    try:
        snapshot('running')
        while step<a.steps and time.monotonic()-started<a.max_seconds and not stop[0] and (deadline is None or time.time()<deadline.timestamp()):
            # Checkpoint boundaries are complete optimizer updates, never half accumulated gradients.
            previous = (order,cursor,epoch,deepcopy(order_rng.bit_generator.state),
                        deepcopy(query_rng.bit_generator.state),torch.get_rng_state(),
                        torch.cuda.get_rng_state_all() if a.device.startswith('cuda') else [])
            samples=[]
            for _ in range(a.frame_batch//a.window_length):
                if cursor==len(order):
                    if order:epoch+=1
                    order=order_rng.permutation(len(windows)).tolist();cursor=0
                window=windows[order[cursor]];cursor+=1
                samples.append(sample_window(data,window,query_rng,a.queries))
            optimizer.zero_grad(set_to_none=True)
            last=backward_window_batch(model,data,samples,a.device,a.temporal_weight,field_loss=FieldLoss(a.loss_mse,a.loss_direction,a.loss_magnitude,a.loss_turn_weight))
            norm=torch.nn.utils.clip_grad_norm_(model.parameters(),1.,error_if_nonfinite=True)
            if (stop[0] or time.monotonic()-started>=a.max_seconds
                    or (deadline is not None and time.time()>=deadline.timestamp())):
                order,cursor,epoch,order_state,query_state,torch_state,cuda_state=previous
                order_rng.bit_generator.state=order_state;query_rng.bit_generator.state=query_state
                torch.set_rng_state(torch_state)
                if cuda_state:torch.cuda.set_rng_state_all(cuda_state)
                optimizer.zero_grad(set_to_none=True)
                last={}
                break
            optimizer.step();step+=1;windows_seen+=len(samples);frames_seen+=last['frame_encodes']
            for sample in samples:unique_frames.update(sample['frame_ids'])
            if step%10==0 or step==a.steps:
                tracker.log({**{'train/'+k:v for k,v in last.items() if isinstance(v,(int,float))},
                    'train/gradient_norm':float(norm),'train/frame_encodes':frames_seen,
                    'train/windows_seen':windows_seen,'train/window_epoch_fraction':windows_seen/len(windows)},step)
                with (out/'batches.jsonl').open('a') as f:f.write(json.dumps(dict(step=step,**last))+'\n')
            if time.monotonic()-last_save>=a.checkpoint_seconds:
                snapshot('running');last_save=time.monotonic()
        snapshot('step_budget_reached' if step>=a.steps else 'stopped_at_boundary')
    except BaseException:
        failed=True
        # A failed/partial update is not resumable: retain the last complete checkpoint and its RNG/cursor.
        atomic_json(out/'failure.json',dict(step=step,pid=os.getpid(),message='Retain previous complete resume.pt; current partial update discarded'))
        raise
    finally:tracker.finish(failed=failed)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--dataset',type=Path,required=True);p.add_argument('--initial',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--window-length',type=int,choices=[2,3,5],default=5)
    p.add_argument('--frame-batch',type=int,default=10);p.add_argument('--queries',type=int,default=512)
    p.add_argument('--seed',type=int,default=17);p.add_argument('--lr',type=float,default=3e-5)
    p.add_argument('--temporal-weight',type=float,default=2.);p.add_argument('--steps',type=int,required=True)
    p.add_argument('--loss-mse',type=float,default=10.);p.add_argument('--loss-direction',type=float,default=.1)
    p.add_argument('--loss-magnitude',type=float,default=0.);p.add_argument('--loss-turn-weight',type=float,default=0.)
    p.add_argument('--max-seconds',type=float,required=True);p.add_argument('--deadline')
    p.add_argument('--checkpoint-seconds',type=float,default=120);p.add_argument('--resume',action='store_true')
    p.add_argument('--resume-from',type=Path,help='Fork a complete rolling-window checkpoint into a fresh run')
    p.add_argument('--device',default='cuda');p.add_argument('--wandb-entity',default='zicenxiong42-the-university-of-tokyo')
    run(p.parse_args())


if __name__=='__main__':main()
