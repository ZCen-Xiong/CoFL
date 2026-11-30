"""Time-budgeted epoch continuation of the A1 RGB-D field experiment."""
import argparse
from dataclasses import asdict
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import time

import numpy as np
import torch
from cofl.models.cofm import CofMPolicy
from cofl.training.cofm_tracking import CofMTracker
from cofl.training.cofm_checkpoint_selection import world_consistency_score,world_consistency_guard
from cofl.training.cofm_temporal import SequenceData,training_step,validation_score,predict_all,metrics,evaluation_view


def atomic_json(path,value):
    path=Path(path);tmp=path.with_suffix(path.suffix+'.tmp')
    tmp.write_text(json.dumps(value,indent=2,allow_nan=False));tmp.replace(path)


def atomic_torch(path,value):
    path=Path(path);tmp=path.with_suffix(path.suffix+'.tmp')
    torch.save(value,tmp);tmp.replace(path)


def save_policy(model,path):
    atomic_torch(path,dict(format='cofm_point_rgbd_v2',config=asdict(model.config),state_dict=model.state_dict()))


def planned_epochs(hours,epoch_seconds,validation_seconds,validate_every):
    if min(hours,epoch_seconds,validate_every)<=0 or validation_seconds<0:
        raise ValueError('Positive duration, epoch time and validation interval required')
    return math.ceil(hours*3600/(epoch_seconds+validation_seconds/validate_every))


def evaluate_best(data,folder,device,*,final=False):
    data=evaluation_view(data)
    model=CofMPolicy.load(folder/'policy.pt').to(device).eval()
    predictions=predict_all(model,data,folder/'predictions')
    result=metrics(data,predictions)
    result['evaluation_routes']=[r['directory'] for r in data.manifest['routes']]
    result['evaluation_scope']='fixed route subset for full prediction/replay; checkpoint validation uses all held-out routes'
    result['created_at_utc']=datetime.now(timezone.utc).isoformat()
    atomic_json(folder/'metrics-latest.json',result)
    with (folder/'metrics-history.jsonl').open('a') as f:f.write(json.dumps(result)+'\n')
    if final:
        from cofl.experiments.cofm_temporal import replay,visualize,plot_metrics
        records=None;result['planning']={}
        teachers=[f['labels']['field'] for f in data.frames]
        for name,fields in [('teacher',teachers),('trained',predictions)]:
            for mode in ['A','B']:
                summary,refs=replay(data,fields,continuous=mode=='A')
                result['planning'][name+'_'+mode]=summary
                atomic_json(folder/(name+'_'+mode+'-references.json'),refs)
                if name=='trained' and mode=='A':records=refs
        visualize(data,predictions,records,folder)
        plot_metrics(data,dict(teacher=teachers,long_train=predictions),folder)
        atomic_json(folder/'evaluation-final.json',result)
    del model
    return result


def run(args):
    output=args.output.resolve();output.mkdir(parents=True,exist_ok=True)
    lock=(output/'run.lock').open('a')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    if (output/'status.json').exists() and not args.resume:
        raise FileExistsError('Use an empty output or explicit --resume')
    torch.set_num_threads(4);torch.manual_seed(17)
    initial=CofMPolicy.load(args.initial).to(args.device)
    data=SequenceData(args.dataset,args.device,initial.config.image_size)
    model=initial
    optimizer=torch.optim.AdamW(model.parameters(),lr=args.lr,weight_decay=1e-4)
    scheduler=torch.optim.lr_scheduler.ReduceLROnPlateau(optimizer,mode='min',factor=.5,patience=10,min_lr=1e-6)
    rng=np.random.default_rng(17)
    query_rng=np.random.default_rng(args.query_seed) if args.query_seed is not None else rng
    fingerprint=hashlib.sha256((args.dataset/'dataset.json').read_bytes()).hexdigest()
    config=dict(dataset=str(args.dataset.resolve()),dataset_manifest_sha256=fingerprint,
        initial_weights=str(args.initial.resolve()),initial_optimizer='restore optimizer, scheduler, RNG and cursor from resume.pt' if args.resume else 'new AdamW: old smoke checkpoint has no optimizer state',
        train_pairs=len(data.train_pairs),train_frames=len(data.train_ids),validation_frames=len(data.validation_ids),
        unpaired_transition_count=len(data.unpaired_transitions),
        epoch_definition='one shuffled traversal of ALL training pairs, no replacement; random queries each visit',
        epochs=args.epochs,hours=args.hours,queries=args.queries,temporal_weight=args.temporal_weight,
        lr=args.lr,validate_every=args.validate_every,checkpoint_seconds=args.checkpoint_seconds,
        checkpoint_candidates='policy.pt: composite objective; policy-world.pt: guarded equal-house sampled world mean+P95; both need full frozen validation',
        device=args.device,seed=17,query_seed=args.query_seed,near_fraction=args.near_fraction,near_radius_m=args.near_radius_m,
        same_scene_only=len({r.get('house_id',r['scene_id']) for r in data.manifest['routes']})==1,
        houses_by_split={s:sorted({r.get('house_id',r['scene_id']) for r in data.manifest['routes'] if r.get('split')==s}) for s in ['train','validation']})
    tracker=CofMTracker(output,config,mode=args.wandb_mode,project=args.wandb_project,
                        entity=args.wandb_entity,resume=args.resume)
    epoch=step=0;order=[];cursor=0;prior_elapsed=0.;best_epoch=0;world_selection=None
    if args.resume:
        state=torch.load(output/'resume.pt',map_location='cpu',weights_only=True)
        for key in ['dataset_manifest_sha256','queries','temporal_weight','train_pairs']:
            if state['config'][key]!=config[key]:raise ValueError(f'Resume configuration mismatch: {key}')
        for key,default in [('near_fraction',0.),('near_radius_m',1.5)]:
            if state['config'].get(key,default)!=config[key]:raise ValueError(f'Resume sampling mismatch: {key}')
        if state['config'].get('query_seed')!=config['query_seed']:raise ValueError('Resume query RNG mismatch')
        world_selection=state.get('world_selection')
        if world_selection is None:
            # This is still the original initial policy, before restoring the trained state.
            world_selection=dict(baseline=validation_score(model,data,args.temporal_weight,args.device,return_metrics=True),
                best_validation=None,best_epoch=None,scope='validation-only provisional sampled world-consistency candidate; full frozen evaluation before final selection')
        model.load_state_dict(state['state_dict']);optimizer.load_state_dict(state['optimizer'])
        scheduler.load_state_dict(state['scheduler']);rng.bit_generator.state=state['numpy_rng']
        query_rng.bit_generator.state=state.get('query_rng',state['numpy_rng'])
        torch.set_rng_state(state['torch_rng'])
        if torch.cuda.is_available():torch.cuda.set_rng_state_all(state['cuda_rng'])
        epoch,step,order,cursor=state['epoch'],state['step'],state['order'],state['cursor']
        prior_elapsed,best_score,best_epoch=state['elapsed_s'],state['best_score'],state['best_epoch']
    else:
        initial_validation=validation_score(model,data,args.temporal_weight,args.device,return_metrics=True)
        best_score=initial_validation['objective']
        world_selection=dict(baseline=initial_validation,best_validation=None,best_epoch=None,
            scope='validation-only provisional sampled world-consistency candidate; full frozen evaluation before final selection')
        save_policy(model,output/'policy.pt')
    atomic_json(output/'config.json',config)
    stop=[False]
    def request_stop(signum,frame):stop[0]=True
    signal.signal(signal.SIGTERM,request_stop);signal.signal(signal.SIGINT,request_stop)
    started=time.monotonic();last_checkpoint=last_metrics=started
    deadline=datetime.fromisoformat(args.deadline).timestamp() if getattr(args,'deadline',None) else float('inf')
    epoch_times=[];last_score=best_score
    def elapsed():return prior_elapsed+time.monotonic()-started
    def status(kind,**extra):
        value=dict(status=kind,pid=os.getpid(),updated_at_utc=datetime.now(timezone.utc).isoformat(),
            epoch=epoch,step=step,epoch_pair_cursor=cursor,elapsed_s=elapsed(),remaining_s=max(0,args.hours*3600-elapsed()),
            target_epochs=args.epochs,best_validation_score=best_score,best_epoch=best_epoch,
            best_sampled_world_epoch=world_selection['best_epoch'],
            last_validation_score=last_score,learning_rate=optimizer.param_groups[0]['lr'],**extra)
        atomic_json(output/'status.json',value);return value
    def checkpoint():
        atomic_torch(output/'resume.pt',dict(format='cofm_temporal_resume_v1',config=config,
            state_dict=model.state_dict(),optimizer=optimizer.state_dict(),scheduler=scheduler.state_dict(),
            numpy_rng=rng.bit_generator.state,query_rng=query_rng.bit_generator.state,torch_rng=torch.get_rng_state(),
            cuda_rng=torch.cuda.get_rng_state_all() if torch.cuda.is_available() else [],
            epoch=epoch,step=step,order=order,cursor=cursor,elapsed_s=elapsed(),best_score=best_score,best_epoch=best_epoch,
            world_selection=world_selection))
        save_policy(model,output/'policy-last.pt')
    status('running');checkpoint()
    try:
        model.train()
        while epoch<args.epochs and elapsed()<args.hours*3600 and time.time()<deadline and not stop[0]:
            epoch_start=time.monotonic();epoch_totals={};epoch_updates=0;starting_cursor=cursor if order else 0
            if not order:
                order=rng.permutation(len(data.train_pairs)).tolist();cursor=0
                with (output/'epoch-orders.jsonl').open('a') as f:
                    f.write(json.dumps(dict(epoch=epoch+1,pairs=len(order),sha256=hashlib.sha256(np.asarray(order,dtype='<i8').tobytes()).hexdigest()))+'\n')
            while cursor<len(order) and elapsed()<args.hours*3600 and time.time()<deadline and not stop[0]:
                values=training_step(model,data,data.train_pairs[order[cursor]],query_rng,args.queries,
                    args.device,optimizer,args.temporal_weight,args.near_fraction,args.near_radius_m)
                for key,value in values.items():epoch_totals[key]=epoch_totals.get(key,0.)+float(value)
                epoch_updates+=1
                cursor+=1;step+=1
                if time.monotonic()-last_checkpoint>=args.checkpoint_seconds:
                    checkpoint();status('running');last_checkpoint=time.monotonic()
            if cursor<len(order):break
            if args.device.startswith('cuda'):torch.cuda.synchronize()
            epoch_times.append(time.monotonic()-epoch_start)
            epoch+=1;order=[];cursor=0
            if epoch%args.validate_every==0 or args.benchmark or epoch==args.epochs:
                start=time.monotonic();validation=validation_score(model,data,args.temporal_weight,args.device,return_metrics=True)
                last_score=validation['objective']
                validation_seconds=time.monotonic()-start
                scheduler.step(last_score)
                tracker.log({**{'val/'+k:v for k,v in validation.items()},'val/best':min(last_score,best_score)},step)
                if last_score<best_score:
                    best_score,best_epoch=last_score,epoch;save_policy(model,output/'policy.pt')
                previous_world=world_selection['best_validation']
                if world_consistency_guard(validation,world_selection['baseline']) and (
                    previous_world is None or world_consistency_score(validation)<world_consistency_score(previous_world)):
                    save_policy(model,output/'policy-world.pt')
                    world_selection.update(best_validation=validation,best_epoch=epoch,optimizer_step=step)
                    atomic_json(output/'world-selection.json',world_selection)
                    tracker.log({'val/world_candidate_equal_house_score':world_consistency_score(validation),
                        'val/world_candidate_epoch':epoch},step)
                with (output/'validation.jsonl').open('a') as f:
                    f.write(json.dumps(dict(epoch=epoch,step=step,score=last_score,best=best_score,elapsed_s=elapsed(),world_metrics=validation))+'\n')
            value=status('running',last_epoch_seconds=epoch_times[-1],last_epoch_updates=epoch_updates,
                         epoch_timing_scope='full epoch' if starting_cursor==0 else 'resumed remainder only',loss=float(values['loss']))
            mean_prefix='train/epoch_mean/' if starting_cursor==0 else 'train/resumed_epoch_segment_mean/'
            tracker.log({**{'train/last_batch/'+k:float(v) for k,v in values.items()},
                **{mean_prefix+k:v/epoch_updates for k,v in epoch_totals.items()},
                'train/observed_epoch_updates':epoch_updates,'train/observed_epoch_fraction':epoch_updates/len(data.train_pairs),
                'epoch':epoch,'learning_rate':optimizer.param_groups[0]['lr']},step)
            if epoch%args.validate_every==0 or args.benchmark:print(json.dumps(value),flush=True)
            if time.monotonic()-last_checkpoint>=args.checkpoint_seconds:
                checkpoint();last_checkpoint=time.monotonic()
            if not args.benchmark and time.monotonic()-last_metrics>=args.metrics_seconds:
                measured=evaluate_best(data,output,args.device)
                tracker.log({'eval/'+k:v for k,v in measured.items() if isinstance(v,(int,float))},step)
                last_metrics=time.monotonic();model.train()
        checkpoint()
        if args.benchmark:
            measured=epoch_times[1:] if len(epoch_times)>1 else epoch_times
            result=dict(epoch_seconds_median=float(np.median(measured)),epoch_seconds_all=epoch_times,
                validation_seconds=validation_seconds,train_pairs=len(data.train_pairs),steps_per_epoch=len(data.train_pairs),
                epoch_timing='training only; warmup epoch excluded from median' if len(epoch_times)>1 else 'single training epoch, warmup included; validation measured separately',
                planned_validation_every=max(1,round(60/float(np.median(measured)))))
            result['estimated_8h_epochs']=planned_epochs(8,result['epoch_seconds_median'],result['validation_seconds'],result['planned_validation_every'])
            atomic_json(output/'benchmark.json',result);print(json.dumps(result),flush=True)
        else:
            measured=evaluate_best(data,output,args.device,final=True)
            tracker.log({'eval/'+k:v for k,v in measured.items() if isinstance(v,(int,float))},step)
        final=status('stopped' if stop[0] else 'completed',
            stop_reason='signal' if stop[0] else ('absolute_deadline' if time.time()>=deadline else ('wall_time_budget' if elapsed()>=args.hours*3600 else 'epoch_budget')))
        tracker.finish()
        print(json.dumps(final),flush=True)
    except BaseException as exc:
        tracker.finish(failed=True)
        status('failed',error=repr(exc))
        try:checkpoint()
        except Exception:pass
        raise


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--dataset',type=Path,default=Path('artifacts/cof-m/temporal-a-20261122/dataset'))
    p.add_argument('--initial',type=Path,default=Path('artifacts/cof-m/temporal-a-20261122/temporal/policy.pt'))
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--device',default='cuda');p.add_argument('--epochs',type=int,required=True)
    p.add_argument('--hours',type=float,default=8);p.add_argument('--lr',type=float,default=1e-4)
    p.add_argument('--queries',type=int,default=512);p.add_argument('--temporal-weight',type=float,default=2.)
    p.add_argument('--near-fraction',type=float,default=0.,help='Optional short-tested stratification; default retains uniform sampling')
    p.add_argument('--near-radius-m',type=float,default=1.5)
    p.add_argument('--query-seed',type=int,help='Separate query RNG from pair order for controlled sampling comparisons')
    p.add_argument('--validate-every',type=int,default=30);p.add_argument('--checkpoint-seconds',type=float,default=300)
    p.add_argument('--metrics-seconds',type=float,default=1800)
    p.add_argument('--wandb-mode',choices=['online','offline','disabled'],default='online')
    p.add_argument('--wandb-project',default='CoF-M');p.add_argument('--wandb-entity')
    p.add_argument('--resume',action='store_true');p.add_argument('--benchmark',action='store_true')
    p.add_argument('--deadline',help='ISO timestamp with timezone: stop optimization and save before final evaluation')
    args=p.parse_args(argv)
    if not 0<=args.near_fraction<=1 or args.near_radius_m<=0:p.error('Sampling fraction in [0,1], positive radius required')
    if args.query_seed is not None and args.query_seed<0:p.error('Query seed must be nonnegative')
    if min(args.epochs,args.hours,args.lr,args.queries,args.validate_every,args.checkpoint_seconds,args.metrics_seconds)<=0:
        p.error('Positive budgets, learning rate, query count and intervals required')
    run(args)


if __name__=='__main__':main()
