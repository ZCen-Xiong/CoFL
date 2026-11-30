"""Audit and export completed rolling-window comparisons; never train or select by test."""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import shutil
import math

from cofl.experiments.cofm_long_train import atomic_json
from cofl.experiments.cofm_window_research import capacity


def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def continuity_segments(records,period_s=.2):
    """Observed consecutive feasibility, never invent flight distance or support."""
    routes={}
    for record in records:routes.setdefault(record['route'],[]).append(record)
    result={}
    for route,values in routes.items():
        segments=[];current=[]
        for value in values:
            adjacent=not current or (value['frame']==current[-1]['frame']+1 and
                abs(value['timestamp_s']-current[-1]['timestamp_s']-period_s)<1e-6)
            if value['status']!='ok' or not adjacent:
                if current:segments.append(current)
                current=[]
            if value['status']=='ok':current.append(value)
        if current:segments.append(current)
        longest=max(segments,key=len) if segments else []
        points=[v.get('measured_cog_world') for v in longest]
        distance=None
        if longest and all(p is not None for p in points):
            distance=sum(math.dist(a,b) for a,b in zip(points,points[1:]))
        result[route]=dict(longest_successive_frames=len(longest),
            longest_observed_duration_s=longest[-1]['timestamp_s']-longest[0]['timestamp_s'] if longest else None,
            recorded_cog_distance_in_longest_segment_m=distance,
            segment_lengths_frames=[len(v) for v in segments],
            interpretation='Only consecutive successful recorded observations; no extrapolation beyond last frame and no real-flight claim')
    return result


def report(root):
    root=Path(root).absolute();comparison=json.loads((root/'comparison.json').read_text())
    if not comparison['completed']:raise ValueError('Final comparison is incomplete; retain partial results without a completion claim')
    selection=root/'final-selection.json';frozen=json.loads(selection.read_text())
    tests=comparison['test_results'];history=comparison['matched_history'];rows=[];planning=[];failures=[];post_success=[]
    dataset=Path(json.loads((root/'coordinator-request.json').read_text())['dataset'])
    manifest=json.loads((dataset/'dataset.json').read_text());house_splits={}
    for route in manifest['routes']:house_splits.setdefault(route['house_id'],set()).add(route['split'])
    if any(len(splits)!=1 for splits in house_splits.values()):raise ValueError('House leakage in final dataset manifest')
    dataset_counts={split:dict(houses=sorted(h for h,s in house_splits.items() if split in s),
        routes=sum(r['split']==split for r in manifest['routes']),
        frames=sum(r['frames'] for r in manifest['routes'] if r['split']==split)) for split in ('train','validation','test')}
    if set(tests)!={'initial','2','5'}:raise ValueError('Missing initial/control/window final test')
    for item in history:
        a,b=item['arms']['2'],item['arms']['5']
        if a['step']!=b['step'] or a['frame_encodes']!=b['frame_encodes']:
            raise ValueError('Matched training budget violated')
    original_config=None;teacher_reference={}
    for model,value in tests.items():
        folder=root/('test-initial' if model=='initial' else 'test-'+model)
        if (folder/'evaluation-request.json').stat().st_mtime<selection.stat().st_mtime:
            raise ValueError('Test request predates fixed validation selection')
        if value['checkpoint_sha256']!=digest(value['checkpoint_artifact']):raise ValueError('Test model artifact checksum mismatch')
        if model!='initial':
            candidate=frozen['selected'][model]
            if value['checkpoint_sha256']!=candidate['metrics']['checkpoint_sha256']:
                raise ValueError('Test model differs from validation-selected snapshot')
        for lag,item in value['lag_metrics'].items():
            groups=[('all','all',item),('near_gap','all',item['near_gap'])]
            for kind in ('by_house','by_width_bucket'):
                for name,group in item[kind].items():
                    groups.extend([(kind,name,group),(kind+'/near_gap',name,group['near_gap'])])
            for kind,name,group in groups:
                rows.append(dict(model=model,lag_frames=int(lag),dt_s=item['dt_s'],group=kind,name=name,
                    **{key:group.get(key) for key in ['aligned_pair_angle_mean_deg','aligned_pair_angle_p95_deg','aligned_pair_rmse',
                        'evaluated_world_pairs','evaluated_pair_directions','pair_direction_coverage','common_world_point_coverage','frame_pair_coverage']}))
        reference_folder=Path(value.get('reused_inference_from',folder))
        for source in ('teacher','trained'):
            for mode in ('A','B'):
                summary=value['planning'][source+'_'+mode];config=dict(summary['config'])
                config.setdefault('require_perpendicular',True)
                conditions=dict(config=config,initial_width=summary['initial_test_width_m'],
                                routes={k:v['frames'] for k,v in summary['routes'].items()})
                if original_config is None:original_config=conditions
                elif conditions!=original_config:raise ValueError('Planning conditions differ between models or A/B')
                joins=summary['independent_endpoint_joins']
                if source=='teacher':
                    signature={key:summary[key] for key in ['frames','feasible_frames','routes']}
                    if mode in teacher_reference and teacher_reference[mode]!=signature:
                        raise ValueError('Teacher planning control changed between evaluations')
                    teacher_reference[mode]=signature
                planning.append(dict(model=model,source=source,mode=mode,frames=summary['frames'],
                    feasible_frames=summary['feasible_frames'],routes=summary['routes'],
                    independent_endpoint_joins=joins,
                    offline_frame_compute_p95_s=summary['offline_frame_compute_p95_s'],
                    offline_compute_fraction_exceeding_period=summary['offline_compute_fraction_exceeding_period']))
                references=json.loads((reference_folder/(source+'_'+mode+'-references.json')).read_text());seen=set()
                planning[-1]['continuous_feasibility']=continuity_segments(references)
                for record in references:
                    if record['status']=='ok' or record['route'] in seen:continue
                    seen.add(record['route'])
                    failures.append(dict(model=model,source=source,mode=mode,reference_file=str(reference_folder/(source+'_'+mode+'-references.json')),
                                         record=record,interpretation='First failed frame on each fixed route; candidate failures are not failure-frame counts'))
                last_ok={};captured=set()
                for record in references:
                    route=record['route']
                    if record['status']=='ok':last_ok[route]=record;continue
                    if route not in last_ok or route in captured:continue
                    captured.add(route);old=last_ok[route]
                    post_success.append(dict(model=model,source=source,mode=mode,record=record,
                        previous_success_frame=old['frame'],elapsed_since_success_s=record['timestamp_s']-old['timestamp_s'],
                        previous_reference_horizon_s=(len(old['endpoints_world'])-1)*old['integration_dt_s']))
    out=root/'final-report';out.mkdir(exist_ok=True)
    with (out/'raw-world-metrics.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    atomic_json(out/'planning-metrics.json',planning);atomic_json(out/'first-failures.json',failures)
    atomic_json(out/'first-failures-after-success.json',post_success)
    exported={}
    import torch
    for arm in ('2','5'):
        src=Path(frozen['selected'][arm]['checkpoint']);dst=out/('pair-policy.pt' if arm=='2' else 'window-policy.pt')
        if dst.exists():
            if digest(src)!=digest(dst):raise ValueError('Refuse to overwrite a different exported model')
        else:shutil.copy2(src,dst)
        exported[arm]=dict(path=str(dst),sha256=digest(dst),validation_step=frozen['selected'][arm]['step'],
                           qualified=frozen['selected'][arm]['qualified'],
                           source_wandb=frozen['selected'][arm]['wandb'],
                           policy_config=torch.load(dst,map_location='cpu',weights_only=True)['config'])
    final_training={}
    for arm in ('2','5'):
        status=json.loads((root/f'train-{arm}/status.json').read_text())
        final_training[arm]=dict(status,
            actual_window_epoch_fraction=status['windows_seen']/status['training_windows'],
            peak_allocated_across_matched_rounds=max(h['arms'][arm]['training_status']['peak_allocated_bytes'] for h in history))
    incident_path=root/'coordinator-recovery.json'
    incident=json.loads(incident_path.read_text()) if incident_path.exists() else None
    for arm,item in final_training.items():
        discarded=incident.get('discarded_optimizer_updates',0) if incident and arm=='5' else 0
        item['matched_common_optimizer_step_budget']=history[-1]['arms'][arm]['step']
        item['unmatched_tail_steps_excluded_from_selection']=item['step']-history[-1]['arms'][arm]['step']
        item['discarded_replayed_optimizer_updates']=discarded
        item['physical_optimizer_updates_including_discarded']=item['step']+discarded
        item['physical_frame_encodes_including_discarded']=item['frame_encodes']+discarded*10
    summary=dict(completed_matched_rounds=len(history),deadline=comparison['deadline'],
        selected=exported,final_training=final_training,
        test={name:dict(world_score=v['multiframe_equal_house_score'],teacher_field_rmse=v['heldout_field_rmse'],
            amplitude=v['amplitude'],checkpoint_sha256=v['checkpoint_sha256'],frames=v['frames'],houses=v['houses']) for name,v in tests.items()},
        validation_selection_sha256=digest(selection),configuration_frozen_before_test=True,test_previously_used=True,
        dataset_manifest_sha256=tests['initial']['dataset_manifest_sha256'],
        field_units=tests['initial']['field_units'],direction_units='degrees',
        data_directory=json.loads((root/'coordinator-request.json').read_text())['dataset'],
        dataset_counts=dataset_counts,
        configs={arm:str(root/f'train-{arm}/config.json') for arm in ('2','5')},
        recovery_incident=incident,
        test_near_gap_component_rmse_relative_change_five_vs_pair={lag:
            tests['5']['lag_metrics'][str(lag)]['near_gap']['aligned_pair_rmse']/tests['2']['lag_metrics'][str(lag)]['near_gap']['aligned_pair_rmse']-1
            for lag in ('1','2','4')},
        source_and_environment=str(root/'formal-environment.json'),
        planning_conditions=original_config,teacher_controls_identical=True,capacity=capacity(Path(__file__).resolve().parents[3]),
        limitations=['One seed; no statistical significance claim','Single-frame deployment has no historical memory',
            'Raw world metrics use stored co-visible points without runtime averaging',
            'A/B uses fixed recorded COG/camera playback and ideal scalar-span feedback, not real flight',
            'Zero measured A reference joins are conditional planner constraints, not proof of zero neural jitter',
            'First collected route per test house for planning; complete test split for raw world metrics',
            'Whole-body dynamics, true AMB inverse kinematics and actual-state connector are not implemented'])
    atomic_json(out/'summary.json',summary)
    os.environ.setdefault('MPLCONFIGDIR',str(out/'plot-cache'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(1,3,figsize=(12,3.5))
    for model,value in tests.items():
        for ax,key in zip(axes,['aligned_pair_angle_mean_deg','aligned_pair_angle_p95_deg','aligned_pair_rmse']):
            ax.plot([.2,.4,.8],[value['lag_metrics'][str(l)][key] for l in (1,2,4)],marker='o',label={'initial':'Initial','2':'Pair','5':'Window5'}[model])
    for ax,title in zip(axes,['World direction mean (deg)','World direction P95 (deg)','World component RMSE']):
        ax.set(title=title,xlabel='Time separation (s)');ax.grid(alpha=.25);ax.legend()
    fig.suptitle('Previously used test houses; validation-selected models; raw predictions')
    fig.tight_layout();fig.savefig(out/'test-world-metrics.png',dpi=160);plt.close(fig)
    print(json.dumps(dict(report=str(out),selected=exported,matched_rounds=len(history))),flush=True)
    return summary


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True)
    report(p.parse_args().root)


if __name__=='__main__':main()
