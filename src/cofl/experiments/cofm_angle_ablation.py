"""Fixed-test replay ablation: disable only the midpoint perpendicular gate."""
import argparse,hashlib,json,time
from pathlib import Path
from datetime import datetime,timezone
import torch
from cofl.models.cofm import CofMPolicy
from cofl.training.cofm_temporal import SequenceData
from cofl.experiments.cofm_reference_eval import reference_subset,dense_visible_fields,reference_join_metrics,attach_pipeline_timing
from cofl.experiments.cofm_temporal import replay
from cofl.experiments.cofm_long_train import atomic_json


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--root',type=Path,required=True)
    args=parser.parse_args();root=args.root.resolve();output=root/'angle-gate-ablation';output.mkdir(exist_ok=True)
    if (output/'comparison.json').exists():raise FileExistsError('Completed ablation already exists')
    torch.set_num_threads(4);started=time.monotonic()
    plan=dict(at_utc=datetime.now(timezone.utc).isoformat(),split='test',selection='Fixed first collected route per test house; same 85 frames as previous replay',
        changed='Only require_perpendicular True versus False, in candidate selection and A join validation',
        unchanged=['weights','RGB-D','5m complete visible query support','query normalization','point/chord collision check','span bounds','width feedback','monotonic shrink','yaw/endpoint rate limits','A history and reference expiry'],
        hypothesis='Removing the 85-95 degree constraint may recover geometric feasibility; greedy pair choices and later feedback can still make total feasible-frame counts nonmonotonic',training_steps=0)
    atomic_json(output/'plan.json',plan);results={};hashes={};strict_checks={};teacher_case=None
    cases=[('original',root/'test-baseline/evaluated-policy.pt','test-baseline'),
           ('selected',root/'selected-policy.pt','test-selected'),
           ('local',root/'local-selected-policy.pt','test-local-selected')]
    for name,checkpoint,old_name in cases:
        model=CofMPolicy.load(checkpoint).cuda().eval()
        data=reference_subset(SequenceData(root/'frozen-dataset','cuda',model.config.image_size,evaluation_split='test'))
        view,teachers,fields,timings=dense_visible_fields(data,model,radius_m=5.)
        hashes[name]=hashlib.sha256(checkpoint.read_bytes()).hexdigest()
        atomic_json(output/(name+'-query-timing.json'),timings)
        if teacher_case is None:teacher_case=(view,teachers,timings)
        historical=json.loads((root/old_name/'evaluation.json').read_text())
        for required in [True,False]:
            for mode in ['A','B']:
                summary,refs=replay(view,fields,continuous=mode=='A',require_perpendicular=required)
                summary['independent_endpoint_joins']=reference_join_metrics(refs)
                attach_pipeline_timing(summary,refs,timings,include_model=True)
                key=f'{name}_{mode}_'+('strict' if required else 'no_angle')
                if required:
                    old=historical['planning']['trained_'+mode]
                    assert summary['feasible_frames']==old['feasible_frames'],(key,'Strict control failed to reproduce historical count')
                    strict_checks[key]=True
                results[key]=summary;atomic_json(output/(key+'-references.json'),refs)
                print(json.dumps(dict(case=key,feasible_frames=summary['feasible_frames'],frames=summary['frames'],joins=summary['independent_endpoint_joins'])),flush=True)
        del model;torch.cuda.empty_cache()
    view,teachers,timings=teacher_case
    for required in [True,False]:
        for mode in ['A','B']:
            summary,refs=replay(view,teachers,continuous=mode=='A',require_perpendicular=required)
            summary['independent_endpoint_joins']=reference_join_metrics(refs)
            key=f'teacher_{mode}_'+('strict' if required else 'no_angle')
            results[key]=summary;atomic_json(output/(key+'-references.json'),refs)
            print(json.dumps(dict(case=key,feasible_frames=summary['feasible_frames'],frames=summary['frames'],joins=summary['independent_endpoint_joins'])),flush=True)
    report=dict(plan=plan,completed_at_utc=datetime.now(timezone.utc).isoformat(),elapsed_s=time.monotonic()-started,
        dataset_sha256=hashlib.sha256((root/'frozen-dataset/dataset.json').read_bytes()).hexdigest(),checkpoint_sha256=hashes,
        strict_control_matches_historical_counts=strict_checks,frames=len(view.frames),
        houses=sorted({r['house_id'] for r in view.manifest['routes']}),results=results,
        limitations='Recorded COG and ideal scalar span feedback, offline GT point/chord oracle; no full AMB or flight success claim')
    atomic_json(output/'comparison.json',report)


if __name__=='__main__':main()
