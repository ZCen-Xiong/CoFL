"""Validation-only bottleneck-local companion selection, declared before test use."""
import argparse
from datetime import datetime,timezone
import hashlib,json,math,shutil
from pathlib import Path
from cofl.experiments.cofm_long_train import atomic_json
from cofl.training.cofm_checkpoint_selection import world_consistency_guard,world_consistency_score


def local_score(value):
    groups=list(value['by_house'].values())
    if not groups:raise ValueError('Local ranking needs house-level validation metrics')
    scores=[]
    for group in groups:
        near=group['near_gap']
        if near['world_pair_count']<=0 or near['radius_from_measured_gap_m']!=.75:
            raise ValueError('Local ranking requires fixed 0.75m support in every validation house')
        score=near['aligned_pair_angle_mean_deg']+near['aligned_pair_angle_p95_deg']
        if not math.isfinite(score):raise ValueError('Unmeasurable local directions')
        scores.append(score)
    return sum(scores)/len(scores)


def rank_candidates(candidates,baseline):
    passing=[(name,value) for name,value in candidates.items() if world_consistency_guard(value,baseline)]
    if not passing:raise ValueError('No guarded validation candidate')
    return sorted(passing,key=lambda item:(local_score(item[1]),world_consistency_score(item[1]),item[0]))


def select(root,finalize=False):
    root=Path(root).resolve();plan_file=root/'final-local-comparison-plan.json'
    plan=json.loads(plan_file.read_text());baseline=json.loads((root/plan['baseline_name']/'evaluation.json').read_text())
    expected_houses=set(baseline['houses']);candidates={}
    for name in plan['candidate_names']:
        if name.startswith('test'):raise ValueError('Test metrics must never enter local model selection')
        path=root/name/'evaluation.json'
        if not path.exists():continue
        value=json.loads(path.read_text())
        if (value['evaluation_split']!=plan['required_split'] or value['frames']!=plan['required_frames']
            or value['dataset_manifest_sha256']!=plan['required_manifest_sha256']
            or set(value['houses'])!=expected_houses or set(value['by_house'])!=expected_houses):
            raise ValueError('Validation scope mismatch: '+name)
        artifact=Path(value['checkpoint_artifact'])
        if hashlib.sha256(artifact.read_bytes()).hexdigest()!=value['checkpoint_sha256']:
            raise ValueError('Pinned validation checkpoint changed: '+name)
        candidates[name]=value
    ranked=rank_candidates(candidates,baseline);name,value=ranked[0]
    report=dict(at_utc=datetime.now(timezone.utc).isoformat(),finalized=finalize,
        predeclared_plan=str(plan_file),predeclared_plan_sha256=hashlib.sha256(plan_file.read_bytes()).hexdigest(),
        source_validation=name,source_checkpoint=value['checkpoint_artifact'],checkpoint_sha256=value['checkpoint_sha256'],
        dataset_manifest_sha256=value['dataset_manifest_sha256'],selection_split='validation',
        rule=plan['additional_selection_rule'],validation=value,
        ranked_candidates=[dict(name=n,local_equal_house_score=local_score(v),global_equal_house_score=world_consistency_score(v),
                               checkpoint_sha256=v['checkpoint_sha256']) for n,v in ranked],
        rejected_by_guard=sorted(set(candidates)-{n for n,_ in ranked}),
        test_metrics_read=False)
    if finalize:
        stage=json.loads((root/'research-status.json').read_text())['stage']
        if stage not in ['validation-selected','test-baseline','test-selected','results-ready-for-review']:
            raise RuntimeError('Training/model selection must finish before freezing the companion candidate')
        target=root/'local-selection.json'
        if target.exists():
            old=json.loads(target.read_text())
            if old['checkpoint_sha256']!=report['checkpoint_sha256']:raise RuntimeError('Final local selection is already frozen')
            return old
        temporary=root/'local-selected-policy.part.pt';shutil.copy2(value['checkpoint_artifact'],temporary)
        temporary.replace(root/'local-selected-policy.pt');atomic_json(target,report)
    else:atomic_json(root/'local-selection-preview.json',report)
    print(json.dumps({k:v for k,v in report.items() if k!='validation'}),flush=True)
    return report


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True);parser.add_argument('--finalize',action='store_true')
    args=parser.parse_args();select(args.root,args.finalize)


if __name__=='__main__':main()
