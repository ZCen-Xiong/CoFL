"""Bounded, immutable-snapshot pilot and actual interrupted-training verification."""
import argparse,json,shutil,subprocess,sys
from pathlib import Path
import torch
from cofl.experiments.cofm_long_train import atomic_json
from cofl.experiments.cofm_window_research import capacity
from cofl.experiments.cofm_window_evaluate import window_guard


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True);p.add_argument('--tag',default='deterministic-v3');a=p.parse_args()
    out=a.root.absolute();old=out.parent/'multiscene-20261124';repo=Path(__file__).resolve().parents[3]
    dataset=old/'frozen-dataset';initial=old/'selected-policy.pt';py=str(Path(sys.executable).absolute())
    def call(module,args):
        usage=capacity(repo);atomic_json(out/'capacity-latest.json',usage)
        if usage['bytes']>48_000_000_000:raise RuntimeError('Insufficient storage headroom')
        subprocess.run([py,'-u','-m',module,*map(str,args)],check=True)
    for length in (2,5):
        arm=out/f'{a.tag}-{length}'
        if not (arm/'status-step60.json').exists():
            call('cofl.experiments.cofm_window_train',['--dataset',dataset,'--initial',initial,'--output',arm,
                '--window-length',length,'--steps',60,'--max-seconds',180])
            status=json.loads((arm/'status.json').read_text())
            if status['step']!=60:raise RuntimeError('Short experiment did not reach matched 60 updates')
            # Snapshot BEFORE any resumption; evaluator and future continuation never share a mutable weight path.
            shutil.copy2(arm/'policy-last.pt',arm/'policy-step60.pt')
            shutil.copy2(arm/'resume.pt',arm/'resume-step60.pt')
            atomic_json(arm/'status-step60.json',status)
    arm=out/f'{a.tag}-5';reference=out/f'{a.tag}-reference-5'
    for folder,resume in [(arm,True),(reference,False)]:
        if (folder/'status.json').exists() and json.loads((folder/'status.json').read_text())['step']==61:continue
        call('cofl.experiments.cofm_window_train',['--dataset',dataset,'--initial',initial,'--output',folder,
            '--window-length',5,'--steps',61,'--max-seconds',180]+(['--resume'] if resume else []))
    left=torch.load(arm/'resume.pt',map_location='cpu',weights_only=True)
    right=torch.load(reference/'resume.pt',map_location='cpu',weights_only=True)
    def equal(a,b):
        if isinstance(a,torch.Tensor):return torch.equal(a,b)
        if isinstance(a,dict):return a.keys()==b.keys() and all(equal(a[k],b[k]) for k in a)
        if isinstance(a,(tuple,list)):return len(a)==len(b) and all(equal(x,y) for x,y in zip(a,b))
        return a==b
    keys=['state_dict','optimizer','order_rng','query_rng','torch_rng','cuda_rng','step','cursor','order','frames_seen']
    checks={key:equal(left[key],right[key]) for key in keys}
    atomic_json(out/f'{a.tag}-recovery-verification.json',dict(checks=checks,all_exact=all(checks.values()),
        protocol='60 updates + checkpoint restore + 1 update versus 61 uninterrupted updates',
        nondeterministic_first_attempt=str(out/'recovery-verification.json')))
    if not all(checks.values()):raise RuntimeError('Deterministic recovery did not reproduce uninterrupted training')
    baseline=json.loads((out/'baseline-validation/evaluation.json').read_text());arms={}
    for length in (2,5):
        folder=out/f'{a.tag}-validation-{length}'
        call('cofl.experiments.cofm_window_evaluate',['--dataset',dataset,'--checkpoint',out/f'{a.tag}-{length}/policy-step60.pt',
             '--output',folder,'--split','validation'])
        value=json.loads((folder/'evaluation.json').read_text())
        arms[str(length)]=dict(metrics=value,status=json.loads((out/f'{a.tag}-{length}/status-step60.json').read_text()),
            guards_pass=window_guard(value,baseline))
    atomic_json(out/'short-comparison.json',dict(baseline=baseline,arms=arms,matched_optimizer_steps=60,
        matched_frame_encodes=600,capacity=capacity(repo),test_accessed=False,
        conclusion='Bounded pilot only; no formal training or final test claim',
        excluded_earlier_comparison='pilot-2 is step60 but pilot-validation-5 used a mutable source after resume and is step61; never treat as matched'))


if __name__=='__main__':main()
