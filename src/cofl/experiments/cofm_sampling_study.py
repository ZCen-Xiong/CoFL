"""Matched-pair-order online short ablation; all decisions use validation houses."""
import argparse,json,subprocess
from pathlib import Path
from cofl.experiments.cofm_screen import ROOT
from cofl.experiments.cofm_long_train import atomic_json


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True);a=p.parse_args()
 root=a.root.resolve();plan=json.loads((root/'query-study-plan.json').read_text());results={};folders={}
 for name,fraction in [('uniform',0.),('near-half',.5)]:
  output=root/('query-study-'+name);folders[name]=output
  command=[str(ROOT/'.venv/bin/python'),'-u','-m','cofl.experiments.cofm_long_train',
   '--dataset',plan['dataset'],'--initial',plan['initial'],'--output',str(output),
   '--epochs',str(plan['epochs']),'--hours','.15','--benchmark','--validate-every','1',
   '--near-fraction',str(fraction),'--near-radius-m','1.5','--query-seed',str(plan['query_seed']),
   '--wandb-mode','online','--wandb-entity','zicenxiong42-the-university-of-tokyo']
  if not (output/'benchmark.json').exists():subprocess.run(command,check=True)
  evaluation=root/('query-study-evaluation-'+name)
  if not (evaluation/'evaluation.json').exists():subprocess.run([
   str(ROOT/'.venv/bin/python'),'-u','-m','cofl.experiments.cofm_multiscene_evaluate',
   '--dataset',plan['dataset'],'--checkpoint',str(output/'policy-last.pt'),
   '--output',str(evaluation),'--split','validation','--no-planning'],check=True)
  results[name]=json.loads((evaluation/'evaluation.json').read_text())
 uniform,near=results['uniform'],results['near-half']
 status={n:json.loads((f/'status.json').read_text()) for n,f in folders.items()}
 configs={n:json.loads((f/'config.json').read_text()) for n,f in folders.items()}
 orders={n:[json.loads(line) for line in (f/'epoch-orders.jsonl').read_text().splitlines()] for n,f in folders.items()}
 matched=orders['uniform']==orders['near-half'] and status['uniform']['step']==status['near-half']['step']
 if not matched:raise RuntimeError('Study invalid: pair orders or update counts differ')
 if configs['uniform']['dataset_manifest_sha256']!=configs['near-half']['dataset_manifest_sha256']:raise RuntimeError('Study data mismatch')
 keys=['aligned_pair_angle_mean_deg','aligned_pair_angle_p95_deg','aligned_pair_rmse']
 local={k:near['near_gap'][k]/uniform['near_gap'][k] for k in keys}
 global_ratio={k:near[k]/uniform[k] for k in keys}
 global_ratio['heldout_field_rmse']=near['heldout_field_rmse']/uniform['heldout_field_rmse']
 house_ratios={h:near['by_house'][h]['near_gap']['aligned_pair_angle_mean_deg']/v['near_gap']['aligned_pair_angle_mean_deg'] for h,v in uniform['by_house'].items()}
 accepted=all(v<=.95 for v in local.values()) and all(v<=1.1 for v in global_ratio.values()) and all(v<=1.15 for v in house_ratios.values())
 result=dict(plan=plan,matched_pair_orders=matched,updates=status['uniform']['step'],local_ratios=local,
  global_ratios=global_ratio,house_local_angle_ratios=house_ratios,accepted=accepted,
  selected_near_fraction=.5 if accepted else 0.,
  wandb={n:json.loads((f/'wandb-run.json').read_text()) for n,f in folders.items()},
  evaluation=results,selection_scope='Validation only; test houses were not loaded')
 atomic_json(root/'query-study-results.json',result)
 print(json.dumps({k:v for k,v in result.items() if k!='evaluation'}),flush=True)


if __name__=='__main__':main()
