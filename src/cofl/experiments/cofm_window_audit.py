"""Inspect rolling-window validity and teacher equivariance without training."""
import argparse,hashlib,json
from collections import Counter
from pathlib import Path
import numpy as np
from cofl.training.cofm_temporal import SequenceData
from cofl.training.cofm_window import WindowIndex,sample_window
from cofl.runtime.temporal_field import world_vectors
from cofl.experiments.cofm_long_train import atomic_json


def audit(dataset,output):
    data=SequenceData(dataset,'cpu');rng=np.random.default_rng(20261125);summaries={}
    for length in [2,3,5]:
        index=WindowIndex(data,length);chosen=[]
        for split,windows in [('train',index.train),('validation',index.validation)]:
            houses=sorted({w.house_id for w in windows})
            for house in houses:
                pool=[w for w in windows if w.house_id==house]
                chosen.extend(pool[i] for i in np.linspace(0,len(pool)-1,min(3,len(pool)),dtype=int))
        by_lag=Counter();multiplicity=Counter();max_difference=0.;empty=0;observations=0
        for window in chosen:
            sample=sample_window(data,window,rng);positions=sample['positions'];visible=positions>=0
            multiplicity.update(map(int,visible.sum(0)));observations+=int(visible.sum())
            if not positions.shape[1]:empty+=1;continue
            field=np.stack([world_vectors(sample['target'][t,np.maximum(positions[t],0)],sample['yaw'][t]) for t in range(length)])
            for a in range(length):
                for b in range(a+1,length):
                    mask=visible[a]&visible[b];by_lag[b-a]+=int(mask.sum())
                    if mask.any():max_difference=max(max_difference,float(np.abs(field[a,mask]-field[b,mask]).max()))
        if max_difference>1e-5:raise ValueError('Canonical teacher changes with camera observation')
        summaries[str(length)]=dict(train_windows=len(index.train),validation_windows=len(index.validation),
            windows_by_train_house=dict(Counter(w.house_id for w in index.train)),
            windows_by_validation_house=dict(Counter(w.house_id for w in index.validation)),
            discontinuities=index.boundaries,audited_windows=len(chosen),empty_sampled_windows=empty,
            sampled_track_observation_histogram=dict(multiplicity),sampled_observations=observations,
            sampled_matched_points_by_lag_frames=dict(by_lag),canonical_teacher_max_abs_world_difference=max_difference,
            frame_encodes_per_complete_window_epoch=len(index.train)*length)
    result=dict(dataset=str(Path(dataset).resolve()),manifest_sha256=hashlib.sha256(Path(dataset,'dataset.json').read_bytes()).hexdigest(),
        splits='train/validation only; test houses excluded',period_s=.2,stride=1,window_summaries=summaries,
        no_training=True,teacher_inputs_unchanged=True)
    atomic_json(output,result);print(json.dumps(result),flush=True);return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--dataset',type=Path,required=True);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();args.output.parent.mkdir(parents=True,exist_ok=True);audit(args.dataset,args.output)
