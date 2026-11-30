"""Control the effect of stored-label sparsity on unchanged endpoint planners."""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
import torch
from cofl.models.cofm import CofMPolicy
from cofl.training.cofm_temporal import SequenceData,predict_all
from cofl.experiments.cofm_temporal import replay
from cofl.experiments.cofm_reference_eval import dense_visible_fields,reference_join_metrics,attach_pipeline_timing,reference_subset
from cofl.experiments.cofm_long_train import atomic_json


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True)
    p.add_argument('--checkpoint',type=Path);p.add_argument('--dataset',type=Path)
    p.add_argument('--radius-m',type=float,default=2.);p.add_argument('--first-route-per-house',action='store_true')
    p.add_argument('--output-name',default='reference-support-study');a=p.parse_args();root=a.root.resolve();torch.set_num_threads(4)
    checkpoint=a.checkpoint or root/'validation-after-one-epoch/evaluated-policy.pt'
    model=CofMPolicy.load(checkpoint).cuda().eval()
    dataset=a.dataset or root/'pilot-v2-dataset'
    data=SequenceData(dataset,'cuda',model.config.image_size,evaluation_split='validation')
    if a.first_route_per_house:data=reference_subset(data)
    output=root/a.output_name;output.mkdir(exist_ok=True)
    sparse=predict_all(model,data,output/'sparse-predictions')
    dense,teacher_dense,model_dense,timings=dense_visible_fields(data,model,radius_m=a.radius_m)
    common_prediction_delta=0.
    for i,frame in enumerate(data.frames):
        _,ia,ib=np.intersect1d(frame['labels']['world_index'],dense.frames[i]['labels']['world_index'],return_indices=True)
        if len(ia):common_prediction_delta=max(common_prediction_delta,float(abs(sparse[i][ia]-model_dense[i][ib]).max()))
    atomic_json(output/'dense-query-timing.json',timings);results={}
    for support,view,teacher,fields in [('stored-sparse',data,[f['labels']['field'] for f in data.frames],sparse),
                                     ('dense-visible',dense,teacher_dense,model_dense)]:
        for name,vectors in [('teacher',teacher),('trained',fields)]:
            for mode in ['A','B']:
                summary,records=replay(view,vectors,continuous=mode=='A')
                summary['independent_endpoint_joins']=reference_join_metrics(records)
                if support=='dense-visible':attach_pipeline_timing(summary,records,timings,include_model=name=='trained')
                key=support+'_'+name+'_'+mode;results[key]=summary
                atomic_json(output/(key+'-references.json'),records)
                print(json.dumps(dict(case=key,feasible_frames=summary['feasible_frames'],frames=summary['frames'],joins=summary['independent_endpoint_joins'])),flush=True)
    report=dict(checkpoint=str(checkpoint),checkpoint_sha256=hashlib.sha256(checkpoint.read_bytes()).hexdigest(),
        dataset_sha256=hashlib.sha256((dataset/'dataset.json').read_bytes()).hexdigest(),
        evaluation_split='validation only; no reserved test-house data',frames=len(data.frames),
        evaluation_routes=[r['directory'] for r in data.manifest['routes']],evaluation_houses=sorted({r['house_id'] for r in data.manifest['routes']}),
        common_query_prediction_max_abs_delta=common_prediction_delta,
        dense_query_radius_m=a.radius_m,model_query_normalization='r/5 unchanged',
        control='Identical RGB-D, weights, poses, planner rates, span limits, point/chord checks and visibility mask; only requested query support differs',
        limitations='Offline ground-truth reachable raster and recorded depth; no flight or full AMB collision guarantee',results=results)
    atomic_json(output/'comparison.json',report)


if __name__=='__main__':main()
