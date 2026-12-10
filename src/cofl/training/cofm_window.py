"""Rolling-window supervision; deployment remains a single-frame RGB-D policy."""
from dataclasses import dataclass
import numpy as np
import torch
from torch import nn
from torch.nn import functional as F
from cofl.runtime.temporal_field import rotation
from cofl.training.cofm_temporal import aligned_world_vectors


@dataclass(frozen=True)
class PoseWindow:
    frame_ids: tuple[int, ...]
    route: str
    house_id: str
    split: str


class WindowIndex:
    """Stride-one windows inside one uninterrupted canonical-teacher route."""
    def __init__(self, data, length=5, stride=1, period_s=.2,
                 max_translation_step_m=.15, max_yaw_step_rad=.35):
        if length not in (2,3,4,5) or stride<1:
            raise ValueError('Supported supervision windows: 2 through 5 frames; positive stride')
        self.length=length;self.stride=stride;self.windows=[];self.boundaries=[];offset=0
        for route in data.manifest['routes']:
            count=route['frames'];cut={0,count};poses=[data.frames[offset+i]['pose'] for i in range(count)]
            for i,pose in enumerate(poses):
                xy=np.asarray(pose['state_xy']);yaw=pose['heading_rad']
                world_goal=xy+np.asarray(pose['goal_ego'])@rotation(yaw).T
                if not np.allclose(world_goal,route['goal'],atol=1e-5,rtol=0):
                    raise ValueError('Pose goal differs from fixed canonical teacher: '+route['directory'])
                if not i:continue
                previous=poses[i-1];dyaw=yaw-previous['heading_rad']
                reason=[]
                if abs(pose['timestamp_s']-previous['timestamp_s']-period_s)>1e-6:reason.append('time discontinuity')
                if pose.get('pose_reset',False) or pose.get('reset',False):reason.append('explicit pose reset')
                if pose.get('episode_id')!=previous.get('episode_id'):reason.append('episode change')
                if np.linalg.norm(xy-previous['state_xy'])>max_translation_step_m:reason.append('translation jump')
                if abs(np.arctan2(np.sin(dyaw),np.cos(dyaw)))>max_yaw_step_rad:reason.append('yaw jump')
                if reason:
                    cut.add(i);self.boundaries.append(dict(route=route['directory'],frame=i,reasons=reason))
            ordered=sorted(cut)
            for begin,end in zip(ordered,ordered[1:]):
                for start in range(begin,end-length+1,stride):
                    self.windows.append(PoseWindow(tuple(range(offset+start,offset+start+length)),
                        route['directory'],route.get('house_id',route['scene_id']),route.get('split','unknown')))
            offset+=count
        training=set(data.train_ids);validation=set(data.validation_ids)
        self.train=[w for w in self.windows if all(i in training for i in w.frame_ids)]
        self.validation=[w for w in self.windows if all(i in validation for i in w.frame_ids)]


def sample_window(data,window,rng,queries=512,anchor_limit=None):
    """Sample real queries only. A track may be visible in any two or more frames."""
    if queries<2:raise ValueError('At least two queries per frame required')
    anchor_limit=queries//2 if anchor_limit is None else anchor_limit
    if not 0<=anchor_limit<=queries:raise ValueError('Invalid anchor query limit')
    labels=[data.frames[i]['labels'] for i in window.frame_ids]
    ids=[np.asarray(v['world_index']) for v in labels]
    if any(len(np.unique(v))!=len(v) for v in ids):raise ValueError('Duplicate world ID within a frame')
    union,counts=np.unique(np.concatenate(ids),return_counts=True)
    eligible=union[counts>=2]
    anchors=np.sort(rng.choice(eligible,min(anchor_limit,len(eligible)),replace=False))
    positions=np.full((len(ids),len(anchors)),-1,dtype=np.int64)
    indices=[];coordinates=np.full((len(ids),len(anchors),2),np.nan)
    for t,(frame_ids,label) in enumerate(zip(ids,labels)):
        _,ia,ib=np.intersect1d(anchors,frame_ids,return_indices=True)
        positions[t,ia]=np.arange(len(ib))
        extra=rng.integers(len(frame_ids),size=queries-len(ib))
        indices.append(np.r_[ib,extra])
        coordinates[t,ia]=label['world_xy'][ib]
    # A reused ID must represent the same physical point, not a local-grid reset.
    if len(anchors):
        visible=positions>=0;first=visible.argmax(0)
        reference=coordinates[first,np.arange(len(anchors))]
        if not np.isfinite(coordinates[visible]).all() or np.abs(coordinates-reference)[visible].max()>1e-6:
            raise ValueError('World ID addresses different positions within a window')
    return dict(frame_ids=window.frame_ids,
        query=np.stack([label['query'][take] for label,take in zip(labels,indices)]),
        target=np.stack([label['field'][take] for label,take in zip(labels,indices)]),
        positions=positions,anchor_world_ids=anchors,
        yaw=np.asarray([data.frames[i]['pose']['heading_rad'] for i in window.frame_ids],np.float32),
        coverage=dict(union_points=len(union),eligible_tracks=len(eligible),sampled_tracks=len(anchors),
            visible_anchor_observations=int((positions>=0).sum()),
            possible_frame_pairs=len(ids)*(len(ids)-1)//2))


def window_temporal_terms(prediction,yaw,target,positions):
    """Mean pair error within each track, then mean over tracks (no L scaling).

    For two fully observed frames this is exactly the existing MSE/cosine loss.
    Missing observations contribute neither a value nor a normalization count.
    """
    world=aligned_world_vectors(prediction,yaw)
    zero=prediction.sum()*0
    k=positions.shape[1]
    if not k:return zero,zero,dict(valid_tracks=0,angular_tracks=0,valid_pair_observations=0,by_lag={})
    safe=positions.clamp_min(0);rows=torch.arange(len(prediction),device=prediction.device)[:,None]
    tracked=world[rows,safe];tracked_target=target[rows,safe]
    visible=positions>=0;valid_direction=torch.linalg.vector_norm(tracked_target,dim=-1)>.01
    a,b=torch.triu_indices(len(prediction),len(prediction),offset=1,device=prediction.device)
    mask=visible[a]&visible[b];angular_mask=mask&valid_direction[a]&valid_direction[b]
    difference=(tracked[a]-tracked[b]).square().mean(-1)
    cosine=1-F.cosine_similarity(tracked[a],tracked[b],dim=-1)
    sums=(difference*mask).sum(0);counts=mask.sum(0)
    angular_sums=(cosine*angular_mask).sum(0);angular_counts=angular_mask.sum(0)
    valid=counts>0;angular_valid=angular_counts>0
    mse=(sums[valid]/counts[valid]).mean() if valid.any() else zero
    angular=(angular_sums[angular_valid]/angular_counts[angular_valid]).mean() if angular_valid.any() else zero
    values=[valid.sum(),angular_valid.sum(),counts.sum()]
    for lag in range(1,len(prediction)):
        same_lag=(b-a)==lag;values.extend([mask[same_lag].sum(),angular_mask[same_lag].sum()])
    numbers=torch.stack(values).detach().cpu().tolist()
    by_lag={lag:dict(possible_pairs=len(prediction)-lag,valid_pair_observations=numbers[3+2*(lag-1)],
                    angular_pair_observations=numbers[4+2*(lag-1)]) for lag in range(1,len(prediction))}
    return mse,angular,dict(valid_tracks=numbers[0],angular_tracks=numbers[1],
        valid_pair_observations=numbers[2],by_lag=by_lag)


def freeze_batch_norm_statistics(model):
    """Same fixed running statistics in BOTH control arms; affine weights train."""
    for module in model.modules():
        if isinstance(module,nn.modules.batchnorm._BatchNorm):module.eval()


class DeterministicAdaptivePool2d(nn.AdaptiveAvgPool2d):
    """Equivalent uniform pooling for DFormer's 224px divisible 7x7 stages.

    CUDA adaptive pooling backward uses atomic accumulation. Uniform disjoint
    average pooling avoids it; no weights or checkpoint/deployment keys change.
    """
    def forward(self,x):
        size=self.output_size if isinstance(self.output_size,tuple) else (self.output_size,)*2
        if any(n%q for n,q in zip(x.shape[-2:],size)):
            raise ValueError('Deterministic pooling requires divisible stage dimensions')
        kernel=tuple(n//q for n,q in zip(x.shape[-2:],size))
        return F.avg_pool2d(x,kernel_size=kernel,stride=kernel)


def deterministic_training_pooling(model):
    for name,child in list(model.named_children()):
        if isinstance(child,nn.AdaptiveAvgPool2d):setattr(model,name,DeterministicAdaptivePool2d(child.output_size))
        else:deterministic_training_pooling(child)


@dataclass(frozen=True)
class FieldLoss:
    """Field-supervision weights. Defaults reproduce the historical loss exactly:
    10 * MSE + 0.1 * (1 - cos) [+ temporal_weight * (10 * temporal MSE + 0.25 * temporal angle)].

    magnitude: weight of the CoFL-S magnitude term mean((|p| - |t|)^2).
    turn_weight: per-query weight 1 + turn_weight * (1 - cos(target, straight-to-goal)) on the field terms
    (flowturn-20261207); queries whose label turns away from the goal direction count more.
    """
    mse: float = 10.
    direction: float = .1
    magnitude: float = 0.
    turn_weight: float = 0.


def query_turn(query,target,goal_ego):
    """1 - cos(label, straight-to-goal) per query; query = (bearing / (pi/4), range / 5 m) in the ego frame."""
    bearing=query[...,0]*np.pi/4;distance=query[...,1]*5.
    xy=torch.stack((distance*torch.cos(bearing),distance*torch.sin(bearing)),-1)
    direction=goal_ego[:,None,:]-xy
    return (1-F.cosine_similarity(target,direction,dim=-1)).clamp_min(0.)


def packed_window_loss(model,data,samples,device,temporal_weight=2.,freeze_bn=True,field_loss=FieldLoss()):
    """One equal-frame-budget forward for several windows, independent images."""
    if freeze_bn:freeze_batch_norm_statistics(model)
    frames=[i for s in samples for i in s['frame_ids']]
    query=torch.as_tensor(np.concatenate([s['query'] for s in samples]),device=device)
    target=torch.as_tensor(np.concatenate([s['target'] for s in samples]),device=device)
    inputs=data.inputs(frames)
    prediction=model(query,**inputs)
    good=torch.linalg.vector_norm(target,dim=-1)>1e-4
    if field_loss.turn_weight:
        weight=1+field_loss.turn_weight*torch.where(good,query_turn(query,target,inputs['goal_ego']),0.)
    else:
        weight=torch.ones(target.shape[:-1],device=target.device)
    weight=weight.detach()
    supervised=(weight*((prediction-target)**2).mean(-1)).sum()/weight.sum()
    magnitude=(weight*(torch.linalg.vector_norm(prediction,dim=-1)-torch.linalg.vector_norm(target,dim=-1))**2).sum()/weight.sum()
    direction=((weight*(1-F.cosine_similarity(prediction,target,dim=-1)))[good].sum()/weight[good].sum()
               if good.any() else prediction.sum()*0)
    vector_sum=prediction.sum()*0;angular_sum=prediction.sum()*0;vector_count=angular_count=0
    offset=0;coverage=[]
    for sample in samples:
        length=len(sample['frame_ids']);sl=slice(offset,offset+length)
        mse,angle,stats=window_temporal_terms(prediction[sl],torch.as_tensor(sample['yaw'],device=device),
            target[sl],torch.as_tensor(sample['positions'],device=device))
        vector_sum=vector_sum+mse*stats['valid_tracks'];vector_count+=stats['valid_tracks']
        angular_sum=angular_sum+angle*stats['angular_tracks'];angular_count+=stats['angular_tracks']
        coverage.append(dict(**sample['coverage'],**stats));offset+=length
    temporal=vector_sum/max(vector_count,1);temporal_angle=angular_sum/max(angular_count,1)
    loss=(field_loss.mse*supervised+field_loss.direction*direction+field_loss.magnitude*magnitude
          +temporal_weight*(10*temporal+.25*temporal_angle))
    return loss,dict(supervised=supervised,direction=direction,magnitude=magnitude,temporal=temporal,
        temporal_angular=temporal_angle,valid_tracks=vector_count,angular_tracks=angular_count,
        frame_encodes=len(frames),coverage=coverage,
        temporal_measured=vector_count>0,angular_measured=angular_count>0)


def backward_window_batch(model,data,samples,device,temporal_weight=2.,field_loss=FieldLoss()):
    """Exact global normalization, with only one window's activations in memory.

    Both arms use the same effective frame budget and one optimizer update.
    Fixed BN statistics and zero dropout make window microbatching separable.
    """
    totals=dict(components=0,directions=0,tracks=0,angular_tracks=0)
    sizes=[]
    for sample in samples:
        p=sample['positions'];visible=p>=0;target=sample['target']
        tracks=p.shape[1]
        if tracks:
            rows=np.arange(len(p))[:,None]
            nonterminal=np.linalg.norm(target[rows,np.maximum(p,0)],axis=-1)>.01
            angular_tracks=int(((visible&nonterminal).sum(0)>=2).sum())
        else:angular_tracks=0
        counts=dict(components=target.size,directions=int((np.linalg.norm(target,axis=-1)>1e-4).sum()),
                    tracks=tracks,angular_tracks=angular_tracks)
        sizes.append(counts)
        for key,value in counts.items():totals[key]+=value
    values=dict(loss=0.,supervised=0.,direction=0.,magnitude=0.,temporal=0.,temporal_angular=0.)
    coverage=[]
    for sample,counts in zip(samples,sizes):
        _,item=packed_window_loss(model,data,[sample],device,temporal_weight,field_loss=field_loss)
        if item['valid_tracks']!=counts['tracks'] or item['angular_tracks']!=counts['angular_tracks']:
            raise ValueError('CPU/GPU observation-mask disagreement')
        supervised=item['supervised']*counts['components']/max(totals['components'],1)
        direction=item['direction']*counts['directions']/max(totals['directions'],1)
        magnitude=item['magnitude']*counts['components']/max(totals['components'],1)
        temporal=item['temporal']*counts['tracks']/max(totals['tracks'],1)
        angular=item['temporal_angular']*counts['angular_tracks']/max(totals['angular_tracks'],1)
        loss=(field_loss.mse*supervised+field_loss.direction*direction+field_loss.magnitude*magnitude
              +temporal_weight*(10*temporal+.25*angular))
        if not torch.isfinite(loss):raise RuntimeError('Nonfinite window loss')
        loss.backward()
        for key,value in dict(loss=loss,supervised=supervised,direction=direction,magnitude=magnitude,temporal=temporal,temporal_angular=angular).items():
            values[key]+=float(value.detach())
        coverage.extend(item['coverage'])
    # Zero is a masked contribution to optimization, not a measured zero error.
    if not totals['tracks']:values['temporal']=None
    if not totals['angular_tracks']:values['temporal_angular']=None
    values.update(valid_tracks=totals['tracks'],angular_tracks=totals['angular_tracks'],
                  frame_encodes=sum(len(s['frame_ids']) for s in samples),coverage=coverage)
    return values
