from types import SimpleNamespace
import numpy as np
import torch
from cofl.training.cofm_window import PoseWindow,sample_window
from cofl.training.cofm_window import window_temporal_terms
from cofl.training.cofm_near_query import sample_near_window


def data_and_window():
    frames=[]
    for t in range(5):
        ids=np.r_[np.arange(16),100] if t in [1,2] else np.arange(16)
        labels=dict(world_index=ids,world_xy=np.stack([ids,np.zeros(len(ids))],-1),
                    query=np.tile([0.,.2],(len(ids),1)).astype(np.float32),
                    field=np.tile([.2,0.],(len(ids),1)).astype(np.float32))
        frames.append(dict(labels=labels,pose={'heading_rad':0.}))
    return SimpleNamespace(frames=frames),PoseWindow(tuple(range(5)),'route','house','train')


def overlay(i):
    return dict(query=np.array([[0.,.02]],np.float32),field=np.array([[.01,0]],np.float32),
                world_index=np.array([100 if i==0 else 500+i]),source_visible=np.array([False]))


def test_hidden_near_target_cannot_become_temporal_observation():
    data,window=data_and_window();r0=np.random.default_rng(4);r1=np.random.default_rng(4)
    old=sample_window(data,window,r0,64)
    new=sample_near_window(data,window,r1,np.random.default_rng(5),overlay,64,.25)
    assert np.array_equal(old['positions'],new['positions'])
    assert np.array_equal(old['anchor_world_ids'],new['anchor_world_ids'])
    k=np.flatnonzero(new['anchor_world_ids']==100)[0]
    assert new['positions'][0,k]==-1 and new['positions'][1,k]>=0 and new['positions'][2,k]>=0
    assert new['query'].shape==(5,64,2) and np.all(new['query'][:,-16:,1]==np.float32(.02))
    assert new['coverage']['near_hidden_queries']==80
    assert new['coverage']['near_temporal_observations_added']==0
    assert r0.bit_generator.state==r1.bit_generator.state
    for t in range(5):
        positions=new['positions'][t];valid=positions>=0
        assert np.array_equal(old['target'][t,positions[valid]],new['target'][t,positions[valid]])


def test_zero_fraction_is_exact_original_sample_without_overlay_access():
    data,window=data_and_window()
    old=sample_window(data,window,np.random.default_rng(2),64)
    def forbidden(i):raise AssertionError('No overlay access in original control')
    new=sample_near_window(data,window,np.random.default_rng(2),np.random.default_rng(3),forbidden,64,0)
    for key in ['query','target','positions','anchor_world_ids']:assert np.array_equal(old[key],new[key])


def test_hidden_replacement_slots_receive_no_temporal_gradient():
    data,window=data_and_window()
    sample=sample_near_window(data,window,np.random.default_rng(1),np.random.default_rng(2),overlay,64,.25)
    # This is a tensor-loss test, no network, optimizer or parameter update.
    prediction=torch.randn(5,64,2,requires_grad=True)
    mse,angular,stats=window_temporal_terms(prediction,torch.zeros(5),
        torch.tensor(sample['target']),torch.tensor(sample['positions']))
    (mse+angular).backward()
    assert stats['valid_tracks']>0 and prediction.grad[:,:32].abs().sum()>0
    assert torch.equal(prediction.grad[:,-16:],torch.zeros_like(prediction.grad[:,-16:]))
