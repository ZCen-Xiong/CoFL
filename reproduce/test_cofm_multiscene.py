"""House identity, data leakage and reserved-test loader contracts."""
import json
import re
import numpy as np
import pytest
from cofl.experiments.cofm_multiscene_collect import house_split,studio_scene_id
from cofl.training.cofm_temporal import SequenceData,stratified_indices
from cofl.experiments.cofm_screen import classify_width_probe,PROBE_ANGLES,PROBE_LOCAL
from cofl.generation.matterport_worker import cached_topdown
from cofl.experiments.cofm_multiscene_evaluate import near_gap_metrics
from types import SimpleNamespace


def test_original_house_id_is_separate_from_studio_key():
    assert re.fullmatch(r'[a-z][a-z0-9_-]{0,63}',studio_scene_id('17DRP5sb8fy',2))
    assert studio_scene_id('17DRP5sb8fy',2)!=studio_scene_id('17DRP5sb8fy',3)
    assert house_split('17DRP5sb8fy')=='train'


def make_manifest(tmp_path):
    routes=[]
    for i,split in enumerate(['train','validation','test']):
        folder=tmp_path/str(i);folder.mkdir()
        (folder/'poses.json').write_text(json.dumps([{},{}]))
        for frame in range(2):np.savez(folder/f'{frame:06d}-field.npz',world_index=np.arange(20))
        routes.append(dict(house_id=str(i),scene_id='house-'+str(i),directory=str(i),split=split,frames=2))
    manifest=dict(format='cofm_temporal_rgbd_v1',routes=routes)
    (tmp_path/'dataset.json').write_text(json.dumps(manifest));return manifest


def test_test_house_excluded_from_training_and_explicitly_evaluated(tmp_path):
    make_manifest(tmp_path)
    data=SequenceData(tmp_path,'cpu')
    assert len(data.frames)==4 and data.train_ids==[0,1] and data.validation_ids==[2,3]
    assert len(data.train_pairs)==1
    held=SequenceData(tmp_path,'cpu',evaluation_split='test')
    assert len(held.frames)==2 and not held.train_ids and held.validation_ids==[0,1]
    assert held.manifest['routes'][0]['source_split']=='test'
    validation=SequenceData(tmp_path,'cpu',evaluation_split='validation')
    assert len(validation.frames)==2 and not validation.train_ids
    assert {r['house_id'] for r in validation.manifest['routes']}=={'1'}


def test_same_house_cannot_cross_splits(tmp_path):
    manifest=make_manifest(tmp_path)
    manifest['routes'][2]['house_id']='0'
    (tmp_path/'dataset.json').write_text(json.dumps(manifest))
    with pytest.raises(ValueError,match='House leakage'):SequenceData(tmp_path,'cpu')


def test_large_validation_evaluation_retains_every_shared_world_point(tmp_path):
    manifest=make_manifest(tmp_path);folder=tmp_path/'1'
    manifest['routes'][1]['frames']=130
    (folder/'poses.json').write_text(json.dumps([{}]*130))
    for i in range(130):np.savez(folder/f'{i:06d}-field.npz',world_index=np.arange(3000))
    (tmp_path/'dataset.json').write_text(json.dumps(manifest))
    training=SequenceData(tmp_path,'cpu')
    assert len(next(p for p in training.pairs if p[0]==2)[2])==2048
    evaluation=SequenceData(tmp_path,'cpu',evaluation_split='validation')
    assert len(evaluation.frames)==130 and len(evaluation.pairs)==129
    assert all(len(p[2])==3000 for p in evaluation.pairs)


def test_real_disocclusion_is_recorded_without_hallucinated_point_matches(tmp_path):
    manifest=make_manifest(tmp_path);folder=tmp_path/'1'
    manifest['routes'][1]['frames']=4;(folder/'poses.json').write_text(json.dumps([{}]*4))
    for i in range(4):np.savez(folder/f'{i:06d}-field.npz',world_index=np.arange(20)+(20 if i>=2 else 0))
    (tmp_path/'dataset.json').write_text(json.dumps(manifest))
    data=SequenceData(tmp_path,'cpu',evaluation_split='validation')
    assert len(data.frames)==4 and len(data.pairs)==2
    assert data.unpaired_transitions==[dict(route='1',frames=[1,2],shared_world_points=0)]
    assert {(p[0],p[1]) for p in data.pairs}=={(0,1),(2,3)}


def parallel_wall_depths(width,rotation=.0,near_side=.02):
    theta=np.pi/2+PROBE_ANGLES[:,None,None]+np.array([0,np.pi])[None,:,None]+PROBE_LOCAL
    projection=np.cos(theta-(np.pi/2+rotation))
    distances=np.where(projection>0,near_side,width-near_side)/np.maximum(np.abs(projection),1e-10)
    return np.broadcast_to(np.minimum(distances,3.),(5,*distances.shape)).copy()


def test_true_width_when_camera_is_2cm_from_wall_and_path_is_oblique():
    measured=classify_width_probe(parallel_wall_depths(.75,np.deg2rad(30)),0.)
    assert measured['measured_width_m']==pytest.approx(.75)
    assert measured['width_bucket']=='65-85cm'
    assert measured['normal_offset_deg']==pytest.approx(30.)


def test_slant_cannot_promote_55cm_gap_into_65_85cm_band():
    # At 45 degrees, .55/cos(45) is .778m: the old single-angle probe would accept it.
    assert classify_width_probe(parallel_wall_depths(.55,np.pi/4),0.) is None
    assert classify_width_probe(parallel_wall_depths(.95,np.deg2rad(-20)),0.)['width_bucket']=='85-110cm'


def test_narrower_nearby_section_and_missing_surfaces_are_rejected():
    depths=parallel_wall_depths(.75)
    depths[3:]=parallel_wall_depths(.50)[3:]
    assert classify_width_probe(depths,0.) is None
    assert classify_width_probe(np.zeros_like(depths),0.) is None
    assert classify_width_probe(np.full_like(depths,3.),0.) is None


def test_two_perpendicular_corner_walls_do_not_form_a_narrow_door():
    theta=np.pi/2+PROBE_ANGLES[:,None,None]+np.array([0,np.pi])[None,:,None]+PROBE_LOCAL
    dx,dy=np.cos(theta),np.sin(theta)
    tx=np.where(dx<0,-.02/np.minimum(dx,-1e-12),3.)
    ty=np.where(dy<0,-.50/np.minimum(dy,-1e-12),3.)
    distances=np.minimum(tx,ty)
    # An oblique ray spans ~.74m between these unrelated perpendicular walls.
    assert classify_width_probe(np.broadcast_to(distances,(5,*distances.shape)),0.) is None


def test_full_floor_cache_is_reused_but_not_across_floors_or_changed_assets(tmp_path):
    class Pathfinder:
        calls=0
        def get_topdown_view(self,resolution,floor,eps):
            self.calls+=1;return np.array([[floor==0,True],[False,True]])
        def get_bounds(self):return [[-2,0,-1],[2,3,1]]
    p=Pathfinder();cache=tmp_path/'house.navmesh';signature={'source_mtime':1}
    original,bounds=cached_topdown(p,cache,signature,.01,0.,.1)
    reused,reused_bounds=cached_topdown(p,cache,signature,.01,0.,.1)
    assert p.calls==1
    np.testing.assert_array_equal(original,reused);np.testing.assert_array_equal(bounds,reused_bounds)
    changed,_=cached_topdown(p,cache,signature,.01,3.,.1)
    assert p.calls==2 and not changed[0,0]
    cached_topdown(p,cache,{'source_mtime':2},.01,0.,.1)
    assert p.calls==3


def test_near_gap_score_uses_world_alignment_and_excludes_far_query():
    data=SimpleNamespace(manifest={'routes':[dict(frames=2,measured_gap_point_fine_xy=[0.,0.])]},
        frames=[{'labels':{'world_xy':np.array([[.1,0.],[5.,0.]])},'pose':{'heading_rad':0.}},
                {'pose':{'heading_rad':np.pi/2}}],
        pairs=[(0,1,np.array([0,1]),np.array([0,1]))])
    prediction=[np.array([[1.,0.],[1.,0.]]),np.array([[0.,-1.],[1.,0.]])]
    result=near_gap_metrics(data,prediction,radius=.75)
    assert result['world_pair_count']==1 and result['frames_with_pair_support']==2
    assert result['aligned_pair_rmse']<1e-10
    assert result['aligned_pair_angle_mean_deg']==pytest.approx(0.)


def test_query_stratification_preserves_near_and_uniform_components():
    rng=np.random.default_rng(9);near=np.zeros(1000,bool);near[:10]=True
    indices=stratified_indices(rng,1000,512,near,.5)
    assert len(indices)==512 and near[indices].sum()>=256
    assert np.any(~near[indices])
    assert len(stratified_indices(rng,100,512,np.zeros(100,bool),.5))==512
