from dataclasses import asdict
import copy,json,gzip
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from PIL import Image
from cofl.experiments import cofm_feedback_audit as a
from cofl.simulation.amb import AmbState


def fixture(tmp_path,monkeypatch,split='test'):
    monkeypatch.setattr(a,'matched_world',lambda _:SimpleNamespace(raster=SimpleNamespace(point_clearance=lambda x,y:np.ones(np.broadcast(x,y).shape)*10)))
    monkeypatch.setattr(a,'observation_audit',lambda *args:dict(checked=True,terminal_goal_without_RGBD=False,issues=[]))
    states=[AmbState(float(x),0) for x in np.linspace(-1,1,51)]
    case=dict(id='c',house_id='h',split=split,goal=[1,0],initial_amb={'state':asdict(states[0])},coverage=dict(gap_center=[0,0],gap_axis=[1,0],allowed_lateral_radius_m=.4))
    episodes=[]
    for mode in ['A','B']:
        rows=[]
        for i,s in enumerate(states):
            row=dict(step=i,timestamp_s=i*.2,state=asdict(s),method_s=.01)
            if i+1<len(states):row.update(executed_state=asdict(states[i+1]),proposed_state=asdict(states[i+1]))
            rows.append(row)
        episodes.append(dict(case='c',house_id='h',split=split,mode=mode,method='reference_teacher',controller='amb',status='goal_reached',reached_goal=True,records=rows,travel_m=2.,final_state=asdict(states[-1]),final_goal_distance_m=0.))
    c=tmp_path/'cases.json';r=tmp_path/'results.json';c.write_text(json.dumps({'cases':[case]}));r.write_text(json.dumps(dict(protocol=dict(methods=['reference_teacher'],goal_tolerance_m=.1),episodes=episodes)))
    return c,r,case,episodes

def save(r,episodes):
    value=json.load(open(r));value['episodes']=episodes;r.write_text(json.dumps(value))

def test_test_split_reports_passage_without_training_authorization_and_missing_latency_null(tmp_path,monkeypatch):
    c,r,_,_=fixture(tmp_path,monkeypatch);out=a.audit(r,c)
    assert out['complete'] and out['audit_passed'] and out['navigation_and_fullbody_successes']==2
    assert not out['training_allowed'] and out['test_results_cannot_authorize_training']
    p=out['proofs'][0];assert p['missing_planner_timing_count']==51 and p['provider_plus_planner_s']['mean'] is None
    assert p['physical_identity']['virtual_reference_all4_identity_jump_m']['mean'] is None

def test_duplicate_cannot_replace_missing_requested_tuple(tmp_path,monkeypatch):
    c,r,_,es=fixture(tmp_path,monkeypatch);save(r,[es[0],copy.deepcopy(es[0])]);out=a.audit(r,c)
    assert not out['complete'] and out['duplicate_keys'] and out['missing_keys']

def test_unobserved_provider_and_nonterminal_do_not_become_zero_error(tmp_path,monkeypatch):
    c,r,_,_=fixture(tmp_path,monkeypatch);d=json.load(open(r));d['protocol']['methods'].append('neural');d['episodes'][0]['status']='deadline';r.write_text(json.dumps(d));out=a.audit(r,c)
    assert not out['complete'] and len(out['missing_keys'])==2 and out['nonterminal_or_unknown_status']

def test_plane_pass_and_navigation_are_independent(tmp_path,monkeypatch):
    c,r,case,es=fixture(tmp_path,monkeypatch);case['goal']=[3,0];c.write_text(json.dumps({'cases':[case]}))
    for e in es:e.update(status='step_limit',reached_goal=False,final_goal_distance_m=2.)
    save(r,es);out=a.audit(r,c);assert out['audit_passed'] and out['fullbody_plane_passes']==2 and out['navigation_successes']==0

def test_feedback_clock_and_final_state_corruption_are_detected(tmp_path,monkeypatch):
    c,r,_,es=fixture(tmp_path,monkeypatch);es[0]['records'][1]['state']['x']=99;es[0]['records'][2]['timestamp_s']=9.;es[1]['final_state']['x']=2;save(r,es)
    out=a.audit(r,c);assert not out['audit_passed'];errors=str(out['proofs']);assert 'feedback discontinuity' in errors and 'Clock/step' in errors and 'Final actual state' in errors

def test_actual_q_rate_limit_and_unselected_arm_collision_are_detected(tmp_path,monkeypatch):
    c,r,_,es=fixture(tmp_path,monkeypatch);es[0]['records'][0]['executed_state']['q']=.04;save(r,es)
    out=a.audit(r,c);assert 'Execution rate limit' in str(out['proofs'])
    monkeypatch.setattr(a,'matched_world',lambda _:SimpleNamespace(raster=SimpleNamespace(point_clearance=lambda x,y:np.sqrt(x*x+(y-.3)**2)-.005)))
    out=a.audit(r,c);assert 'swept clearance below2cm' in str(out['proofs'])

def test_requested_subset_modes_has_exact_denominator(tmp_path,monkeypatch):
    c,r,_,_=fixture(tmp_path,monkeypatch);out=a.audit(r,c,max_cases=1,modes=('B',))
    assert out['complete'] and out['expected_episodes']==1 and out['ignored_other_case_or_mode_episodes']==1


def test_real_observation_override_gzip_and_camera_pose(tmp_path):
    folder=tmp_path/'actual-prefix-frame';folder.mkdir();s=AmbState(1,2,.3);camera=a.G.camera_pose(s);h=camera['heading_rad'];metadata=tmp_path/'scene.json';metadata.write_text(json.dumps({'raster':dict(origin_x=.5,origin_y=-.2,floor_y=1.)}))
    request=[dict(position_habitat=[-(s.y-.2),1.2,-(s.x+.5)],rotation_xyzw_habitat=[0,np.sin(h/2),0,np.cos(h/2)])];(folder/'requested-poses.json').write_text(json.dumps(request));Image.fromarray(np.zeros((3,4,3),dtype=np.uint8)).save(folder/'000000-rgb.png')
    for name,arr in [('depth',np.ones((3,4),dtype=np.float32)),('valid',np.ones((3,4),dtype=bool))]:
        p=folder/f'000000-{name}.npy';np.save(p,arr);p.with_suffix('.npy.gz').write_bytes(gzip.compress(p.read_bytes()));p.unlink()
    row=dict(step=0,state=asdict(s),camera=camera,render_s=.1,observation_frame_directory=str(folder));case=dict(goal=[8,0],scene_manifest=str(metadata));episode=dict(case='c',method='neural',mode='B')
    out=a.observation_audit(row,case,episode,tmp_path/'unrelated',.1);assert out['checked'] and not out['issues']
    request[0]['position_habitat'][1]=1.4;(folder/'requested-poses.json').write_text(json.dumps(request));assert a.observation_audit(row,case,episode,tmp_path,.1)['issues']

def test_terminal_goal_without_render_is_missing_not_reused(tmp_path):
    s=AmbState(0,0);row=dict(step=5,state=asdict(s));case=dict(goal=[0,0]);episode=dict(case='c',method='neural',mode='B');v=a.observation_audit(row,case,episode,tmp_path,.1)
    assert v['terminal_goal_without_RGBD'] and not v['checked'] and not v['issues']
    row['executed_state']=asdict(s);assert a.observation_audit(row,case,episode,tmp_path,.1)['issues']

def test_empty_modes_and_wrong_geometry_cannot_get_an_empty_green_audit(tmp_path,monkeypatch):
    import pytest
    c,r,_,_=fixture(tmp_path,monkeypatch)
    with pytest.raises(ValueError):a.audit(r,c,modes=())
    d=json.load(open(r));d['protocol']['geometry']=a.G.description();d['protocol']['geometry']['parameters']['body_radius_m']=.01;r.write_text(json.dumps(d))
    with pytest.raises(ValueError,match='geometry differs'):a.audit(r,c)
