"""Read-only full-AMB feedback/geometry/observation audit, never a training gate."""
import argparse,gzip,hashlib,io,json
from pathlib import Path
from collections import Counter
import numpy as np
from PIL import Image
from cofl.experiments.cofm_research_bounded_adapters import matched_world
from cofl.experiments.cofm_closed_cached_audit import episode_audit,describe
from cofl.simulation.amb import AmbGeometry,AmbState,clearance_report,transition_clearance_report,wrap_angle

NONTERMINAL={'deadline','capacity_reserve','running','pending','interrupted'}
TERMINAL={'goal_reached','step_limit','no_feasible_pair','collision_risk_proposed','local_goal_unavailable','field_support_missing','field_zero','no_safe_supported_primitive','no_supported_action','no_safe_action'}
G=AmbGeometry(arm1_axis_offset_rad=np.pi/4)
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def state_error(a,b):return max(abs(a.x-b.x),abs(a.y-b.y),abs(wrap_angle(a.yaw-b.yaw)),abs(a.q-b.q))
def array(p):
    if p.exists():return np.load(p,allow_pickle=False)
    return np.load(io.BytesIO(gzip.decompress(p.with_suffix(p.suffix+'.gz').read_bytes())),allow_pickle=False)

def observation_audit(row,case,episode,results_root,goal_tolerance):
    folder=Path(row['observation_frame_directory']) if row.get('observation_frame_directory') else results_root/(episode['case']+'-'+episode['method']+'-'+episode['mode'])/f'frame-{row["step"]:04d}'
    rendered='render_s' in row;executed='executed_state' in row
    if not folder.exists():
        terminal_goal=not rendered and not executed and np.linalg.norm(AmbState(**row['state']).xy-np.asarray(case['goal']))<=goal_tolerance+1e-7
        return dict(folder=str(folder),checked=False,terminal_goal_without_RGBD=bool(terminal_goal),issues=['Rendered/executed step lacks observation folder'] if rendered or executed else [],unmeasured=True)
    issues=[];s=AmbState(**row['state']);camera=G.camera_pose(s)
    try:
        meta=json.load(open(case['scene_manifest']))['raster'];requests=json.load(open(folder/'requested-poses.json'))
        expected=np.array([-(s.y+meta['origin_y']),meta['floor_y']+.2,-(s.x+meta['origin_x'])]);actual=np.asarray(requests[0]['position_habitat']);yaw=camera['heading_rad'];q=np.array([0,np.sin(yaw/2),0,np.cos(yaw/2)]);aq=np.asarray(requests[0]['rotation_xyzw_habitat'])
        if actual.shape!=(3,) or not np.allclose(actual,expected,rtol=0,atol=1e-8):issues.append('Requested position differs from actual feedback camera')
        if aq.shape!=(4,) or min(np.linalg.norm(aq-q),np.linalg.norm(aq+q))>1e-8:issues.append('Requested camera yaw differs from body+45degrees')
        if 'camera' not in row or abs(wrap_angle(row['camera']['heading_rad']-yaw))>1e-8:issues.append('Row camera heading missing/mismatched')
        with Image.open(folder/'000000-rgb.png') as image:size=image.size
        depth=array(folder/'000000-depth.npy');valid=array(folder/'000000-valid.npy')
        if depth.shape!=valid.shape or depth.shape!=(size[1],size[0]) or valid.dtype!=bool or not np.isfinite(depth[valid]).all():issues.append('RGBD shape/validity mismatch')
    except (OSError,ValueError,KeyError,IndexError,TypeError) as error:issues.append('Observation verification failed: '+repr(error))
    return dict(folder=str(folder),checked=True,terminal_goal_without_RGBD=False,issues=issues,unmeasured=False)

def plane_audit(states,coverage,G=G):
    if not coverage:return dict(measured=False,full_proxy_candidate_plane_pass=None,reason='No declared candidate plane')
    plane=np.asarray(coverage['gap_center'],float);axis=np.asarray(coverage['gap_axis'],float)
    if plane.shape!=(2,) or not np.isfinite(plane).all() or axis.shape!=(2,) or not np.isfinite(axis).all() or np.linalg.norm(axis)<=0:raise ValueError('Invalid candidate plane')
    axis=axis/np.linalg.norm(axis);normal=np.array([-axis[1],axis[0]]);radius=float(coverage['allowed_lateral_radius_m']);
    if not np.isfinite(radius) or radius<0:raise ValueError('Invalid candidate aperture radius')
    progress=np.array([(s.xy-plane)@axis for s in states]);before=[];after=[];crossings=[]
    for i,s in enumerate(states):
        ranges=[(np.min((np.array([a,b])-plane)@axis)-r,np.max((np.array([a,b])-plane)@axis)+r) for _,a,b,r in G.parts(s)]
        if max(h for l,h in ranges)<0:before.append(i)
        if min(l for l,h in ranges)>0:after.append(i)
    for i in range(len(states)-1):
        if progress[i]<=0<=progress[i+1] and progress[i+1]>progress[i]:
            f=-progress[i]/(progress[i+1]-progress[i]);xy=states[i].xy+f*(states[i+1].xy-states[i].xy);lateral=float(abs((xy-plane)@normal))
            crossings.append(dict(transition=i,lateral_m=lateral,within_declared_aperture=lateral<=radius))
    passed=any(c['within_declared_aperture'] and any(b<=c['transition'] for b in before) and any(a>=c['transition']+1 for a in after) for c in crossings)
    return dict(measured=True,full_proxy_candidate_plane_pass=bool(passed),all_parts_before=bool(before),all_parts_after=bool(after),ordered_COG_crossings=crossings,plane_origin=plane.tolist(),plane_axis=axis.tolist(),width_scope='Inherited candidate plane/aperture; not a calibrated physical door')

def audit_episode(e,case,protocol,results_root):
    issues=[];state=AmbState(**case['initial_amb']['state']);world=matched_world(case);clear=lambda p:world.raster.point_clearance(np.asarray(p)[...,0],np.asarray(p)[...,1]);minimum=clearance_report(G,state,clear)['clearance_lower_bound_m'];states=[state];travel=0.;observations=[];limits=[];last_time=None;last_step=None;tol=float(protocol.get('goal_tolerance_m',.1))
    if e.get('controller','amb')!='amb':raise ValueError('FullAMB audit cannot certify a point-controller episode')
    for row in e['records']:
        actual=AmbState(**row['state']);G.validate(actual)
        if state_error(actual,state)>1e-7:issues.append(dict(step=row.get('step'),error='Actual feedback discontinuity'))
        step=row['step'];time=float(row['timestamp_s'])
        if not isinstance(step,int) or not np.isfinite(time):issues.append(dict(step=step,error='Nonfinite timestamp or noninteger step'))
        if last_step is None:
            if step!=0 or abs(time)>1e-7:issues.append(dict(step=step,error='Episode starts at reset/nonzero cursor'))
        elif step!=last_step+1 or abs(time-last_time-.2)>1e-7:issues.append(dict(step=step,error='Clock/step discontinuity'))
        last_step,last_time=step,time
        obs=observation_audit(row,case,e,results_root,tol);observations.append(obs)
        issues.extend(dict(step=step,error=x) for x in obs['issues'])
        minimum=min(minimum,clearance_report(G,actual,clear)['clearance_lower_bound_m'])
        if 'executed_state' not in row:continue
        nxt=AmbState(**row['executed_state']);G.validate(nxt);distance=float(np.linalg.norm(nxt.xy-actual.xy));yaw=abs(wrap_angle(nxt.yaw-actual.yaw));q=abs(nxt.q-actual.q);combined=distance+q+.5*yaw
        if 'proposed_state' in row and state_error(nxt,AmbState(**row['proposed_state']))>1e-7:issues.append(dict(step=step,error='Executed differs from accepted proposal'))
        violations=[name for name,value,bound in [('COG',distance,.04),('yaw',yaw,.16),('q',q,.025),('combined',combined,.1)] if value>bound+1e-7]
        if violations:issues.append(dict(step=step,error='Execution rate limit',limits=violations))
        swept=transition_clearance_report(G,actual,nxt,clear)['clearance_lower_bound_m'];minimum=min(minimum,swept)
        if swept<.02-1e-9:issues.append(dict(step=step,error='Executed full9part swept clearance below2cm',clearance_m=swept))
        limits.append(dict(step=step,COG_step_m=distance,yaw_step_rad=yaw,q_step_m=q,combined_step_m=combined,swept_clearance_m=swept));travel+=distance;state=nxt;states.append(nxt)
    if minimum<.02-1e-9:issues.append(dict(error='Initial/recorded fullbody clearance below2cm',clearance_m=minimum))
    if not e['records']:issues.append(dict(error='Missing initial feedback records'))
    if 'final_state' not in e or state_error(state,AmbState(**e['final_state']))>1e-7:issues.append(dict(error='Final actual state mismatch'))
    distance=float(np.linalg.norm(state.xy-np.asarray(case['goal'])));within=distance<=tol+1e-7
    if not isinstance(e.get('reached_goal'),bool):issues.append(dict(error='Navigation flag must be boolean'))
    if e['status']=='goal_reached' and (not within or e.get('reached_goal') is not True):issues.append(dict(error='Goal terminal status contradicts final state/flag'))
    if e.get('reached_goal') and (not within or e['status']!='goal_reached'):issues.append(dict(error='Forged/inconsistent navigation success'))
    if 'final_goal_distance_m' in e and abs(distance-e['final_goal_distance_m'])>1e-7:issues.append(dict(error='Final goal-distance mismatch'))
    if 'travel_m' in e and abs(travel-e['travel_m'])>1e-7:issues.append(dict(error='Actual travel mismatch'))
    plane=plane_audit(states,case.get('coverage'))
    identity=None
    try:identity=episode_audit(dict(e,controller='amb',house_id=e.get('house_id',case.get('house_id')),split=case['split'],travel_m=travel,final_goal_distance_m=distance))
    except (ValueError,KeyError,IndexError,TypeError) as error:issues.append(dict(error='Reference identity audit unmeasurable: '+repr(error)))
    timings=[row['method_s']+row['planner_s'] for row in e['records'] if row.get('method_s') is not None and row.get('planner_s') is not None]
    return dict(case=e['case'],method=e['method'],mode=e['mode'],split=case['split'],status=e['status'],issues=issues,reported_goal_reached=e.get('reached_goal',False),navigation_within_goal_tolerance=bool(within),navigation_goal_distance_m=distance,minimum_full9part_clearance_m=float(minimum),executed_transitions=len(limits),rate_checks=limits,plane=plane,navigation_and_fullbody_pass=bool(within and plane['full_proxy_candidate_plane_pass'] and not issues),observation_checks=observations,goal_states_without_RGBD=sum(o['terminal_goal_without_RGBD'] for o in observations),physical_identity=identity,provider_plus_planner_s=describe(timings),missing_planner_timing_count=sum(row.get('method_s') is not None and row.get('planner_s') is None for row in e['records']),timing_scope='Only measured provider+planner, excludes render/IO/cold setup; missing planner time never zero')

def audit(results,cases_file,*,max_cases=None,modes=('A','B')):
    if max_cases is not None and max_cases<1:raise ValueError('Positive max_cases required')
    results=Path(results);cases_file=Path(cases_file);result_bytes=results.read_bytes();case_bytes=cases_file.read_bytes();data=json.loads(result_bytes);all_cases=json.loads(case_bytes)['cases'];selected=all_cases[:max_cases] if max_cases is not None else all_cases
    cases={c['id']:c for c in selected};methods=data['protocol'].get('methods');modes=list(modes)
    declared=data['protocol'].get('geometry',{}).get('parameters');canonical=G.description()['parameters']
    if declared is not None and (set(declared)!=set(canonical) or any(not np.isclose(declared[k],v,rtol=0,atol=1e-12) for k,v in canonical.items())):raise ValueError('Declared geometry differs from canonical9part audit model')
    if not np.isclose(data['protocol'].get('period_s',.2),.2,rtol=0,atol=1e-12):raise ValueError('Audit requires registered0.2speriod')
    if len(cases)!=len(selected) or not cases:raise ValueError('Unique nonempty requested cases required')
    if not isinstance(methods,list) or not methods or not all(isinstance(m,str) and m for m in methods) or not modes or len(set(methods))!=len(methods) or len(set(modes))!=len(modes) or not set(modes)<=set(['A','B']):raise ValueError('Explicit unique protocol methods and requestedA/Bmodes required')
    expected={(c,m,mode) for c in cases for m in methods for mode in modes};episodes=[e for e in data['episodes'] if e['case'] in cases and e['mode'] in modes];keys=[(e['case'],e['method'],e['mode']) for e in episodes];counts=Counter(keys);duplicates=[k for k,n in counts.items() if n>1];missing=expected-set(keys);unexpected=set(keys)-expected;unknown=[dict(case=e['case'],method=e['method'],mode=e['mode'],status=e['status']) for e in episodes if e['status'] not in TERMINAL]
    complete=not duplicates and not missing and not unexpected and not unknown;proofs=[];errors=[]
    for e in episodes:
        try:proofs.append(audit_episode(e,cases[e['case']],data['protocol'],results.parent))
        except (ValueError,KeyError,IndexError,TypeError,OSError) as error:errors.append(dict(case=e['case'],method=e['method'],mode=e['mode'],error=repr(error)))
    return dict(scope='Cached fullAMB audit only; never authorizes training on any split',training_allowed=False,test_results_cannot_authorize_training=True,geometry_parameters=canonical,geometry_provenance='Declared parameters validated' if declared is not None else 'Assumed canonical fixed defaults; source has no parameter declaration',complete=complete,audit_passed=bool(complete and not errors and all(not p['issues'] for p in proofs)),expected_episodes=len(expected),actual_requested_episodes=len(episodes),ignored_other_case_or_mode_episodes=len(data['episodes'])-len(episodes),duplicate_keys=duplicates,missing_keys=sorted(missing),unexpected_keys=sorted(unexpected),nonterminal_or_unknown_status=unknown,errors=errors,proofs=proofs,navigation_successes=sum(p['navigation_within_goal_tolerance'] and not p['issues'] for p in proofs),fullbody_plane_passes=sum(p['plane']['full_proxy_candidate_plane_pass'] is True and not p['issues'] for p in proofs),navigation_and_fullbody_successes=sum(p['navigation_and_fullbody_pass'] for p in proofs),source_results=str(results),source_results_sha256=hashlib.sha256(result_bytes).hexdigest(),source_changed_during_audit=sha(results)!=hashlib.sha256(result_bytes).hexdigest(),source_cases=str(cases_file),source_cases_sha256=hashlib.sha256(case_bytes).hexdigest(),source_sha256=sha(__file__),limitations=['Planar9entity proxy on scanning mesh, no CAD/realflight/completephysicaltruth','Candidate aperture inherited, not new calibrateddoor width','GT here only posthoc audit, never feeds candidate selection','Requestedpose audit does not independently measure renderer pose or physicalcamera calibration','Missing overlap/reference checks remain null; bounded finite differences do not certify actualendpointC1'])

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--results',type=Path,required=True);p.add_argument('--cases',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--max-cases',type=int);p.add_argument('--modes',nargs='+',choices=['A','B'],default=['A','B']);a=p.parse_args()
    if a.max_cases is not None and a.max_cases<1:p.error('Positive max-cases required')
    if a.output.exists():raise FileExistsError(a.output)
    value=audit(a.results,a.cases,max_cases=a.max_cases,modes=a.modes);a.output.parent.mkdir(parents=True,exist_ok=True)
    with a.output.open('x') as f:json.dump(value,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps(dict(complete=value['complete'],audit_passed=value['audit_passed'],successes=value['navigation_and_fullbody_successes'],errors=len(value['errors']))))
if __name__=='__main__':main()
