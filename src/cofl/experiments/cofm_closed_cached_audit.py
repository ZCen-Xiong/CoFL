"""Read-only physical identity, actual execution and reference continuity audit."""
import argparse,json,hashlib
from pathlib import Path
from collections import defaultdict
import numpy as np
from cofl.simulation.amb import AmbState,AmbGeometry
from cofl.experiments.cofm_long_train import atomic_json

def tips(g,s):
    return s.xy+g.arm_axes(s)*(g.lengths(s.q)+np.array([g.rotor_radius_13_m,g.rotor_radius_24_m]*2))[:,None]

def describe(values):
    if not values:return dict(count=0,mean=None,p95=None,max=None)
    a=np.asarray(values);return dict(count=len(a),mean=float(a.mean()),p95=float(np.percentile(a,95)),max=float(a.max()))

def episode_audit(e):
    g=AmbGeometry(arm1_axis_offset_rad=np.pi/4);rows=e['records'];dt=.2
    actual_velocity=[];actual_accel_jump=[];virtual_jumps=[];virtual_velocity=[];pair_switches=0;changes=[];previous=None;vprevious=None;cog_speeds=[]
    safe=[];renders=0;times=defaultdict(list)
    for row in rows:
        s=AmbState(**row['state']);ref=row.get('reference',{})
        if 'render_s' in row:renders+=1
        for key in ['render_s','method_s','planner_s']:
            if row.get(key) is not None:times[key].append(row[key])
        if 'executed_state' in row:
            nxt=AmbState(**row['executed_state']);v=(tips(g,nxt)-tips(g,s))/dt
            cog_speeds.append(float(np.linalg.norm(nxt.xy-s.xy)/dt))
            if e['controller']=='amb':
                actual_velocity.extend(np.linalg.norm(v,axis=1).tolist())
                if vprevious is not None:actual_accel_jump.extend(np.linalg.norm(v-vprevious,axis=1).tolist())
            vprevious=v
            clearance=row.get('collision_evaluation',{}).get('clearance_lower_bound_m')
            if clearance is not None:safe.append(clearance)
        if ref.get('status')!='ok':continue
        pair=int(row['selected_pair']);points=np.asarray(ref['endpoints_world']);h=ref['integration_dt_s']
        if previous is not None:
            old,oldpair,oldtimestamp=previous;elapsed=row['timestamp_s']-oldtimestamp
            oldpts=np.asarray(old['endpoints_world']);oldh=old['integration_dt_s'];i=int(round(elapsed/oldh))
            pair_switches+=pair!=oldpair
            if i+1<len(oldpts) and len(points)>1:
                a=g.state_from_pair(oldpts[i],pair=oldpair,previous_yaw=s.yaw)
                an=g.state_from_pair(oldpts[i+1],pair=oldpair,previous_yaw=a.yaw)
                b=g.state_from_pair(points[0],pair=pair,previous_yaw=s.yaw)
                bn=g.state_from_pair(points[1],pair=pair,previous_yaw=b.yaw)
                jump=np.linalg.norm(tips(g,b)-tips(g,a),axis=1)
                dv=np.linalg.norm((tips(g,bn)-tips(g,b))/h-(tips(g,an)-tips(g,a))/oldh,axis=1)
                virtual_jumps.extend(jump.tolist());virtual_velocity.extend(dv.tolist())
                changes.append(dict(step=row['step'],old_pair=oldpair,new_pair=pair,identity_switched=pair!=oldpair,
                    physical_arm_tip_jump_max_m=float(jump.max()),physical_arm_tip_velocity_jump_max_m_s=float(dv.max()),
                    reference_only_not_actual=True))
        previous=(ref,pair,row['timestamp_s'])
    unsafe=[r for r in rows if 'proposed_state' in r and 'executed_state' not in r and r.get('collision_evaluation',{}).get('clearance_lower_bound_m',1)<.02]
    return dict(case=e['case'],house=e['house_id'],split=e['split'],method=e['method'],mode=e['mode'],controller=e['controller'],status=e['status'],success=e['reached_goal'],
        executed_steps=sum('executed_state' in r for r in rows),actual_time_s=sum('executed_state' in r for r in rows)*dt,rendered_observations=renders,
        actual_goal_distance_m=e['final_goal_distance_m'],actual_COG_travel_m=e['travel_m'],selected_pair_switches=pair_switches,
        executed_min_swept_clearance_m=min(safe) if safe else None,executed_unsafe_transitions=sum(v<.02 for v in safe),rejected_unsafe_proposals=len(unsafe),
        actual_outer_tip_speed_m_s=describe(actual_velocity),actual_outer_tip_velocity_jump_m_s=describe(actual_accel_jump),
        actual_COG_speed_m_s=describe(cog_speeds),point_only_has_no_full_proxy_safety_claim=e['controller']=='point',
        virtual_reference_all4_identity_jump_m=describe(virtual_jumps),virtual_reference_all4_velocity_jump_m_s=describe(virtual_velocity),
        reference_connection_checks=len(changes),reference_connections=changes,timing_seconds={k:describe(v) for k,v in times.items()},
        caution='All4 physical arm identities inverse-mapped before reference comparisons; missing checks are null. Actual finite difference is not certified continuous C1 or pointwise angular speed.')

def run(a):
    if a.output.exists():raise FileExistsError(a.output)
    outputs=[]
    for root in a.runs:
        path=root/'results.json'
        if not path.exists():continue
        value=json.load(open(path));episodes=[episode_audit(e) for e in value['episodes']]
        outputs.append(dict(run=str(root),input_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),episodes=episodes))
    atomic_json(a.output,dict(scope='Cached actual execution and virtual reference audit only, no new simulation or model inference',runs=outputs,
        limitations=['Same scans/planar9part proxy as source; no additional collision truth','Virtual all4 reconstruction checks one-period lattice overlap; not continuous endpoint identity tracking on real hardware','Zero executions/joins yield null minimum/jumps, never fake zero error']))

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--runs',type=Path,nargs='+',required=True);p.add_argument('--output',type=Path,required=True);run(p.parse_args())
if __name__=='__main__':main()
