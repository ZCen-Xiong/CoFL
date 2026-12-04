"""Scheme 1: ordered transverse reference streamlines seeded ahead of feedback."""
from collections import Counter
from dataclasses import dataclass, asdict

import numpy as np

from cofl.runtime.temporal_field import rotation
from cofl.simulation.amb import AmbState, wrap_angle


@dataclass(frozen=True)
class ForwardEndpointConfig:
    period_s: float = .2
    dt_s: float = .02
    preview_s: float = 1.0
    speed_m_s: float = .2
    tip_speed_m_s: float = .5
    span_rate_m_s: float = .25
    yaw_rate_rad_s: float = .8
    nominal_m: float = .80
    hold_tolerance_m: float = .025
    # Offsets in the current camera frame. The paired seed is never executed.
    forward_m: tuple = (.40, .52, .66, .83, 1.0, 1.20)
    lateral_m: tuple = (0., -.12, .12, -.24, .24)
    yaw_offsets_deg: tuple = (0., -20., 20., -40., 40.)
    shrink_spans_m: tuple = (.78, .76, .73, .70, .66, .62)
    cross_track_gain: float = .8
    yaw_gain: float = 2.
    max_cross_seed_m: float = .30
    min_progress_m: float = .001
    max_velocity_jump_m_s: float = .16


def _span(points):
    return np.linalg.norm(points[..., 1, :] - points[..., 0, :], axis=-1)


def _wrap(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def _seeds(state, camera_yaw, widths, config):
    choices = np.array([(x, y, o, w) for x in config.forward_m for y in config.lateral_m
                        for o in config.yaw_offsets_deg for w in widths], dtype=float)
    angles = camera_yaw + np.pi/2 + np.deg2rad(choices[:,2])
    centers = choices[:,:2] @ rotation(camera_yaw).T + state.xy
    axis = np.column_stack((np.cos(angles), np.sin(angles)))
    pair = centers[:,None,:] + np.array([-1,1])[None,:,None]*choices[:,3,None,None]*axis[:,None,:]/2
    local = (pair-state.xy) @ rotation(camera_yaw)
    seen = np.all((local[:,:,0]>.05)&(abs(local[:,:,1])<=local[:,:,0])
                  &(np.linalg.norm(local,axis=-1)<=5.),axis=1)
    return pair[seen]


def _integrate(seeds, field, cfg, geometry):
    """Batch Euler with a common time scale for both point vectors."""
    steps = round(cfg.preview_s/cfg.dt_s)
    n = len(seeds)
    pairs = np.full((steps+1,n,2,2),np.nan)
    vectors = np.full((steps,n,2,2),np.nan)
    scales = np.full((steps,n),np.nan)
    pairs[0]=seeds
    stop = np.full(n,"preview_complete",dtype=object)
    active=np.arange(n)
    max_radius=geometry.e0_m+geometry.q_limit_m+max(geometry.rotor_radius_13_m,geometry.rotor_radius_24_m)
    width_center=2*(geometry.e0_m+geometry.rotor_radius_24_m)
    lo,hi=width_center-2*geometry.q_limit_m,width_center+2*geometry.q_limit_m
    for i in range(steps):
        if not len(active):
            break
        p=pairs[i,active]
        v=field(p.reshape(-1,2)).reshape(-1,2,2)
        vectors[i,active]=v
        supported=np.isfinite(v).all(axis=(1,2))
        live=supported & (np.linalg.norm(np.nan_to_num(v),axis=-1).max(axis=1)>1e-9)
        stop[active[~supported]]="field_support_missing"
        stop[active[supported&~live]]="field_zero"
        active,p,v=active[live],p[live],v[live]
        if not len(active):
            break
        width=_span(p)
        angle=np.arctan2((p[:,1]-p[:,0])[:,1],(p[:,1]-p[:,0])[:,0])
        scale=np.minimum(cfg.speed_m_s/np.maximum(np.linalg.norm(v.mean(axis=1),axis=1),1e-12),
                         cfg.tip_speed_m_s/np.maximum(np.linalg.norm(v,axis=-1).max(axis=1),1e-12))
        accepted=np.zeros(len(active),dtype=bool)
        for _ in range(12):
            nxt=p+cfg.dt_s*scale[:,None,None]*v
            nxt_width=_span(nxt)
            nd=nxt[:,1]-nxt[:,0]
            turn=abs(_wrap(np.arctan2(nd[:,1],nd[:,0])-angle))
            dw=abs(nxt_width-width)
            travel=np.linalg.norm((nxt-p).mean(axis=1),axis=1)
            legal=(lo-1e-10<=nxt_width)&(nxt_width<=hi+1e-10)
            legal&=(turn<=cfg.yaw_rate_rad_s*cfg.dt_s+1e-10)&(dw<=cfg.span_rate_m_s*cfg.dt_s+1e-10)
            legal&=(travel+dw/2+max_radius*turn<=cfg.tip_speed_m_s*cfg.dt_s+1e-10)
            accepted|=legal
            if accepted.all():
                break
            scale[~accepted]*=.5
        stop[active[~accepted]]="inverse_travel_or_rate_limit"
        pairs[i+1,active[accepted]]=nxt[accepted]
        scales[i,active[accepted]]=scale[accepted]
        active=active[accepted]
    return pairs,vectors,scales,stop


def _forecast(path, state, cfg, forward_envelope):
    """Counterfactual: can we wait one cycle and still reach the observed width?"""
    spans=_span(path)
    cut=np.flatnonzero(spans<cfg.nominal_m-cfg.hold_tolerance_m)
    if not len(cut):
        return dict(status="no_narrowing_in_supported_preview")
    mids=path.mean(axis=1)
    d=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(mids,axis=0),axis=1))]
    d+=np.linalg.norm(mids[0]-state.xy)
    actual_width=.80-2*state.q
    for i in cut:
        t_available=max(0.,d[i]-forward_envelope)/cfg.speed_m_s
        t_needed=max(0.,actual_width-spans[i])/cfg.span_rate_m_s
        if t_available<cfg.period_s+t_needed:
            return dict(status="wait_one_cycle_late",distance_m=float(d[i]),
                        predicted_span_m=float(spans[i]),available_s=float(t_available),
                        forward_envelope_m=forward_envelope,
                        required_shrink_s=float(t_needed),sample=int(i))
    i=int(cut[0])
    return dict(status="wait_one_cycle_feasible",distance_m=float(d[i]),
                predicted_span_m=float(spans[i]),available_s=float(max(0.,d[i]-forward_envelope)/cfg.speed_m_s),
                forward_envelope_m=forward_envelope,
                required_shrink_s=float(max(0.,actual_width-spans[i])/cfg.span_rate_m_s),sample=i)


def _connector(geometry,actual,reference,cfg,hold):
    """Approach the reference tangent without jumping to its forward seed."""
    if len(reference)<2:
        return None
    forward=reference[-1].xy-reference[0].xy
    speed=np.linalg.norm(forward)
    if speed<cfg.min_progress_m:
        return None
    unit=forward/speed
    offset=reference[0].xy-actual.xy
    if float(offset@unit)<.02:
        return None
    cross=offset-(offset@unit)*unit
    if np.linalg.norm(cross)>cfg.max_cross_seed_m:
        return None
    dx=forward+cfg.period_s*cfg.cross_track_gain*cross
    dx*=min(1.,cfg.speed_m_s*cfg.period_s/max(np.linalg.norm(dx),1e-9))
    turn=wrap_angle(reference[-1].yaw-actual.yaw)
    dyaw=float(np.clip(cfg.period_s*cfg.yaw_gain*turn,
                       -cfg.yaw_rate_rad_s*cfg.period_s,cfg.yaw_rate_rad_s*cfg.period_s))
    dq=float(np.clip(reference[-1].q-actual.q,-cfg.span_rate_m_s*cfg.period_s/2,
                     cfg.span_rate_m_s*cfg.period_s/2))
    radius=geometry.e0_m+geometry.q_limit_m+max(geometry.rotor_radius_13_m,geometry.rotor_radius_24_m)
    step=float(np.linalg.norm(dx))+abs(dq)+radius*abs(dyaw)
    scale=min(1.,cfg.tip_speed_m_s*cfg.period_s/max(step,1e-9))
    target=AmbState(*(actual.xy+scale*dx),wrap_angle(actual.yaw+scale*dyaw),actual.q+scale*dq)
    measured_after=geometry.outer_spans(target.q)[1]
    if hold and abs(measured_after-cfg.nominal_m)>cfg.hold_tolerance_m+1e-9:
        return None
    return target, float(np.linalg.norm(cross))


class ForwardEndpointPlanner:
    """Choose forward references without looking at obstacle truth or witnesses."""

    def __init__(self,geometry,config=ForwardEndpointConfig()):
        self.config=config
        self.geometry=geometry
        self.previous=None

    def candidates(self,state,field,hold):
        cfg=self.config
        yaw=self.geometry.camera_pose(state)["heading_rad"]
        actual=self.geometry.outer_spans(state.q)[1]
        widths=(cfg.nominal_m,) if hold else tuple(w for w in cfg.shrink_spans_m if w<actual-1e-4)
        seeds=_seeds(state,yaw,widths,cfg) if widths else np.empty((0,2,2))
        pairs,vectors,scales,stops=_integrate(seeds,field,cfg,self.geometry)
        prefix=round(cfg.period_s/cfg.dt_s)
        failures=Counter()
        options=[]
        urgent=[]
        # Budget the lead of the front rotor, including the common 2 cm clearance.
        # A future transverse span can matter before the COG reaches that slice.
        envelope=self.geometry.outer_spans(state.q)[0]/2+.02
        for i in range(len(seeds)):
            path=pairs[:,i]; count=int(np.isfinite(path[:,0,0]).sum())
            if count<=prefix:
                failures[str(stops[i])]+=1
                continue
            path=path[:count]; widths=_span(path)
            if not hold and (widths[prefix]>=actual-1e-4 or widths[prefix]>widths[0]+.001):
                failures["not_a_constricting_reference"]+=1
                continue
            try:
                a=self.geometry.state_from_pair(path[0],pair=1,previous_yaw=state.yaw)
                b=self.geometry.state_from_pair(path[prefix],pair=1,previous_yaw=a.yaw)
            except ValueError:
                failures["reference_inverse"]+=1
                continue
            connected=_connector(self.geometry,state,(a,b),cfg,hold)
            if connected is None:
                failures["feedback_connector_unreachable"]+=1
                continue
            target,cross=connected
            forecast=_forecast(path,state,cfg,float(envelope))
            if (hold and forecast["status"]=="wait_one_cycle_late" and cross<.10
                    and abs(wrap_angle(a.yaw-state.yaw))<np.deg2rad(22)):
                urgent.append(forecast)
            if hold and np.max(abs(widths[:prefix+1]-cfg.nominal_m))>cfg.hold_tolerance_m+1e-10:
                failures["reference_prefix_narrows_or_expands"]+=1
                continue
            tip=self.geometry.pair_from_state(target,1)
            tip_velocity=(tip-self.geometry.pair_from_state(state,1))/cfg.period_s
            yaw_rate=wrap_angle(target.yaw-state.yaw)/cfg.period_s
            span_rate=2*(state.q-target.q)/cfg.period_s
            jump=None if self.previous is None else float(np.linalg.norm(tip_velocity-self.previous,axis=1).max())
            if jump is not None and jump>cfg.max_velocity_jump_m_s:
                failures["connector_velocity_jump"]+=1
                continue
            if (forecast["status"]=="no_narrowing_in_supported_preview" and stops[i]=="field_support_missing"):
                forecast=dict(status="unknown_insufficient_support")
            rank=(cross+.12*abs(wrap_angle(b.yaw-state.yaw))+
                  .10*float(np.linalg.norm(path[0].mean(axis=0)-state.xy))+.4*(jump or 0.))
            if not hold:
                rank=(max(0.,actual-float(widths.min())),rank)
            options.append((rank,target,tip_velocity,yaw_rate,span_rate,jump,forecast,path,
                            vectors[:count-1,i],scales[:count-1,i],str(stops[i])))
        nearest=min(urgent,key=lambda p:p["distance_m"]) if urgent else None
        return options,dict(seeds=len(seeds),feasible=len(options),rejects=dict(failures),near_corridor_urgent=nearest)

    def plan(self,state,field):
        hold,hold_stats=self.candidates(state,field,True)
        hold.sort(key=lambda a:a[0])
        safe_to_wait=[c for c in hold if c[6]["status"]!="wait_one_cycle_late"]
        diagnostics=dict(hold=hold_stats,hold_alternatives_before_deadline=len(safe_to_wait))
        urgent=hold_stats["near_corridor_urgent"]
        if safe_to_wait and not urgent:
            decision="hold_nominal"
            selected=safe_to_wait[0]
        else:
            decision="preview_requires_shrink" if hold else "no_nominal_reference"
            if urgent or hold:
                diagnostics["trigger_forecast"]=urgent or hold[0][6]
            shrink,stats=self.candidates(state,field,False)
            diagnostics["shrink"]=stats
            if not shrink:
                return dict(status="no_safe_kinematic_reference",decision=decision,diagnostics=diagnostics),None
            selected=min(shrink,key=lambda a:a[0])
        _,target,velocity,yaw_rate,span_rate,jump,forecast,path,vectors,scales,stop=selected
        raw_inverse=[]; previous_yaw=state.yaw
        for points in path:
            inverse=self.geometry.state_from_pair(points,pair=1,previous_yaw=previous_yaw)
            if not np.allclose(self.geometry.pair_from_state(inverse,1),points,rtol=0,atol=1e-7):
                raise ValueError("Ordered reference endpoint inverse mismatch")
            raw_inverse.append(asdict(inverse))
            previous_yaw=inverse.yaw
        return dict(status="proposed",decision=decision,diagnostics=diagnostics,forecast=forecast,
                    raw_endpoints_world=path.tolist(),raw_vectors_world=vectors.tolist(),integration_scales=scales.tolist(),
                    raw_inverse=raw_inverse,raw_stop=stop,connected_state=asdict(target),
                    connected_tip_velocity=velocity.tolist(),connector_yaw_rate_rad_s=yaw_rate,
                    connector_span_rate_m_s=span_rate,endpoint_velocity_jump_m_s=jump),target

    def accepted(self,trace):
        self.previous=np.asarray(trace["connected_tip_velocity"])
