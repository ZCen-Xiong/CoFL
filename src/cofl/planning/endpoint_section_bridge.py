"""Choose a synchronous section of two forward streamlines and join its endpoint samples."""
from collections import Counter
from dataclasses import asdict, dataclass, replace

import numpy as np

from cofl.planning.forward_endpoint_flow import ForwardEndpointConfig, _integrate, _seeds, _span
from cofl.planning.wide_streamline_guidance import SEARCH_CONFIG, WIDE_WIDTHS
from cofl.simulation.amb import AmbState, wrap_angle


@dataclass(frozen=True)
class SectionBridgeConfig:
    dt_s: float = .04
    period_s: float = .2
    future_periods: int = 3
    nominal_span_m: float = .80
    hold_tolerance_m: float = .025
    acceptable_preview_m: float = .022
    measured_margin_m: float = .028
    max_bridge_s: float = 5.
    max_options_per_mode: int = 120
    max_depth_checked_per_mode: int = 28
    adapt_capture_speed: bool = False
    allow_retained_bridge: bool = False
    cap_bridge_span_at_nominal: bool = False
    search: ForwardEndpointConfig = replace(SEARCH_CONFIG, preview_s=1.4, forward_m=(.34,.43,.55,.72,.95),
                             lateral_m=(0.,-.10,.10,-.20,.20))


def _lateral_distance(unit, delta):
    return abs(unit[0]*delta[1]-unit[1]*delta[0])


def endpoint_bridge(start, start_v, end, end_v, duration, times):
    """Cubic Hermite bridge for two ordered physical endpoints in world XY."""
    u = np.asarray(times)[:, None, None] / duration
    return ((2*u**3-3*u**2+1)*start + (u**3-2*u**2+u)*(duration*start_v)
            + (-2*u**3+3*u**2)*end + (u**3-u**2)*(duration*end_v))


def _inverse_many(geometry, tips):
    delta = tips[:,1]-tips[:,0]
    spans = np.linalg.norm(delta,axis=1)
    xy = tips.mean(axis=1)
    yaw = np.unwrap(np.arctan2(delta[:,1],delta[:,0]))-geometry.arm1_axis_offset_rad-np.pi/2
    q = geometry.e0_m+geometry.rotor_radius_24_m-spans/2
    return xy,yaw,q


def _legal_bridge(geometry, tips, dt, cfg):
    xy, yaw, q = _inverse_many(geometry,tips)
    delta=np.linalg.norm(np.diff(xy,axis=0),axis=1)
    dr=abs(np.diff(yaw));dq=abs(np.diff(q))
    radius=geometry.e0_m+geometry.q_limit_m+max(geometry.rotor_radius_13_m,geometry.rotor_radius_24_m)
    return bool(np.max(abs(q))<=geometry.q_limit_m+1e-9 and
                np.all(delta<=cfg.search.speed_m_s*dt+1e-9) and
                np.all(dr<=cfg.search.yaw_rate_rad_s*dt+1e-9) and
                np.all(2*dq<=cfg.search.span_rate_m_s*dt+1e-9) and
                np.all(delta+dq+radius*dr<=cfg.search.tip_speed_m_s*dt+1e-9))


class EndpointSectionPlanner:
    def __init__(self, geometry, config=SectionBridgeConfig()):
        self.geometry=geometry
        self.config=config
        self.previous_tip_velocity=None
        self.previous_pair=None
        self.retained=None
        self.missing_capture_cycles=0

    def _trace_connector(self, trace, bridge):
        c=self.config
        cutoff=round(c.period_s/c.dt_s)
        xy,yaw,q=_inverse_many(self.geometry,bridge[:cutoff+1])
        states=[AmbState(*p,wrap_angle(w),v) for p,w,v in zip(xy,yaw,q)]
        velocity=(bridge[cutoff]-bridge[cutoff-1])/c.dt_s
        jump=None if self.previous_tip_velocity is None else float(
            np.linalg.norm((bridge[1]-bridge[0])/c.dt_s-self.previous_tip_velocity,axis=1).max())
        trace.update(connected_state=asdict(states[-1]),execution_substeps=[asdict(s) for s in states[1:]],
            execution_dt_s=c.dt_s,bridge_preview_endpoints=bridge[:cutoff*c.future_periods+1].tolist(),
            connected_tip_velocity=velocity.tolist(),connector_tip_jump_m_s=jump,
            commanded_span_m=float(_span(bridge[cutoff])),translation_fraction=1.,
            remaining_endpoint_distance_m=float(np.linalg.norm(bridge[cutoff]-bridge[-1],axis=1).max()),
            capture_reached=bool(cutoff==len(bridge)-1))
        self._proposed_bridge=bridge
        return trace,states[-1]

    def _retained_plan(self,state,field,observed):
        if self.retained is None:
            return None
        trace,bridge=self.retained
        c,g=self.config,self.geometry
        cutoff=round(c.period_s/c.dt_s)
        if len(bridge)<=cutoff or not np.allclose(bridge[0],g.pair_from_state(state,1),rtol=0,atol=1e-6):
            return None
        if c.cap_bridge_span_at_nominal and np.max(_span(bridge))>max(_span(bridge[0]),c.nominal_span_m)+1e-9:
            return None
        previous=np.asarray(trace["raw_vectors_world"][trace["capture_index"]])
        current=field(bridge[-1])
        valid=np.isfinite(current).all() and np.min(np.linalg.norm(current,axis=1))>1e-8
        if valid:
            normalize=np.linalg.norm(current,axis=1)*np.linalg.norm(previous,axis=1)
            agreement=np.sum(current*previous,axis=1)/np.maximum(normalize,1e-9)
            if np.min(agreement)<.85:
                return None
            self.missing_capture_cycles=0
        else:
            if self.missing_capture_cycles>=3:
                return None
            self.missing_capture_cycles+=1
        if observed is not None:
            n=min(len(bridge)-1,cutoff*c.future_periods)
            ids=sorted(set(list(range(cutoff+1))+list(range(cutoff,n,cutoff))+[n]))
            xy,yaw,q=_inverse_many(g,bridge[ids])
            states=[AmbState(*p,wrap_angle(w),v) for p,w,v in zip(xy,yaw,q)]
            if any(observed.swept_lower_bounds(g,a,[b])[0]<c.measured_margin_m
                   for a,b in zip(states,states[1:])):
                return None
        update=dict(trace,reference_source="retained_after_current_observation_check",
                    capture_revalidation="current_field_agrees" if valid else "short_stored_reference",
                    bridge_duration_s=(len(bridge)-1)*c.dt_s)
        return self._trace_connector(update,bridge)

    def _capture_sections(self,state,field):
        g,c=self.geometry,self.config
        heading=g.camera_pose(state)["heading_rad"]
        seeds=_seeds(state,heading,WIDE_WIDTHS,c.search)
        paths,vectors,scales,stops=_integrate(seeds,field,c.search,g)
        raw_step=round(c.period_s/c.search.dt_s)
        look=raw_step*c.future_periods
        parts=[]
        for capture in (raw_step//2,raw_step,2*raw_step,3*raw_step,4*raw_step):
            can=np.isfinite(paths[capture+look,:,0,0])
            for index in np.flatnonzero(can):
                path=paths[:,index]
                count=int(np.isfinite(path[:,0,0]).sum())
                section=path[capture]
                center=section.mean(axis=0)
                delta=path[capture+raw_step].mean(axis=0)-center
                distance=np.linalg.norm(center-state.xy)
                speed=np.linalg.norm(delta)
                if speed<c.acceptable_preview_m/2 or (center-state.xy)@delta<.02*speed:
                    continue
                w=float(_span(section))
                ordered=section[1]-section[0]
                yaw=np.arctan2(ordered[1],ordered[0])-g.arm1_axis_offset_rad-np.pi/2
                turn=abs(wrap_angle(yaw-state.yaw))
                if turn>np.deg2rad(65):
                    continue
                lateral=_lateral_distance(delta/speed,center-state.xy)
                if lateral>.34:
                    continue
                tail_widths=_span(path[capture:capture+look+1])
                hold=np.max(abs(tail_widths[:raw_step+1]-c.nominal_span_m))<=c.hold_tolerance_m
                if hold:
                    hold=np.max(abs(tail_widths[:raw_step+1]-g.outer_spans(state.q)[1]))<=2*c.hold_tolerance_m
                previous=0.
                if self.previous_pair is not None:
                    # Compare the line laterally; let it advance longitudinally.
                    previous=_lateral_distance(delta/speed,center-self.previous_pair.mean(axis=0))
                rank=distance + 1.4*lateral + .22*turn + .32*previous + .45*abs(w-c.nominal_span_m)
                parts.append(dict(rank=float(rank),capture=capture,width=w,hold=bool(hold),
                                  index=int(index),count=count,stop=str(stops[index]),
                                  distance=float(distance),turn=float(turn),tail_widths=tail_widths))
        return parts,paths,vectors,scales

    def _attempt(self,state,part,path,observed):
        c,g=self.config,self.geometry
        index=part["capture"]
        dt_raw=c.search.dt_s
        target=path[index]
        target_v=(path[index+1]-path[index-1])/(2*dt_raw)
        start=g.pair_from_state(state,1)
        prior=np.zeros((2,2)) if self.previous_tip_velocity is None else self.previous_tip_velocity
        dt=c.dt_s
        count=round(c.period_s/dt)
        initial=max(3*c.period_s,part["distance"]*1.45/c.search.speed_m_s,
                    1.45*part["turn"]/c.search.yaw_rate_rad_s)
        initial=np.ceil(initial/c.period_s)*c.period_s
        speed_factors=(1.,.65,.40) if c.adapt_capture_speed else (1.,)
        candidates=[(initial+extra,factor) for factor in speed_factors for extra in (0.,.4,.8)]
        span_limit=max(float(_span(start)),c.nominal_span_m)
        rejected_for_span_limit=False
        if c.cap_bridge_span_at_nominal and part["width"]>span_limit+1e-9:
            return None,"capture_above_span_limit"
        for duration,factor in candidates:
            if duration>c.max_bridge_s+1e-9:
                continue
            t=np.linspace(0,duration,round(duration/dt)+1)
            bridge=endpoint_bridge(start,prior,target,factor*target_v,duration,t)
            if not _legal_bridge(g,bridge,dt,c):
                continue
            if part["hold"] and np.max(abs(_span(bridge)-c.nominal_span_m))>c.hold_tolerance_m:
                continue
            if _span(bridge).min()+1e-9<min(_span(start),part["width"])-.035:
                continue
            if np.linalg.norm(bridge[count].mean(axis=0)-state.xy)<.0015:
                continue
            if c.cap_bridge_span_at_nominal and np.max(_span(bridge))>span_limit+1e-9:
                rejected_for_span_limit=True
                continue
            xy,yaw,q=_inverse_many(g,bridge)
            # Measured surface evidence checks the approach, not just the
            # forward reference. Ground-truth sweeps are owned by the driver.
            joints=[AmbState(*p,wrap_angle(w),v) for p,w,v in zip(xy,yaw,q)]
            preview_end=min(c.future_periods*count,len(joints)-1)
            if observed is not None:
                # Coarse preview first, then verify every actually executed edge.
                jlist=list(range(0,preview_end,count))+[preview_end]
                if any(observed.swept_lower_bounds(g,joints[a],[joints[b]])[0]<c.measured_margin_m
                       for a,b in zip(jlist,jlist[1:])):
                    return None,"observed_preview_blocked"
                if any(observed.swept_lower_bounds(g,joints[a],[joints[a+1]])[0]<c.measured_margin_m
                       for a in range(count)):
                    return None,"observed_first_period_blocked"
                raw_step=round(c.period_s/dt_raw)
                section_states=[g.state_from_pair(path[j],pair=1,previous_yaw=joints[-1].yaw)
                                for j in range(index,index+(c.future_periods+1)*raw_step,raw_step)]
                if any(observed.swept_lower_bounds(g,a,[b])[0]<c.measured_margin_m
                       for a,b in zip(section_states,section_states[1:])):
                    return None,"observed_reference_blocked"
            return (joints,bridge,duration,factor),"ok"
        return None,"bridge_above_span_limit" if rejected_for_span_limit else "bridge_rate_or_span_limit"

    def plan(self,state,field,observed=None,**_legacy_options):
        c,g=self.config,self.geometry
        if c.allow_retained_bridge:
            retained=self._retained_plan(state,field,observed)
            if retained is not None:
                return retained
        parts,paths,vectors,scales=self._capture_sections(state,field)
        failures=Counter()
        stats=dict(synchronous_sections=len(parts),nominal_sections=sum(p["hold"] for p in parts),
                   rejections=failures)
        choice=None
        for hold in (True,False):
            options=[p for p in parts if p["hold"]==hold]
            if not hold:
                measured=g.outer_spans(state.q)[1]
                options=[p for p in options if p["width"]<max(measured,c.nominal_span_m)-.004
                         or abs(p["width"]-measured)<=c.hold_tolerance_m]
            options.sort(key=lambda p:(p["rank"],) if hold else
                         (round(max(0,c.nominal_span_m-p["width"])/.035),p["rank"]))
            if c.adapt_capture_speed:
                distinct=set()
                alternatives=[]
                for p in options:
                    section=paths[p["capture"],p["index"]]
                    center=section.mean(axis=0);chord=section[1]-section[0]
                    key=(*np.rint(center/.05).astype(int),round(np.arctan2(chord[1],chord[0])/.12),
                         round(p["width"]/.025))
                    if key not in distinct:
                        distinct.add(key); alternatives.append(p)
                options=alternatives
            blocked=0
            for p in options[:c.max_options_per_mode]:
                i,n=p["index"],p["count"]
                path=paths[:n,i]
                candidate,reason=self._attempt(state,p,path,observed)
                if candidate is None:
                    failures[reason]+=1
                    blocked+=reason.startswith("observed")
                    if blocked>=c.max_depth_checked_per_mode:
                        break
                    continue
                choice=p,path,candidate,vectors[:n-1,i],scales[:n-1,i]
                break
            if choice is not None:
                break
        stats["rejections"]=dict(failures)
        if choice is None:
            return dict(status="no_connectable_section_bridge",search=stats),None
        p,path,(states,bridge,duration,capture_speed),velocity,scale=choice
        cutoff=round(c.period_s/c.dt_s)
        raw_inverse=[asdict(g.state_from_pair(x,pair=1,previous_yaw=state.yaw)) for x in path]
        trace=dict(status="proposed",decision="hold_nominal" if p["hold"] else "narrow_or_track_measured",
            search=stats,raw_endpoints_world=path.tolist(),raw_vectors_world=velocity.tolist(),
            integration_scales=scale.tolist(),raw_inverse=raw_inverse,raw_stop=p["stop"],
            capture_index=p["capture"],injection_span_m=float(_span(path[0])),
            capture_span_m=p["width"],capture_distance_m=p["distance"],bridge_duration_s=duration,
            capture_velocity_scale=capture_speed,
            raw_followup_periods=c.future_periods,checked_bridge_preview_periods=c.future_periods,
            reference_source="new_injection",
            endpoint_error_at_capture_m=float(np.linalg.norm(bridge[-1]-path[p["capture"]],axis=1).max()),
            remaining_endpoint_distance_m=float(np.linalg.norm(bridge[cutoff]-path[p["capture"]],axis=1).max()))
        self.missing_capture_cycles=0
        return self._trace_connector(trace,bridge)

    def accept(self,trace):
        self.previous_tip_velocity=np.asarray(trace["connected_tip_velocity"])
        self.previous_pair=np.asarray(trace["raw_endpoints_world"][trace["capture_index"]])
        if self.config.allow_retained_bridge:
            self.retained=trace,self._proposed_bridge[round(self.config.period_s/self.config.dt_s):]
