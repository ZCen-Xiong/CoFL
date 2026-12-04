"""First supported transverse section and short dual-streamline tracking."""

from collections import Counter
from dataclasses import asdict, dataclass, replace

import numpy as np

from cofl.planning.endpoint_section_bridge import _inverse_many, _legal_bridge
from cofl.planning.forward_endpoint_flow import ForwardEndpointConfig, _integrate, _seeds, _span
from cofl.planning.wide_streamline_guidance import SEARCH_CONFIG
from cofl.runtime.inference_rules import (
    DEFAULT_NUM_STEPS, DEFAULT_POLICY_DT, DEFAULT_TIME_SCALE_POWER, GROUND_TIME_SCALE_BIAS,
)
from cofl.simulation.amb import AmbState, wrap_angle


@dataclass(frozen=True)
class TransverseConfig:
    period_s: float = .2
    dt_s: float = .04
    section_step_m: float = .01
    offset_step_m: float = .01
    sector_radius_m: float = 5.
    fallback_speed_m_s: float = .5
    restart_stride_m: float = .04
    min_moving_stride_m: float = 0.
    hold_tolerance_m: float = .005
    contraction_progress_fraction: float = .80
    clearance_m: float = .02
    num_steps: int = DEFAULT_NUM_STEPS
    policy_dt: float = DEFAULT_POLICY_DT
    time_scale_bias: float = GROUND_TIME_SCALE_BIAS
    time_scale_power: float = DEFAULT_TIME_SCALE_POWER
    integration_method: str = "normalized"
    seed_method: str = "first_transverse"
    terminal_scan_extension_m: float = 0.
    terminal_scan_distance_m: float = .55
    search: ForwardEndpointConfig = replace(SEARCH_CONFIG, preview_s=1.4)


def _cone(points, center, heading, radius):
    axis = np.array([np.cos(heading), np.sin(heading)])
    normal = np.array([-axis[1], axis[0]])
    delta = points-center
    near = delta@axis
    return (near>.05)&(abs(delta@normal)<=near)&(np.linalg.norm(delta,axis=-1)<=radius)


def _field_path(seed, field, cfg):
    """CoFL-S ground-policy schedule, applied to already metric world vectors."""
    progress=np.linspace(0.,1.,cfg.num_steps)
    steps=cfg.policy_dt/((1.-progress)+cfg.time_scale_bias*progress**cfg.time_scale_power)
    path=[seed]
    v=np.asarray(field(seed))
    for step in steps:
        v=np.asarray(field(path[-1]))
        if not np.isfinite(v).all():
            return np.array(path),"field_support_missing"
        if np.min(np.linalg.norm(v,axis=1))<=1e-8:
            return np.array(path),"field_zero"
        candidate=path[-1]+step*v
        v=np.asarray(field(candidate))
        if not np.isfinite(v).all():
            return np.array(path),"field_support_missing"
        path.append(candidate)
    return np.array(path),"normalized_horizon"


def _arc(points):
    return np.r_[0.,np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))]


def _at_arc(points, arc, distances):
    return np.column_stack([np.interp(distances,arc,points[:,axis]) for axis in range(2)])


class TransverseEndpointPlanner:
    def __init__(self,geometry,config=TransverseConfig()):
        self.geometry=geometry
        self.config=config
        self.previous_velocity=None
        self.previous_seed=None

    def select_seed(self,state,goal,field):
        cfg,g=self.config,self.geometry
        heading=g.camera_pose(state)["heading_rad"]
        to_goal=np.asarray(goal)-state.xy
        length=np.linalg.norm(to_goal)
        width=g.outer_spans(state.q)[1]
        if length<1e-9:
            return None,dict(status="goal_coincident")
        axis=to_goal/length
        normal=np.array([-axis[1],axis[0]])
        # Preserve physical endpoint identity, even when yaw differs from the goal heading.
        actual=g.pair_from_state(state,1)
        if (actual[1]-actual[0])@normal<0:
            normal=-normal
        if cfg.seed_method=="old_lattice":
            old=replace(cfg.search,forward_m=(.34,.43,.55,.72,.95),lateral_m=(0.,-.10,.10,-.20,.20))
            pairs=_seeds(state,heading,(width,),old)
            live=np.isfinite(field(pairs.reshape(-1,2))).all(axis=1).reshape(-1,2).all(axis=1) if len(pairs) else []
            for pair in pairs[live]:
                if (pair[1]-pair[0])@(actual[1]-actual[0])>0:
                    delta=pair.mean(axis=0)-state.xy
                    return pair,dict(status="selected",section_index=None,distance_m=float(delta@axis),
                                     midpoint_offset_m=float(delta@normal),width_m=float(_span(pair)),
                                     points_world=pair.tolist(),endpoint_support=[True,True])
            return None,dict(status="no_supported_old_lattice_seed")
        extension=cfg.terminal_scan_extension_m if length<=cfg.terminal_scan_distance_m else 0.
        scan_end=min(length+extension,cfg.sector_radius_m)
        stations=np.r_[np.arange(0,scan_end,cfg.section_step_m),scan_end]
        offsets=np.arange(cfg.offset_step_m,cfg.sector_radius_m,cfg.offset_step_m)
        offsets=np.r_[0.,np.column_stack((-offsets,offsets)).ravel()]
        for begin in range(0,len(stations),16):
            chunk=stations[begin:begin+16]
            centers=state.xy+chunk[:,None,None]*axis+offsets[None,:,None]*normal
            pairs=centers[:,:,None,:]+np.array([-.5,.5])[None,None,:,None]*width*normal
            cone=_cone(pairs,state.xy,heading,cfg.sector_radius_m).all(axis=-1)
            if not cone.any():
                continue
            viable=pairs[cone]
            supported=np.isfinite(field(viable.reshape(-1,2))).all(axis=1).reshape(-1,2).all(axis=1)
            if supported.any():
                station,offset=np.argwhere(cone)[np.flatnonzero(supported)[0]]
                pair=pairs[station,offset]
                return pair,dict(status="selected",section_index=begin+int(station),
                    distance_m=float(chunk[station]),midpoint_offset_m=float(offsets[offset]),
                    width_m=float(_span(pair)),points_world=pair.tolist(),endpoint_support=[True,True],
                    terminal_scan_extension_m=extension)
        return None,dict(status="no_supported_transverse_seed",sections_scanned=len(stations),
                         terminal_scan_extension_m=extension)

    def _integrate(self,seed,field):
        cfg=self.config
        if cfg.integration_method=="old_synchronous":
            paths,_,_,stops=_integrate(seed[None],field,cfg.search,self.geometry)
            path=paths[:,0]
            return path[np.isfinite(path).all(axis=(1,2))],str(stops[0])
        return _field_path(seed,field,cfg)

    def _wait_forecast(self,path,state,requested):
        cfg,g=self.config,self.geometry
        width=g.outer_spans(state.q)[1]
        reach=_arc(path.mean(axis=1))
        contracted=np.flatnonzero(_span(path)<width-cfg.hold_tolerance_m)
        if not len(contracted):
            complete=reach[-1]>=2*requested
            return dict(status="no_nearby_contraction" if complete else "insufficient_preview",
                        supported_progress_m=float(reach[-1]))
        distance=np.linalg.norm(path[0].mean(axis=0)-state.xy)
        forward=(path[-1].mean(axis=0)-path[0].mean(axis=0))
        norm=np.linalg.norm(forward)
        if norm>1e-8:
            forward/=norm
            envelope=max(max((p-state.xy)@forward,(q-state.xy)@forward)+radius
                         for _,p,q,radius in g.parts(state))
        else:
            envelope=0.
        for j in contracted:
            available=max(0.,(distance+reach[j]-envelope)/cfg.search.speed_m_s)
            needed=(width-_span(path[j]))/cfg.search.span_rate_m_s
            if available<cfg.period_s+needed:
                return dict(status="wait_one_cycle_late",available_s=float(available),
                            required_shrink_s=float(needed),preview_progress_m=float(reach[j]))
        return dict(status="wait_one_cycle_feasible",supported_progress_m=float(reach[-1]))

    def _requested_stride(self, feedback_speed):
        cfg = self.config
        if feedback_speed is None:
            return cfg.fallback_speed_m_s * cfg.period_s, "fallback"
        if feedback_speed <= 1e-6:
            return cfg.restart_stride_m, "restart_from_zero"
        estimate = feedback_speed * cfg.period_s
        if estimate < cfg.min_moving_stride_m:
            return cfg.min_moving_stride_m, "feedback_with_diagnostic_stride_floor"
        return estimate, "actual_feedback"

    def plan(self,state,field,observed=None,*,goal,feedback_speed=None,**_):
        cfg,g=self.config,self.geometry
        seed,selection=self.select_seed(state,goal,field)
        trace=dict(seed=selection)
        if seed is None:
            return dict(trace,status=selection["status"]),None
        path,stop=self._integrate(seed,field)
        trace.update(raw_endpoints_world=path.tolist(),raw_stop=stop,injection_span_m=float(_span(seed)),
                     capture_index=0,capture_span_m=float(_span(seed)))
        if len(path)<2:
            return dict(trace,status="insufficient_flow_support"),None
        requested,source=self._requested_stride(feedback_speed)
        forecast=self._wait_forecast(path,state,requested)
        trace.update(speed_reference_source=source,requested_distance_m=float(requested),forecast=forecast)
        actual=g.pair_from_state(state,1)
        width=float(_span(actual))
        arcs=[_arc(path[:,arm]) for arm in range(2)]
        fraction=np.linspace(0.,1.,round(cfg.period_s/cfg.dt_s)+1)
        goal_delta=np.asarray(goal)-state.xy
        candidates=[]
        failures=Counter()
        for left,right in ((1.,1.),(1.,.85),(.85,1.),(1.,.7),(.7,1.),(1.,.5),(.5,1.)):
            usable=min(3*requested/(left+right),arcs[0][-1]/left,arcs[1][-1]/right)
            running=np.linspace(0.,usable,31)
            time_pair=np.stack([_at_arc(path[:,arm],arcs[arm],running*ratio)
                               for arm,ratio in enumerate((left,right))],axis=1)
            center_arc=_arc(time_pair.mean(axis=1))
            budget=min(requested,cfg.search.speed_m_s*cfg.period_s,center_arc[-1])
            for factor in (1.,.95,.85,.70,.55,.4,.25):
                at=np.interp(fraction*budget*factor,center_arc,running)
                paired=np.stack([_at_arc(path[:,arm],arcs[arm],at*ratio)
                                 for arm,ratio in enumerate((left,right))],axis=1)
                # Move the measured endpoints by the two reference displacements.
                executed=actual+(paired-seed)
                spans=_span(executed)
                if np.max(spans)>width+1e-7:
                    failures["span_expansion"]+=1
                    continue
                if not _legal_bridge(g,executed,cfg.dt_s,cfg):
                    failures["inverse_or_rate"]+=1
                    continue
                displacement=executed[-1].mean(axis=0)-state.xy
                progress=displacement@goal_delta/np.linalg.norm(goal_delta)
                if progress<.00025:
                    failures["no_forward_progress"]+=1
                    continue
                shrink=width-float(np.min(spans))
                late=forecast["status"]=="wait_one_cycle_late"
                hold=shrink<=cfg.hold_tolerance_m and not (late and spans[-1]<width-1e-6)
                if hold and late:
                    failures["hold_too_late"]+=1
                    continue
                velocity=np.diff(executed,axis=0)/cfg.dt_s
                jump=None if self.previous_velocity is None else float(
                    np.linalg.norm(velocity[0]-self.previous_velocity,axis=1).max())
                candidates.append((executed,velocity,jump,hold,paired,progress,shrink))
        best_contract_progress=max((v[5] for v in candidates if not v[3]),default=0.)
        def rank(candidate):
            _,_,jump,hold,_,progress,shrink=candidate
            slow=progress<cfg.contraction_progress_fraction*best_contract_progress
            return (not hold,slow if not hold else False,0. if hold else round(shrink,4),
                    -float(progress)+.012*(jump or 0.))
        candidates.sort(key=rank)
        for executed,velocity,jump,hold,paired,progress,_ in candidates:
            xy,yaw,q=_inverse_many(g,executed)
            states=[AmbState(*point,wrap_angle(angle),shape) for point,angle,shape in zip(xy,yaw,q)]
            if observed is not None and any(
                observed.swept_lower_bounds(g,a,[b])[0]<cfg.clearance_m for a,b in zip(states,states[1:])
            ):
                failures["observed_connector_blocked"]+=1
                continue
            target=states[-1]
            trace.update(status="proposed",decision="hold_actual" if hold else "contract",
                search=dict(rejections=dict(failures)),connected_state=asdict(target),
                execution_dt_s=cfg.dt_s,execution_substeps=[asdict(s) for s in states[1:]],
                bridge_preview_endpoints=executed.tolist(),paired_reference_world=paired.tolist(),
                commanded_span_m=float(_span(executed[-1])),actual_progress_delta_m=float(progress),
                actual_endpoint_travel_m=np.linalg.norm(np.diff(executed,axis=0),axis=2).sum(axis=0).tolist(),
                endpoint_velocity_jump_m_s=jump,connected_tip_velocity=velocity[-1].tolist(),
                seed_endpoint_shift_m=None if self.previous_seed is None else float(
                    np.linalg.norm(seed-self.previous_seed,axis=1).max()),
                endpoint_forward_offset_m=((executed[1:,1]-executed[1:,0])@
                    (goal_delta/np.linalg.norm(goal_delta))).tolist())
            return trace,target
        return dict(trace,status="no_feasible_short_endpoint_motion",search=dict(rejections=dict(failures))),None

    def accept(self,trace):
        self.previous_velocity=np.asarray(trace["connected_tip_velocity"])
        self.previous_seed=np.asarray(trace["seed"]["points_world"])
