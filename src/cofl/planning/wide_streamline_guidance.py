"""Search physically plausible forward pairs across the AMB's width range."""
from collections import Counter, deque
from dataclasses import asdict, replace

import numpy as np
from scipy.spatial import cKDTree

from cofl.planning.forward_endpoint_flow import ForwardEndpointConfig, _connector, _integrate, _seeds, _span
from cofl.runtime.temporal_field import rotation
from cofl.simulation.amb import AmbState, wrap_angle


WIDE_WIDTHS=(.60,.63,.66,.70,.74,.77,.80,.83,.86,.90,.94,.98,1.)
SEARCH_CONFIG=replace(ForwardEndpointConfig(),preview_s=.40,
                      forward_m=(.34,.43,.55,.72,.95,1.20),
                      lateral_m=(0.,-.13,.13,-.26,.26),
                      yaw_offsets_deg=(0.,-18.,18.,-36.,36.),
                      max_cross_seed_m=.34,max_velocity_jump_m_s=.23)


# Sensing geometry shared by measured-map, known-free and query-support code. Defaults are the historical
# 0.20 m camera with the 15-25 cm body band; an evaluator may set them per scene (camera_height, band).
# support_plane_m: height of the plane query points are projected onto for depth support (0 = floor projection, the
# historical rule; `_planesup` = motion-plane diagnostic; `_vplane` = user-confirmed 2026-12-06 virtual plane 0.25 m
# below the camera, i.e. the floor for the 0.25 m training camera and 0.60 m for a 0.85 m camera).
SENSING = dict(camera_height_m=.20, band_min_m=.15, band_max_m=.25, support_plane_m=0.)
VIRTUAL_PLANE_BELOW_CAMERA_M = .25


def support_plane_for(method, camera_height_m, band):
    """Query-support plane height for a named method (see SENSING)."""
    if method.endswith("_planesup"):
        return sum(band) / 2
    if method.endswith("_vplane"):
        return max(0., float(camera_height_m) - VIRTUAL_PLANE_BELOW_CAMERA_M)
    return 0.


def set_sensing_geometry(camera_height_m=.20, band_min_m=.15, band_max_m=.25, support_plane_m=0.):
    if not band_min_m < band_max_m:
        raise ValueError("Ordered band required")
    SENSING.update(camera_height_m=float(camera_height_m), band_min_m=float(band_min_m), band_max_m=float(band_max_m),
                   support_plane_m=float(support_plane_m))


class ObservedSurfaces:
    """Recent depth hits in the 15–25 cm band. Unseen space remains unknown."""
    def __init__(self,max_frames=18):
        self.history=deque(maxlen=max_frames)
        self.index=None

    def update(self,depth,valid,xy,heading,cell=.025):
        h,w=depth.shape
        vv,uu=np.nonzero(valid & np.isfinite(depth)&(depth>.05)&(depth<4.))
        d=depth[vv,uu]
        z=SENSING['camera_height_m']-(vv+.5-h/2)*d/(w/2)
        good=(z>=SENSING['band_min_m'])&(z<=SENSING['band_max_m'])
        projected=np.column_stack((d[good],-(uu[good]+.5-w/2)*d[good]/(w/2)))
        points=projected@rotation(heading).T+xy
        bins=np.unique(np.rint(points/cell),axis=0)
        self.history.append(bins)
        world=np.unique(np.concatenate(self.history,axis=0),axis=0)*cell
        self.index=cKDTree(world) if len(world) else None
        return int(len(world))

    def point_clearance(self,points):
        if self.index is None:
            return np.full(len(points),5.)
        return self.index.query(points)[0]-.025*np.sqrt(2)/2

    def opening_hint(self,state,heading,goal):
        """A numeric visual subgoal from two measured, opposing boundary hits."""
        if self.index is None:
            return None
        rot=rotation(heading)
        cloud=(self.index.data-state.xy)@rot
        target=(goal-state.xy)@rot
        best=None
        for distance in np.arange(.55,1.66,.11):
            band=np.sort(np.unique(cloud[abs(cloud[:,0]-distance)<.11,1]))
            if len(band)<2:
                continue
            for lo,hi in zip(band,band[1:]):
                if not .66<=hi-lo<=1.20:
                    continue
                lateral=(lo+hi)/2
                if abs(lateral)>.65*distance:
                    continue
                d=np.array([distance,lateral]);norm=np.linalg.norm(d)
                if target@d < .10*norm:
                    continue
                samples=state.xy+(np.linspace(.20,1.0,17)[:,None]*d)@rot.T
                if self.point_clearance(samples).min()<.10:
                    continue
                desired_y=distance*np.clip(target[1]/max(target[0],.25),-.9,.9)
                rank=abs(lateral-desired_y)+.22*distance-.12*(hi-lo)
                if best is None or rank<best[0]:
                    # Put the subgoal beyond the opening so the field is not
                    # trained/queried to converge in the middle of the aperture.
                    point=state.xy+np.array([distance+.55,lateral])@rot.T
                    best=(rank,point,dict(width_m=float(hi-lo),forward_m=float(distance),lateral_m=float(lateral)))
        return None if best is None else best[1:]

    def swept_lower_bounds(self,geometry,start,targets):
        """Batched measured-evidence check sampled along each physical connector."""
        if len(targets)==0:
            return np.empty(0)
        steps=np.linspace(0,1,7)
        xy=np.array([t.xy-start.xy for t in targets])
        yaw=np.array([wrap_angle(t.yaw-start.yaw) for t in targets])
        q=np.array([t.q-start.q for t in targets])
        angle=start.yaw+steps[None,:,None]*yaw[:,None,None]+geometry.arm1_axis_offset_rad+np.arange(4)*np.pi/2
        arms=geometry.e0_m+(start.q+steps[None,:,None]*q[:,None,None])*[1,-1,1,-1]
        center=start.xy+steps[None,:,None]*xy[:,None,:]
        arm_dir=np.stack((np.cos(angle),np.sin(angle)),axis=-1)
        end=center[:,:,None,:]+arms[:,:,:,None]*arm_dir
        samples=end[:,:,:,None,:]+(center[:,:,None,None,:]-end[:,:,:,None,:])*np.linspace(0,1,25)[None,None,None,:,None]
        dim=samples.shape
        c1=(self.point_clearance(samples.reshape(-1,2)).reshape(dim[:-1])-.025-.4/48).min(axis=(1,2,3))
        dims=end.shape
        c2=(self.point_clearance(end.reshape(-1,2)).reshape(dims[:-1])-
            [geometry.rotor_radius_13_m,geometry.rotor_radius_24_m,
             geometry.rotor_radius_13_m,geometry.rotor_radius_24_m]).min(axis=(1,2))
        c3=(self.point_clearance(center.reshape(-1,2)).reshape(center.shape[:-1])-geometry.body_radius_m).min(axis=1)
        bound=(np.linalg.norm(xy,axis=1)+abs(q)+.5*abs(yaw))/12
        return np.minimum.reduce((c1,c2,c3))-bound


class WideStreamlineGuidance:
    """Ordered transverse path ranking. The evaluator owns the truth safety veto."""

    def __init__(self,geometry,config=SEARCH_CONFIG):
        self.geometry=geometry
        self.config=config
        self.previous_velocity=None

    def candidates(self,state,field,spans=WIDE_WIDTHS,*,prefer_parallel=False):
        cfg=self.config
        g=self.geometry
        heading=g.camera_pose(state)["heading_rad"]
        seeds=_seeds(state,heading,spans,cfg)
        paths,vectors,scales,stops=_integrate(seeds,field,cfg,g)
        steps=round(cfg.period_s/cfg.dt_s)
        failures=Counter()
        alternatives=[]
        actual_span=g.outer_spans(state.q)[1]
        current_tips=g.pair_from_state(state,1)
        visible_seed_widths=_span(seeds)
        supported_at_seed=np.isfinite(vectors[0]).all(axis=(1,2))
        supported_prefix=np.isfinite(paths[steps]).all(axis=(1,2))
        for i in np.flatnonzero(supported_prefix):
            path=paths[:,i];end=int(np.isfinite(path[:,0,0]).sum());path=path[:end]
            a=g.state_from_pair(path[0],pair=1,previous_yaw=state.yaw)
            b=g.state_from_pair(path[steps],pair=1,previous_yaw=a.yaw)
            con=_connector(g,state,(a,b),cfg,False)
            if con is None:
                failures["cannot_connect_to_tangent"]+=1
                continue
            target,cross=con
            tips=g.pair_from_state(target,1)
            velocity=(tips-current_tips)/cfg.period_s
            jump=float(np.linalg.norm(velocity-self.previous_velocity,axis=1).max()) if self.previous_velocity is not None else 0.
            if jump>cfg.max_velocity_jump_m_s:
                failures["velocity_jump"]+=1
                continue
            shift=target.xy-state.xy
            tangent=b.xy-a.xy;norm=np.linalg.norm(tangent)
            if norm<1e-9 or shift@tangent/norm<.004:
                failures["low_field_progress"]+=1
                continue
            expected_span=g.outer_spans(target.q)[1]
            span_delta=abs(expected_span-actual_span)
            seed_offset=np.linalg.norm(a.xy-state.xy)
            # Prefer forward progress driven by the reference's tangent. Nominal
            # width is a soft preference; width changes need numerical support.
            rank=(1.8*cross + .10*abs(wrap_angle(b.yaw-state.yaw))+
                  .55*jump + .9*span_delta + .8*abs(expected_span-.80)
                  + .08*seed_offset - 3.*float(shift@tangent/norm))
            if prefer_parallel:
                flow=tangent/norm
                yaw=g.camera_pose(b)["heading_rad"]
                alignment=flow@np.array([np.cos(yaw),np.sin(yaw)])
                d0=path[steps,0]-path[0,0];d1=path[steps,1]-path[0,1]
                agreement=(d0@d1)/max(np.linalg.norm(d0)*np.linalg.norm(d1),1e-8)
                rank+=.35*(1-alignment)+.28*(1-agreement)
            alternatives.append(dict(rank=rank,target=target,tip_velocity=velocity,jump=jump,
                   path=path,vectors=vectors[:end-1,i],scales=scales[:end-1,i],stop=str(stops[i]),
                   initial_width=float(visible_seed_widths[i]),target_width=float(expected_span),
                   cross_track=float(cross),field_progress=float(shift@tangent/norm)))
        def widths(mask):
            return dict(Counter(str(round(float(x),2)) for x in visible_seed_widths[mask]))
        stats=dict(seeds=len(seeds),visible_seed_spans=widths(supported_at_seed),
                   complete_prefix_spans=widths(supported_prefix),rejections=dict(failures),
                   connectable_spans=dict(Counter(str(round(o["initial_width"],2)) for o in alternatives)))
        return alternatives,stats

    def plan(self,state,field,observed=None,*,preview=False,retime=False,sensor_margin=.02,prefer_parallel=False):
        alternatives,stats=self.candidates(state,field,prefer_parallel=prefer_parallel)
        if not alternatives:
            return dict(status="no_connectable_flow_pair",search=stats),None
        ranked=sorted(alternatives,key=lambda a:a["rank"])
        if observed is None:
            pick=ranked[0]
        else:
            pick=None
            tested=0
            if preview:
                # Retain several references at every span before applying the
                # cap, so near-identical nominal pairs cannot crowd out narrower routes.
                by_span=Counter()
                diverse=[]
                for candidate in ranked:
                    key=round(candidate["initial_width"],2)
                    if by_span[key]<12:
                        diverse.append(candidate)
                        by_span[key]+=1
                ranked=diverse
            cap=min(len(ranked),156 if preview else 120)
            for i in range(0,cap,16):
                group=ranked[i:min(i+16,cap)]
                margins=observed.swept_lower_bounds(self.geometry,state,[x["target"] for x in group])
                tested+=len(group)
                viable=np.flatnonzero(margins>=sensor_margin)
                if preview:
                    filtered=[]
                    for j in viable:
                        path=group[j]["path"]
                        sample_ids=sorted({0,len(path)//2,len(path)-1})
                        ref=[self.geometry.state_from_pair(path[k],pair=1,previous_yaw=state.yaw)
                             for k in sample_ids]
                        # Preview queries test only observed hits. They don't
                        # supply a replacement path or classify unknown as free.
                        marks=[observed.swept_lower_bounds(self.geometry,t,[t])[0] for t in ref]
                        if min(marks)>=sensor_margin:
                            filtered.append(j)
                    viable=filtered
                if len(viable):
                    pick=group[int(viable[0])]
                    pick["observed_clearance_bound_m"]=float(margins[viable[0]])
                    break
            stats["measured_collision_tested"]=tested
            if pick is None and retime:
                # Keep the inverse q/yaw from the same two streamlines and
                # slow only COG advance. This lets a visible obstruction
                # trigger reshaping before the next translation, using no oracle.
                tips0=self.geometry.pair_from_state(state,1)
                slowed=[]
                for c in ranked[:156]:
                    z=c["target"]
                    if abs(z.q-state.q)<.002 and abs(wrap_angle(z.yaw-state.yaw))<.025:
                        continue
                    for scale in (.55,.20,0.):
                        target=AmbState(*(state.xy+scale*(z.xy-state.xy)),z.yaw,z.q)
                        velocity=(self.geometry.pair_from_state(target,1)-tips0)/self.config.period_s
                        jump=(float(np.linalg.norm(velocity-self.previous_velocity,axis=1).max())
                              if self.previous_velocity is not None else 0.)
                        if jump<=self.config.max_velocity_jump_m_s:
                            slowed.append(dict(c,target=target,tip_velocity=velocity,jump=jump,
                                field_progress=scale*c["field_progress"],retimed_translation_fraction=scale,
                                rank=c["rank"]+.11*(1-scale)))
                slowed.sort(key=lambda c:c["rank"])
                for i in range(0,len(slowed),16):
                    group=slowed[i:i+16]
                    margins=observed.swept_lower_bounds(self.geometry,state,[x["target"] for x in group])
                    viable=np.flatnonzero(margins>=sensor_margin)
                    if len(viable):
                        pick=group[int(viable[0])]
                        pick["observed_clearance_bound_m"]=float(margins[viable[0]])
                        break
                stats["retimed_candidates"]=len(slowed)
            if pick is None:
                return dict(status="observed_obstacle_blocks_ranked_pairs",search=stats),None
        a=pick["path"]
        raw=[];prev=state.yaw
        for p in a:
            x=self.geometry.state_from_pair(p,pair=1,previous_yaw=prev)
            if not np.allclose(self.geometry.pair_from_state(x,1),p,atol=1e-7,rtol=0):
                raise ValueError("Ordered Arm2/4 inverse mismatch")
            raw.append(asdict(x));prev=x.yaw
        target=pick["target"]
        return dict(status="proposed",search=stats,measured_clearance_bound_m=pick.get("observed_clearance_bound_m"),
                    raw_endpoints_world=a.tolist(),raw_vectors_world=pick["vectors"].tolist(),
                    integration_scales=pick["scales"].tolist(),raw_inverse=raw,raw_stop=pick["stop"],
                    connected_state=asdict(target),connected_tip_velocity=pick["tip_velocity"].tolist(),
                    initial_reference_span_m=pick["initial_width"],commanded_span_m=pick["target_width"],
                    translation_fraction=pick.get("retimed_translation_fraction",1.),
                    connector_tip_jump_m_s=pick["jump"],connector_cross_track_m=pick["cross_track"],
                    connector_field_progress_m=pick["field_progress"]),target

    def accept(self,trace):
        self.previous_velocity=np.asarray(trace["connected_tip_velocity"])
