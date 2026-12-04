"""Diagnostic: protect the seed query against a one-centimetre sampling perturbation."""

from dataclasses import dataclass

import numpy as np

from cofl.planning.transverse_endpoint_flow import TransverseEndpointPlanner
from cofl.planning.transverse_span_fit import SpanFitConfig, TransverseSpanFitPlanner, common_station_reference


@dataclass(frozen=True)
class SeedMarginConfig(SpanFitConfig):
    seed_support_margin_m: float = .01


class _SeedMargin:
    def select_seed(self,state,goal,field):
        m=self.config.seed_support_margin_m
        support=getattr(field,"query_supported",None)

        def robust_field(points):
            probes=points[:,None]+np.array([[0.,0.],[m,0.],[-m,0.],[0.,m],[0.,-m]])
            flat=probes.reshape(-1,2)
            supported=(support(flat) if support else
                       np.isfinite(field(flat)).all(axis=1)).reshape(-1,5).all(axis=1)
            # Selection only asks whether two points support a finite vector.
            result=np.full_like(points,np.nan)
            if supported.any():
                result[supported]=field(points[supported])
            return result

        seed,trace=super().select_seed(state,goal,robust_field)
        trace["seed_support_margin_m"]=m
        return seed,trace


class TransverseMarginPlanner(_SeedMargin,TransverseEndpointPlanner):
    def __init__(self,geometry,config=SeedMarginConfig()):
        super().__init__(geometry,config)


class TransverseMarginFitPlanner(_SeedMargin,TransverseSpanFitPlanner):
    def __init__(self,geometry,config=SeedMarginConfig()):
        super().__init__(geometry,config)


@dataclass(frozen=True)
class FlowPrefixConfig(SpanFitConfig):
    seed_prefix_steps: int = 3


class TransversePrefixFitPlanner(TransverseSpanFitPlanner):
    """Independent variant that advances past seeds without a supported prefix."""

    def __init__(self,geometry,config=FlowPrefixConfig()):
        super().__init__(geometry,config)

    def select_seed(self,state,goal,field):
        cfg=self.config
        progress=np.linspace(0.,1.,cfg.num_steps)[:cfg.seed_prefix_steps]
        steps=cfg.policy_dt/((1.-progress)+cfg.time_scale_bias*progress**cfg.time_scale_power)

        def prefix_field(points):
            initial=field(points)
            values=initial
            result=initial.copy()
            indices=np.arange(len(points))
            for step in steps:
                real=np.isfinite(values).all(axis=1)&(np.linalg.norm(values,axis=1)>1e-8)
                result[indices[~real]]=np.nan
                indices=indices[real]
                if not len(indices):
                    return result
                points=points[real]+step*values[real]
                values=field(points)
            result[indices[~np.isfinite(values).all(axis=1)]]=np.nan
            return result

        seed,trace=super().select_seed(state,goal,prefix_field)
        trace["seed_prefix_steps"]=cfg.seed_prefix_steps
        return seed,trace


class _ConePreview:
    def _integrate(self,seed,field):
        return super()._integrate(seed,getattr(field,"query_cone",field))


class TransverseConePreviewPlanner(_ConePreview,TransverseEndpointPlanner):
    """Use measured support for seeds and the inferred cone for reference continuation."""


class TransverseConePreviewFitPlanner(_ConePreview,TransverseSpanFitPlanner):
    """Hold projected span while allowing inferred, occluded preview points."""


class TransverseStationFitPlanner(TransverseConePreviewFitPlanner):
    """Pair both streamlines at identical longitudinal sections after injection."""

    def _paired_references(self,path,requested,goal_axis):
        paired=common_station_reference(path,goal_axis)
        stations=(paired[:,0]-paired[0,0])@goal_axis
        if stations[-1]<=1e-8:
            return

        def sample(progress):
            return np.stack([np.column_stack([np.interp(progress,stations,paired[:,arm,axis])
                                               for axis in (0,1)]) for arm in (0,1)],axis=1)
        yield stations,sample

    def plan(self,state,field,observed=None,*,goal,feedback_speed=None,**kwargs):
        trace,target=super().plan(state,field,observed,goal=goal,feedback_speed=feedback_speed,**kwargs)
        trace["pairing"]="same_longitudinal_section"
        return trace,target
