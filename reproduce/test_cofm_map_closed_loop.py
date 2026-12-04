import numpy as np
from cofl.experiments.cofm_map_closed_loop import point_step
from cofl.planning.endpoint_flow import EndpointFlowConfig
from cofl.simulation.amb import AmbState


def test_point_control_missing_field_stops_without_goal_fallback():
    state=AmbState(1.,2.,-np.pi/4,-.01);seen=[]
    def missing(p):seen.append(p.copy());return np.full_like(p,np.nan)
    result,status=point_step(state,missing,EndpointFlowConfig())
    assert result is None and status=='field_support_missing'
    np.testing.assert_allclose(seen[0],[[1.35,2.]])


def test_point_update_keeps_original_rate_and_camera_mount():
    state=AmbState(0.,0.,-np.pi/4,-.01)
    nxt,status=point_step(state,lambda p:np.tile([1.,0.],(len(p),1)),EndpointFlowConfig())
    assert status=='ok'
    np.testing.assert_allclose(nxt.xy,[.04,0.])
    assert nxt.yaw==state.yaw and nxt.q==state.q
