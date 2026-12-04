import numpy as np
from cofl.experiments.cofm_multigap_evaluate import path_progress
from cofl.simulation.amb import AmbGeometry, AmbState
from cofl.experiments.cofm_multigap_evaluate import advance_endpoint_bounded
from cofl.planning.endpoint_flow import EndpointFlowConfig


def test_progress_projects_to_turning_path_not_start_goal_chord():
    path=np.array([[0.,0.],[2.,0.],[2.,3.]])
    assert path_progress(np.array([2.1,1.]),path)==3.


def test_coupled_widest_axis_cannot_follow_legacy_point_six_span():
    g=AmbGeometry(arm1_axis_offset_rad=np.pi/4)
    q=np.linspace(-.1,.1,2001)
    widths=np.array([g.outer_spans(v).max() for v in q])
    assert widths.min()>=.785-1e-9
    # Fixed-pair contraction is feasible, but expands the other pair instead.
    state=AmbState(0.,0.,-np.pi/4,-.01)
    assert np.argmax(g.outer_spans(state.q))==1
    assert abs(g.camera_pose(state)['heading_rad'])<1e-9
    contracted=AmbState(0.,0.,-np.pi/4,.1)
    np.testing.assert_allclose(g.outer_spans(contracted.q),[.97,.60])


def test_combined_motion_respects_solid_point_speed_bound():
    g=AmbGeometry(arm1_axis_offset_rad=np.pi/4);cfg=EndpointFlowConfig()
    a=AmbState(0,0,-np.pi/4,-.01);target=AmbState(1.,1.,.6,.09)
    b=advance_endpoint_bounded(g,a,target,cfg)
    # Inspect material samples around all rotor discs, as well as axis spans.
    def cloud(s):
        result=[]
        for _,p0,p1,r in g.parts(s):
            theta=np.linspace(0,2*np.pi,40)+s.yaw
            result.extend(p1+r*np.stack([np.cos(theta),np.sin(theta)],-1))
        return np.array(result)
    assert np.linalg.norm(cloud(b)-cloud(a),axis=1).max()/cfg.period_s<=.5+1e-10
