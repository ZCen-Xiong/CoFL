import numpy as np
from cofl.experiments.cofm_gap_closed_loop import execute_period,observable_queries
from cofl.planning.endpoint_flow import EndpointFlowConfig,EndpointFlowPlanner


def reference(width=.8):
    return dict(cog_world=[[1.,0.]]*11,width_m=[width]*11,yaw_rad=[0.]*11)


def test_pursuit_does_not_teleport_to_forward_reference():
    result,status=execute_period(np.zeros(2),0.,.82,reference(),lambda p:np.ones(p.shape[:-1],bool),EndpointFlowConfig())
    assert status=='ok'
    assert np.allclose(result[0],[.04,0.])
    assert result[2]==.8


def test_collision_along_actual_chord_stops_execution():
    result,status=execute_period(np.zeros(2),0.,.82,reference(),lambda p:p[...,0]<.025,EndpointFlowConfig())
    assert result is None and status=='executed_chord_collision'


def test_span_rate_limit_is_enforced():
    result,status=execute_period(np.zeros(2),0.,.82,reference(.7),lambda p:np.ones(p.shape[:-1],bool),EndpointFlowConfig())
    assert result is None and status=='executed_span_rate_or_minimum'


def test_sensor_support_is_empty_without_valid_depth():
    labels=observable_queries(np.zeros(2),0.,np.zeros((24,32)),resolution=.1,radius=1.)
    assert len(labels['query'])==0


def test_sensor_queries_are_visible_and_world_ids_are_pose_stable():
    first=observable_queries(np.zeros(2),0.,np.ones((24,32))*4,resolution=.1,radius=1.)
    second=observable_queries(np.array([.1,0.]),0.,np.ones((24,32))*4,resolution=.1,radius=1.)
    assert len(first['query'])>0
    assert np.all(np.abs(first['query'][:,0])<=1) and np.all(first['query'][:,1]<=1)
    common,a,b=np.intersect1d(first['world_index'],second['world_index'],return_indices=True)
    assert len(common)>0 and np.allclose(first['world_xy'][a],second['world_xy'][b])


def test_coarse_pair_search_can_miss_a_valid_offset_corridor():
    def field(p):return np.broadcast_to([1.,0.],p.shape)
    def free(p):return np.abs(p[...,1]-.035)<=.43
    coarse=EndpointFlowPlanner(EndpointFlowConfig(),continuous=False)
    dense=EndpointFlowPlanner(EndpointFlowConfig(candidate_spacing_m=.025),continuous=False)
    assert coarse.plan(np.zeros(2),0.,.82,0.,field,free)['status']=='no_feasible_pair'
    assert dense.plan(np.zeros(2),0.,.82,0.,field,free)['status']=='ok'
