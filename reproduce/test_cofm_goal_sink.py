import numpy as np
from cofl.planning.endpoint_flow import EndpointFlowConfig,EndpointFlowPlanner,pair_state


def test_two_endpoints_share_goal_distance_contraction_ratio_in_open_space():
    goal=np.array([5.,0.]);pair=np.array([[1.,.41],[1.,-.41]])
    planner=EndpointFlowPlanner(EndpointFlowConfig())
    path=planner._integrate(pair,lambda p:(goal-p)/5,lambda p:np.ones(p.shape[:-1],bool))
    center,width,_=pair_state(path);ratio=width/np.linalg.norm(goal-center,axis=1)
    assert len(path)>10 and np.allclose(ratio,ratio[0],rtol=0,atol=1e-12)
