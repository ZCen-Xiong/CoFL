import numpy as np
from cofl.simulation.amb import AmbGeometry,AmbState
from cofl.experiments.cofm_closed_cached_audit import tips,describe

def test_tips_keep_physical_identity_across_selected_axis_change_and_missing_null():
    g=AmbGeometry(arm1_axis_offset_rad=np.pi/4);s=AmbState(1,2,yaw=.2,q=.04)
    for pair in [0,1]:
        inverse=g.state_from_pair(g.pair_from_state(s,pair),pair=pair,previous_yaw=s.yaw)
        np.testing.assert_allclose(tips(g,inverse),tips(g,s),atol=1e-12)
    assert describe([])==dict(count=0,mean=None,p95=None,max=None)
