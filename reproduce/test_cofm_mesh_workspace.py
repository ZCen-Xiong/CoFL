import numpy as np
from cofl.experiments.cofm_mesh_workspace import WorkspaceBoundedRaster
from cofl.planning.rgbd_local_map import TranslatedGroundRaster
from cofl.planning.configuration_field import Box2D


def test_exact_task_edge_limits_padded_mesh_cells():
    raster=TranslatedGroundRaster(np.ones((41,41),bool),.025,-.5,-.5)
    bounded=WorkspaceBoundedRaster(raster,Box2D(-.44,.44,-.44,.44))
    x=np.array([.42,.45]);y=np.zeros(2)
    assert np.allclose(bounded.point_clearance(x,y),[.02,-.01])
    assert bounded.is_free(np.stack([x,y],axis=-1)).tolist()==[True,False]
    assert not bounded.free[:,0].any()
    assert bounded.rectangle_clearance(.40,.43,-.03,.03)<=.01000001
