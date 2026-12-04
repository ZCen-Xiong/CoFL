import numpy as np
from types import SimpleNamespace
from cofl.experiments.cofm_map_benchmark import queries,local_teacher,optimistic,field_sampler
from cofl.planning.rgbd_local_map import LocalOccupancyMap,MappingConfig
from cofl.planning.configuration_field import PlanarWorld,Box2D


def test_unknown_goal_is_not_fabricated_as_supported_field():
    axis=np.arange(-.5,1.51,.025);shape=(4,len(axis),len(axis))
    m=LocalOccupancyMap(axis,axis,np.zeros(shape,bool),np.zeros(shape,bool),MappingConfig(),{})
    world=PlanarWorld('test',Box2D(0,1.4,0,1.4),(),(.2,.2),(1.,1.),None)
    teacher,status=local_teacher(m,world,np.array([.2,.2]))
    assert teacher is None and status['status']=='unobservable_unknown'
    assert np.isnan(field_sampler(teacher)(np.array([[.5,.5]]))).all()
    assumed=optimistic(m)
    teacher,status=local_teacher(assumed,world,np.array([.2,.2]))
    assert teacher is not None and status['status']=='unknown_assumed_free'
    assert m.unknown.all() and not m.free.any()


def test_queries_are_world_lattice_and_ignore_any_occupancy_labels():
    axis=np.arange(0,1.01,.025)
    q=queries(axis,axis,np.array([0.,0.]),0.,np.full((240,320),5.))
    assert len(q['world_xy'])>0
    assert len(q['world_index'])==len(np.unique(q['world_index']))
    np.testing.assert_allclose(q['world_xy']/.025,np.rint(q['world_xy']/.025),atol=1e-9)


def test_exact_free_boundary_sample_is_not_eroded_by_zero_times_nan():
    t=SimpleNamespace(x=np.array([0.,1.]),y=np.array([0.,1.]),
        vectors=np.ones((2,2,2)),reachable=np.array([[True,False],[True,False]]))
    sampler=field_sampler(t)
    np.testing.assert_allclose(sampler(np.array([[0.,.5]])),[[1.,1.]])
    assert np.isnan(sampler(np.array([[.1,.5]]))).all()
