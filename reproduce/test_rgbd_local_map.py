from dataclasses import replace
import math
import numpy as np
import pytest

from cofl.planning.rgbd_local_map import (CameraIntrinsics,MappingConfig,build_local_map,
    solve_local_teacher,accumulate_local_maps,TranslatedGroundRaster,OCCUPIED,UNKNOWN)


def wall_map(**kwargs):
    return build_local_map(np.full((240,320),2.),np.ones((240,320),bool),
                           pose_xy=kwargs.pop('pose_xy',(0,0)),yaw_rad=kwargs.pop('yaw_rad',0),**kwargs)


def test_optical_depth_wall_projection_observed_free_and_unknown_are_distinct():
    m=wall_map()
    assert m.point_status((2,0))['status']=='observed_occupied'
    assert m.point_status((1,0))['status']=='observed_free'
    assert m.point_status((-1,0))['status']=='unobservable_unknown'
    assert m.point_status((0,0))['status']=='unobservable_unknown'
    assert m.bounds.xmin<0<m.bounds.xmax
    assert m.diagnostics['gt_or_navmesh_used'] is False
    assert np.allclose(m.x/.025,np.rint(m.x/.025))
    assert np.allclose(m.y/.025,np.rint(m.y/.025))


def test_invalid_depth_does_not_invent_free_space():
    d=np.zeros((240,320));d[0,:3]=[np.nan,np.inf,15.]
    m=build_local_map(d,np.ones_like(d,bool),pose_xy=(0,0),yaw_rad=0)
    assert m.unknown.all() and not m.free.any() and not m.occupied.any()
    m=build_local_map(np.full_like(d,2),np.zeros_like(d,bool),pose_xy=(0,0),yaw_rad=0)
    assert m.unknown.all()


def test_world_pose_and_negative_x_raster_origin_are_explicit():
    m=wall_map(pose_xy=(-.225,.375),yaw_rad=math.pi/2)
    assert m.point_status((-.225,2.375))['status']=='observed_occupied'
    assert m.point_status((-.225,1.375))['status']=='observed_free'
    assert m.raster.x_origin<0
    assert m.raster.is_free(np.array([[-.225,1.375]]))[0]
    assert m.raster.point_clearance(-.225,1.375)>0


def test_free_requires_whole_height_band_not_one_clear_ray():
    d=np.zeros((240,320));valid=np.zeros_like(d,bool);d[120]=2;valid[120]=True
    m=build_local_map(d,valid,pose_xy=(0,0),yaw_rad=0)
    assert m.free_voxels.any()
    assert not m.observed_free.any()
    assert m.occupied.any()


def test_unknown_goal_returns_unmeasurable_not_zero_vector_or_oracle_completion():
    m=wall_map()
    teacher,status=solve_local_teacher(m,(0,0),(-1,0))
    assert teacher is None and not status['measurable']
    assert status['status']=='goal_unobservable_unknown'
    assert solve_local_teacher(m,(0,0),(4,0))[1]['status']=='goal_outside_local_map'
    assert solve_local_teacher(m,(0,0),(2,0))[1]['status']=='goal_observed_occupied'


def test_observed_goal_can_generate_same_point_teacher_without_known_start():
    m=wall_map();teacher,status=solve_local_teacher(m,(0,0),(1,0))
    assert status['measurable'] and teacher is not None
    assert status['start']['status']=='unobservable_unknown'
    assert teacher.clearance_m==.02 and teacher.resolution==.025
    assert teacher.reachable[teacher.locate((1,0))]
    assert np.array_equal(teacher.world.raster.free,m.observed_free)


def test_optimistic_unknown_is_separate_explicit_assumption():
    m=wall_map(config=MappingConfig(unknown_policy='optimistic'))
    assert m.point_status((-1,0))==dict(status='unknown_assumed_free',can_plan=True)
    assert m.free.sum()>m.observed_free.sum()
    assert m.diagnostics['optimistic_is_perception_truth'] is False


def test_height_slice_is_not_ground_projection_of_all_endpoints():
    # Every valid endpoint is .20m below the camera, outside [.15,.25].
    intrinsics=CameraIntrinsics(1,1,1,1,.5,-.5)
    m=build_local_map([[.2]],[[True]],pose_xy=(0,0),yaw_rad=0,intrinsics=intrinsics)
    assert not m.occupied.any()
    assert m.free_voxels.any()


def test_configuration_rejects_nonintegral_band_and_malformed_mask():
    with pytest.raises(ValueError):MappingConfig(band_max_m=.26)
    with pytest.raises(ValueError):build_local_map(np.ones((240,320)),np.ones((1,1)),pose_xy=(0,0),yaw_rad=0)


def test_multiframe_accumulation_is_explicit_pose_aligned_and_frame_bounded():
    first=wall_map();second=wall_map(yaw_rad=math.pi/2)
    merged=accumulate_local_maps([first,second],max_frames=2)
    assert merged.point_status((1,0))['status']=='observed_free'
    assert merged.point_status((0,1))['status']=='observed_free'
    assert merged.point_status((2,0))['status']=='observed_occupied'
    assert merged.diagnostics['observation_frames']==2
    assert not merged.diagnostics['temporal_accumulation_is_singleframe_comparison']
    recent=accumulate_local_maps([first,second],max_frames=1)
    assert np.array_equal(recent.occupancy,second.occupancy)
