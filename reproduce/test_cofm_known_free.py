"""Known-free measured map (overnight-20261205 B5/B6): unseen space is not free."""
import numpy as np

from cofl.experiments.cofm_actual_endpoint_closed_loop import GEOMETRY
from cofl.planning.known_free import KnownFreeSurfaces, body_points
from cofl.simulation.amb import AmbState

START = AmbState(0., 0., -np.pi / 4, 0.)          # camera (Arm1) heading 0 rad


def _flat(depth=2.):
    return np.full((240, 320), depth), np.ones((240, 320), bool)


def test_occupied_footprint_is_known_free():
    k = KnownFreeSurfaces(18, origin=START.xy)
    k.mark_body(GEOMETRY, START)
    assert k.known(body_points(GEOMETRY, START)).all()


def test_motion_into_never_seen_space_is_blocked():
    k = KnownFreeSurfaces(18, origin=START.xy)
    k.mark_body(GEOMETRY, START)
    ahead = AmbState(.04, 0., START.yaw, 0.)
    assert k.swept_lower_bounds(GEOMETRY, START, [ahead])[0] < 0


def test_frustum_and_approach_history_make_space_known():
    k = KnownFreeSurfaces(18, origin=START.xy)
    heading = GEOMETRY.camera_pose(START)["heading_rad"]
    for back in (.6, .4, .2, 0.):
        pose = AmbState(-back, 0., START.yaw, 0.)
        k.mark_body(GEOMETRY, pose)
        k.observe_free(*_flat(), pose.xy, heading)
    for target in (AmbState(.04, 0., START.yaw, 0.), AmbState(0., .04, START.yaw, 0.)):
        assert k.swept_lower_bounds(GEOMETRY, START, [target])[0] > 0


def test_free_space_stops_before_the_first_band_hit():
    k = KnownFreeSurfaces(18, origin=START.xy)
    k.observe_free(*_flat(.5), START.xy, 0.)
    assert k.known(np.array([[.40, 0.]]))[0]
    assert not k.known(np.array([[.60, 0.]]))[0]
