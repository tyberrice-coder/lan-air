from math import hypot, pi, radians, tan
from concurrent.futures import CancelledError

import pytest

from tabv_rviz.model import Box, Config, FOLDED, GROUND_BASE_Z, OPEN, Sample, World, collision_free
from tabv_rviz.prediction_search import horizon_plan


def test_goal_directed_search_publishes_a_real_horizon():
    world = World((-10., 10., -6., 6.), ())
    start = Sample(-6., 0., 0., 0., FOLDED, 'GROUND', 0.)
    for goal in ((6., 2., .8), (6., -2., -.8)):
        stats = {}
        path, raw = horizon_plan(world, start, goal, Config(), diagnostics=stats)
        assert stats['expanded'] and not stats['reached_goal']
        assert stats['prediction_extent'] >= 5.
        assert path[-1].y*goal[1] > 0
        assert hypot(path[-1].x-raw[-1].x, path[-1].y-raw[-1].y) < 1e-7
        assert all(p.mode == 'GROUND' for p in path)


def test_final_connector_preserves_heading_behind_the_robot():
    world = World((-4., 4., -4., 4.), ())
    start = Sample(0., 0., 0., 0., FOLDED, 'GROUND', 0.)
    path, raw = horizon_plan(world, start, (-.4, 0., pi/2), Config())
    assert path[-1].x == pytest.approx(-.4)
    assert path[-1].yaw == pytest.approx(pi/2)
    assert raw[1].x == raw[0].x


def test_prediction_crosses_a_low_continuous_observed_wall_and_lands():
    wall = Box(0., .15, -4., 4., 0., .55)
    world = World((-6., 6., -4., 4.), (wall,))
    start = Sample(-2., 0., 0., 0., FOLDED, 'GROUND', 0.)
    stats = {}
    path, raw = horizon_plan(world, start, (2., 0., 0.), Config(), diagnostics=stats)
    assert {'TAKEOFF','AIR','MORPH_AIR','LANDING'} <= {s.mode for s in path}
    assert raw[-1].x == pytest.approx(2.)
    assert stats['air_lattice_edges'] and stats['shot_edges']
    assert all(collision_free(world, s, Config()) for s in path)


def test_hover_prediction_finishes_landing_and_can_be_cancelled():
    world = World((-5., 5., -4., 4.), ())
    start = Sample(-2., 0., .9, 0., OPEN, 'AIR', 0.)
    goal = (1., 0., 0.)
    path, _ = horizon_plan(world, start, goal, Config())
    assert path[-1].mode == 'GROUND' and path[-1].x == pytest.approx(1.)
    with pytest.raises(CancelledError):
        horizon_plan(world, start, goal, Config(), cancelled=lambda: True)


def test_hover_retries_when_camera_alignment_sweeps_into_obstacle():
    from tabv_rviz.planner import _transfer, face_flight_motion, sample_ground_pieces
    from tabv_rviz.tabv_search import ZERO, _air_connector
    cfg = Config(forward_only=True, face_motion=True)
    start = Sample(0., 0., .8, 0., OPEN, 'AIR', 0.)
    z = start.z+GROUND_BASE_Z
    world = World((-5.,5.,-5.,5.), (Box(-.26,-.248,-.12,-.108,z-.04,z+.05),))
    landing = Sample(0., 3., cfg.trigger_height, 0., OPEN, 'AIR', 0.)
    direct = _air_connector(start, ZERO, landing, cfg)+_transfer(landing, False, cfg)
    samples = sample_ground_pieces(start, direct, cfg)
    assert all(collision_free(world, s, cfg) for s in samples)
    with pytest.raises(ValueError, match='flight sweep'):
        face_flight_motion(samples, world, cfg)
    adjusted, _ = horizon_plan(world, start, (0.,3.,0.), cfg)
    assert adjusted[-1].y > 2.5
    assert all(collision_free(world, s, cfg) for s in adjusted)


@pytest.mark.parametrize('pitch', [0., 12.])
def test_first_forest_image_keeps_ground_route_around_nearby_trees(pitch):
    from tabv_rviz.camera_map import CameraMap
    from tabv_rviz.depth_geometry import camera_pose, camera_rays
    from tabv_rviz.model import base_world_z, load_world
    truth, pose, goal = load_world('tabv')
    current = Sample(pose[0], pose[1], 0., pose[2], FOLDED, 'GROUND', 0.)
    origin, rotation = camera_pose((current.x, current.y, base_world_z(current)), current.yaw,
                                   pitch_down_deg=pitch)
    focal = 40/tan(radians(75/2))
    depth = truth.voxels.render_depth(camera_rays(80, 48, focal, focal), origin, rotation,
                                      .1, 6., distinguish_misses=True)
    observed = CameraMap(truth.bounds)
    observed.update(depth, (focal,0,39.5,0,focal,23.5,0,0,1), origin, rotation)
    stats = {}
    path, _ = horizon_plan(observed.prediction_world(), current, goal,
                           Config(forward_only=True, face_motion=True), diagnostics=stats)
    assert stats['prediction_extent'] >= 5. and stats['expanded'] > 0
    assert {s.mode for s in path} == {'GROUND'}
