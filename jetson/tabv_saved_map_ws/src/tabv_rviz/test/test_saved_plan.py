from concurrent.futures import CancelledError

import numpy as np
import pytest

from tabv_rviz.model import Config, FOLDED, Sample, collision_free
from tabv_rviz.saved_octomap import BinaryOctomap
from tabv_rviz.saved_plan import _check_reference, plan_saved_route


def measured_room():
    cells = np.zeros((68, 16, 22), dtype=np.int8)
    cells[:, :, 0] = 1
    return cells


def floor_map(cells):
    # A real hand-held VIO origin can be well above the floor.
    return BinaryOctomap(cells, (-24, -8, -10), .1).planning_map(-.9)


def test_joins_predictions_through_the_final_pose_without_duplicate_times():
    room = floor_map(measured_room())
    start = (-1.4, 0., 0.)
    goal = (3.1, 0., .4)
    route, raw, stats = plan_saved_route(room, start, goal, 1.6)
    assert stats['reached_goal'] and stats['segments'] > 1
    assert stats['modes'] == ['GROUND']
    for path in (route, raw):
        assert (path[-1].x, path[-1].y, path[-1].yaw) == pytest.approx(goal)
        assert path[0].t == 0 and all(b.t > a.t for a, b in zip(path, path[1:]))
        assert all(s.z == pytest.approx(0.) for s in path)


def test_observed_wall_and_air_transfer_follow_existing_tabv_modes():
    cells = measured_room()
    cells[23:25, :, 1:6] = 1
    room = floor_map(cells)
    route, _, stats = plan_saved_route(room, (-1.8, 0., 0.), (1.7, 0., 0.))
    assert stats['modes'] == ['GROUND', 'TAKEOFF', 'MORPH_AIR', 'AIR',
                              'MORPH_AIR', 'LANDING', 'GROUND']
    assert route[-1].x == pytest.approx(1.7)


def test_room_with_a_tall_box_uses_a_supported_ground_detour():
    # 5.2 x 3.2 m surveyed room, floor 0.9 m below VIO global origin.
    # The 0.6 x 0.8 x 1.8 m box blocks the direct line, with 1.2 m
    # of observed, floor-supported passage on either side.
    cells = np.zeros((52, 32, 21), dtype=np.int8)
    cells[:, :, 0] = 1
    cells[23:29, 12:20, 1:19] = 1
    room = BinaryOctomap(cells, (-26, -16, -10), .1).planning_map(-.9)
    start, goal = (-1.9, 0., 0.), (1.9, 0., 0.)
    route, raw, stats = plan_saved_route(room, start, goal)
    assert stats['reached_goal'] and stats['modes'] == ['GROUND']
    for path in (raw, route):
        assert (path[0].x, path[0].y, path[0].yaw) == pytest.approx(start)
        assert (path[-1].x, path[-1].y, path[-1].yaw) == pytest.approx(goal)
        crossing = [s for s in path if abs(s.x) < .3]
        assert crossing and min(abs(s.y) for s in crossing) > .4
        assert all(s.mode == 'GROUND' and s.z == pytest.approx(0.) for s in path)
        assert _check_reference(path, room.world(), Config(), None)


def test_ground_checks_support_across_the_whole_footprint():
    cells = measured_room()
    cells[23, :, 0] = -1
    room = floor_map(cells)
    with pytest.raises(ValueError, match='Start needs continuous observed floor'):
        plan_saved_route(room, (0., 0., 0.), (.4, 0., 0.))


def test_unknown_voxel_between_clear_poses_blocks_the_swept_reference():
    cells = measured_room()
    cells[24, :, 1] = -1
    world = floor_map(cells).world()
    path = [Sample(x, 0., 0., 0., FOLDED, 'GROUND', t) for x, t in ((-.5, 0.), (.5, 2.))]
    cfg = Config()
    assert all(collision_free(world, s, cfg) for s in path)
    assert not _check_reference(path, world, cfg, None)


def test_cancelled_plan_does_not_return_an_existing_prefix():
    with pytest.raises(CancelledError):
        plan_saved_route(floor_map(measured_room()), (-1., 0., 0.), (1., 0., 0.),
                         cancelled=lambda: True)
