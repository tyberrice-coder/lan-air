"""Check the actual takeoff poses in the trajectories sent to RViz."""
import pytest

from tabv_rviz.model import Config, collision_free, load_world
from tabv_rviz.planner import plan


def test_forest_goals_from_one_start_use_separate_crossings_and_ground_when_possible():
    world, start, _ = load_world('tabv')
    cfg = Config()
    takeoffs = []
    for goal in ((8., -5., 0.), (8., 4., 0.), (-5., 0., 0.)):
        path = plan(world, start, goal, cfg)
        assert (path[0].x, path[0].y, path[0].yaw) == pytest.approx(start)
        assert (path[-1].x, path[-1].y, path[-1].yaw) == pytest.approx(goal)
        assert path[-1].mode == 'GROUND'
        assert all(collision_free(world, pose, cfg) for pose in path)
        if goal[0] < 0.:
            assert all(pose.mode == 'GROUND' for pose in path)
            continue
        takeoff = [b for a, b in zip(path, path[1:])
                   if a.mode == 'GROUND' and b.mode == 'TAKEOFF']
        assert len(takeoff) == 1
        takeoffs.append(takeoff[0])

    # Alternative corridors are available in this fixed forest. Check that the
    # southern request selects a site meaningfully south of the northern one.
    assert takeoffs[1].y - takeoffs[0].y > 1.
