"""Regression for ground travel between two disconnected flight crossings."""
from tabv_rviz.model import Box, Config, FOLDED, Sample, World, collision_free, load_world
from tabv_rviz.planner import plan
from tabv_rviz.tabv_topology import bridge_candidates


def test_two_walls_with_a_low_ground_passage_between_them():
    world = World((-.9, 7., -1., 1.), (
        Box(1.5, 1.7, -1., 1., 0., .52),
        Box(4.7, 4.9, -1., 1., 0., .60),
        Box(2.8, 3.7, -1., 1., .25, 2.5),
    ))
    cfg, stats = Config(), {}
    path = plan(world, (0., 0., 0.), (6., 0., 0.), cfg, stats)
    assert len(stats['flight_segments']) == 2
    assert all(collision_free(world, p, cfg) for p in path)
    assert all(p.mode == 'GROUND' for p in path if 2.8 <= p.x <= 3.7)
    for leg in stats['flight_segments']:
        assert abs(leg['start_xyz'][2] - cfg.trigger_height) < 1e-8
        assert abs(leg['end_xyz'][2] - cfg.trigger_height) < 1e-8


def test_first_bridge_changes_with_goal_along_an_unbroken_wall():
    world = World((-5., 6., -7., 7.), (Box(.8, 1.2, -7., 7., 0., .65),))
    source = Sample(-3., 0., 0., 0., FOLDED, 'GROUND', 0.)
    for sign in (-1, 1):
        target = Sample(4., sign*5., 0., 0., FOLDED, 'GROUND', 0.)
        departure, arrival = next(bridge_candidates(world, source, target, Config()))
        assert departure.x < .8 < 1.2 < arrival.x
        assert sign*departure.y > 1.
        assert sign*(arrival.y-departure.y) > .1


def test_forest_southern_and_northern_goals_propose_different_crossings():
    world, start, _ = load_world('tabv')
    cfg = Config()
    source = Sample(start[0], start[1], 0., start[2], FOLDED, 'GROUND', 0.)
    for y in (-8., 8.):
        target = Sample(8., y, 0., 0., FOLDED, 'GROUND', 0.)
        assert collision_free(world, target, cfg)
        departure, arrival = next(bridge_candidates(world, source, target, cfg))
        assert departure.x < 0. < arrival.x
        assert departure.y*y > 0. and arrival.y*y > 0.
