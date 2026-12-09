from dataclasses import replace
from math import cos, hypot, pi, sin

import pytest

from tabv_rviz.execution import Motion, wrap
from tabv_rviz.model import Box, Config, FOLDED, Sample, World, body_pose_clear, base_height, has_reverse_ground_motion
from tabv_rviz.planner import forward_ground_connection, ground_forward_arc, plan, sample_ground_pieces


def pose(x, y, yaw):
    return Sample(x, y, 0., yaw, FOLDED, 'GROUND', 0.)


def test_goal_behind_requires_turning_first_and_retains_final_yaw():
    cfg = Config(forward_only=True)
    start, goal = pose(0., 0., 0.), pose(-.8, 0., .65)
    pieces = forward_ground_connection(start, goal, cfg)
    assert len(pieces) == 3
    assert pieces[0].end().x == pytest.approx(start.x)
    assert abs(pieces[0].end().yaw) == pytest.approx(pi)
    path = sample_ground_pieces(start, pieces, cfg)
    assert not has_reverse_ground_motion(path)
    robot = Motion((start.x, start.y, start.yaw), cfg)
    robot.follow(path)
    pivoted = False
    for _ in range(int((path[-1].t + 6.)/.01)):
        if not robot.running:
            break
        old_left, old_right = robot.left, robot.right
        robot.advance(.01)
        pivoted |= robot.left * robot.right < -1e-6
        assert (robot.left + robot.right)/2 >= -1e-10
        assert robot.vx*cos(robot.yaw) + robot.vy*sin(robot.yaw) >= -1e-10
        assert max(abs(robot.left-old_left), abs(robot.right-old_right)) <= cfg.track_accel*.01 + 1e-8
    assert not robot.running and pivoted
    assert hypot(robot.x-goal.x, robot.y-goal.y) < .003
    assert abs(wrap(robot.yaw-goal.yaw)) < .005


def test_known_map_planner_and_legacy_gear_selection():
    world = World((-2., 2., -2., 2.), ())
    start, end = (0., 0., 0.), (-.8, 0., 0.)
    forward = plan(world, start, end, Config(forward_only=True))
    baseline = plan(world, start, end, Config())
    assert not has_reverse_ground_motion(forward)
    assert has_reverse_ground_motion(baseline)
    with pytest.raises(ValueError, match='forward ground'):
        Motion(start, Config(forward_only=True)).follow(baseline)
    with pytest.raises(ValueError, match='nonnegative'):
        ground_forward_arc(pose(*start), -.8, 0., Config())


def test_local_air_reference_can_end_in_a_stationary_hover():
    cfg = Config(forward_only=True)
    robot = Motion((0., 0., 0.), cfg)
    start = replace(pose(0., 0., 0.), z=.3, alpha=0., mode='AIR')
    robot.z, robot.alpha, robot.mode = start.z, start.alpha, start.mode
    robot.follow([start, replace(start, z=.55, t=1.)])
    for _ in range(400):
        if not robot.running:
            break
        robot.advance(.01)
    assert not robot.running and robot.mode == 'AIR'
    assert abs(robot.z-.55) <= .001


def test_checked_advance_rejects_obstacle_and_keeps_last_valid_feedback_pose():
    cfg = Config(forward_only=True)
    robot = Motion((0.,0.,0.),cfg)
    start, goal = pose(0.,0.,0.), pose(1.5,0.,0.)
    path = sample_ground_pieces(start, forward_ground_connection(start,goal,cfg), cfg)
    robot.follow(path)
    # A later observation places an obstacle across a previously committed path.
    observed = World((-2.,2.,-2.,2.), (Box(.9,.95,-.6,.6,0.,.6),))
    assert robot.advance_checked(path[-1].t+1.,observed) is False
    assert not robot.running and 0.1 < robot.x < .9
    assert body_pose_clear(observed,robot.x,robot.y,base_height(robot.alpha),robot.yaw,robot.alpha)
    assert robot.left == robot.right == robot.vx == robot.vy == robot.omega == 0.
    assert robot.reference.x == robot.x


@pytest.mark.parametrize('finishing', (False,True))
def test_checked_yaw_sweep_checks_between_clear_endpoints(monkeypatch, finishing):
    from tabv_rviz import execution

    p = pose(0.,0.,0.)
    robot = Motion((0.,0.,0.), Config(forward_only=True))
    robot.follow([p, replace(p,yaw=.06,t=.02)])
    robot.left, robot.right = -.39,.39
    if finishing:
        # Test the closed-loop heading correction after the reference time expires.
        robot.index, robot.clock = 1,.02
    seen = []
    def clear(world,x,y,z,yaw,alpha):
        seen.append(yaw)
        return not .02 < yaw < .04
    monkeypatch.setattr(execution,'body_pose_clear',clear)
    empty = World((-2.,2.,-2.,2.), ())
    assert robot.advance_checked(.02,empty) is False
    assert any(.02 < yaw < .04 for yaw in seen)
    assert robot.yaw == 0. and robot.left == robot.right == 0.
    assert not robot.running


def test_checked_start_uses_only_observed_envelope_and_leaves_unknowns_intact():
    import numpy as np
    from tabv_rviz.camera_map import CameraMap

    cfg = Config(forward_only=True)
    m = CameraMap((-2.,2.,-2.,2.))
    robot = Motion((0.,0.,0.),cfg)
    m.seed_body(0.,0.,base_height(FOLDED),0.,FOLDED)
    p = pose(0.,0.,0.)
    robot.follow([p, replace(p,t=.1)])
    former = m.grid.copy()
    assert robot.advance_checked(.12,m.snapshot().world()) is True
    assert not robot.running
    assert np.array_equal(m.grid, former)
