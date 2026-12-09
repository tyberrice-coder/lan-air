"""Changing a clicked RViz target during planning, driving or flight."""
from concurrent.futures import CancelledError, Future
from math import hypot
from threading import Event
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from geometry_msgs.msg import PoseStamped

from tabv_rviz.demo_node import Demo
from tabv_rviz.execution import Motion
from tabv_rviz.model import Config, Sample, collision_free, load_world
from tabv_rviz.planner import plan


def test_superseded_worker_is_cancelled_and_cannot_install_stale_route():
    node = SimpleNamespace(motion=Mock(running=False), future=Future(), cancel_plan=Event(),
                           publish_map=Mock(), get_logger=Mock(), pending=None,
                           path_pub=Mock(), header=lambda: PoseStamped().header)
    node.future.set_running_or_notify_cancel()
    click = PoseStamped()
    click.header.frame_id = 'map'
    click.pose.position.x, click.pose.orientation.w = 2., 1.
    Demo.on_goal(node, click)
    assert node.pending == (2., 0., 0.) and node.cancel_plan.is_set()
    node.publish_map.assert_called_once()
    node.future.set_result(['obsolete path'])
    Demo.poll_plan(node)
    node.motion.follow.assert_not_called()
    world, start, goal = load_world('open')
    with pytest.raises(CancelledError):
        plan(world, start, goal, Config(), cancelled=node.cancel_plan.is_set)


def test_moving_tracks_stop_continuously_before_old_goal():
    world, start, goal = load_world('open')
    cfg = Config()
    robot = Motion(start, cfg)
    robot.follow(plan(world, start, goal, cfg))
    for _ in range(500):
        robot.advance(.02)
        if max(abs(robot.left), abs(robot.right)) >= .2:
            break
    assert max(abs(robot.left), abs(robot.right)) >= .2
    initial = robot.x, robot.y, robot.yaw, robot.left, robot.right
    assert robot.stop_for_new_goal(world)
    assert (robot.x, robot.y, robot.yaw, robot.left, robot.right) == initial
    for _ in range(200):
        speeds = robot.left, robot.right
        robot.advance(.02)
        assert max(abs(robot.left-speeds[0]), abs(robot.right-speeds[1])) <= cfg.track_accel*.02+1e-8
        assert collision_free(world, Sample(robot.x,robot.y,robot.z,robot.yaw,robot.alpha,robot.mode,0.), cfg)
        if not robot.running:
            break
    assert not robot.running and robot.left == robot.right == 0.
    assert hypot(robot.x-initial[0], robot.y-initial[1]) < .25
    assert robot.x < goal[0]-1.
    replacement = plan(world, (robot.x,robot.y,robot.yaw), (1.,0.,0.),cfg)
    robot.follow(replacement)
    assert robot.running


def test_midflight_retarget_finishes_first_valid_landing_before_stopping():
    world, start, goal = load_world('gate_wall')
    cfg = Config()
    robot = Motion(start, cfg)
    robot.follow(plan(world, start, goal, cfg))
    for _ in range(3000):
        robot.advance(.04)
        if robot.mode == 'AIR':
            break
    assert robot.mode == 'AIR'
    assert not robot.stop_for_new_goal(world)
    for _ in range(3000):
        robot.advance(.04)
        if robot.mode == 'GROUND':
            break
    assert robot.stop_for_new_goal(world) and robot.x < goal[0]-.2
    assert abs(robot.z) < .001
