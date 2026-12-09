from dataclasses import replace
from math import cos, pi, sin, tan
import numpy as np

from tabv_rviz.camera_map import CameraMap
from tabv_rviz.local_planner import LocalPlanner
from tabv_rviz.model import Config, FOLDED, GROUND_BASE_Z, Sample, collision_free
from tabv_rviz.depth_geometry import camera_pose, camera_rays, render_depth


def robot(x=0.,y=0.,yaw=0.):
    return Sample(x,y,0.,yaw,FOLDED,'GROUND',0.)


def test_an_unknown_destination_does_not_authorise_any_blind_translation():
    snapshot = CameraMap((-2.,2.,-2.,2.))
    start = robot()
    snapshot.seed_body(0.,0.,GROUND_BASE_Z,0.,FOLDED)
    planner = LocalPlanner(replace(Config(),forward_only=True))
    result = planner.step(snapshot.snapshot(),start,(1.5,0.,0.))
    assert not result.reached
    assert all(collision_free(snapshot.world(),p,planner.cfg) for p in result.path)
    assert not result.path or result.path[-1].x < .15


def test_reverse_goal_uses_observed_turn_and_forward_motion_and_preserves_yaw():
    cfg = replace(Config(),forward_only=True)
    planner = LocalPlanner(cfg)
    known = CameraMap((-2.,2.,-2.,2.))
    known.grid[:] = 0
    start, goal = robot(), (-.75,.02,.7)
    for i in range(8):
        result = planner.step(known.snapshot(),start,goal)
        if result.reached:
            break
        assert result.path
        for a,b in zip(result.path,result.path[1:]):
            assert (b.x-a.x)*cos(a.yaw)+(b.y-a.y)*sin(a.yaw) >= -1e-8
            assert collision_free(known.world(),b,cfg)
        start = result.path[-1]
    assert result.reached
    assert abs(start.x-goal[0])+abs(start.y-goal[1])+abs(start.yaw-goal[2]) < .025


def test_final_centimetres_in_same_map_cell_do_not_trigger_frontier_search():
    cfg = replace(Config(),forward_only=True)
    planner = LocalPlanner(cfg)
    known = CameraMap((-2.,2.,-2.,2.))
    known.grid[:] = 0
    pose=robot(.015,.015)
    goal=(.015,.07,pi/2)
    step = planner.step(known.snapshot(),pose,goal)
    assert step.status == 'turning to observe'
    step = planner.step(known.snapshot(),step.path[-1],goal)
    assert step.status == 'local forward track'
    assert planner.step(known.snapshot(),step.path[-1],goal).reached


def test_camera_fusion_can_scout_turn_and_reach_a_goal_behind_the_robot():
    cfg = replace(Config(),forward_only=True)
    planner = LocalPlanner(cfg)
    camera_map = CameraMap((-.6,3.6,-1.,1.))
    pose = robot()
    goal = (-.29,0.,0.)
    camera_map.seed_body(pose.x,pose.y,GROUND_BASE_Z,pose.yaw,pose.alpha)
    fx = 40/tan(75*pi/360)
    rays = camera_rays(80,48,fx,fx)
    intrinsics = np.array([[fx,0,39.5],[0,fx,23.5],[0,0,1.]])
    def observe(pose):
        origin,rotation = camera_pose((pose.x,pose.y,GROUND_BASE_Z),pose.yaw,pitch_down_deg=12.)
        depth = render_depth(rays,origin,rotation,(),.10,6.,distinguish_misses=True)
        camera_map.update(depth,intrinsics,origin,rotation)
    observe(pose)
    first = None
    for _ in range(16):
        snapshot = camera_map.snapshot()
        step = planner.step(snapshot,pose,goal)
        if step.reached:
            break
        assert step.path and all(collision_free(snapshot.world(),p,cfg) for p in step.path)
        for a,b in zip(step.path,step.path[1:]):
            assert (b.x-a.x)*cos(a.yaw)+(b.y-a.y)*sin(a.yaw) >= -1e-8
        if first is None:
            first = step
        for p in step.path[::max(1,len(step.path)//5)]:
            observe(p)
        pose = step.path[-1]
        observe(pose)
    assert first.path[-1].x > 0.
    assert step.reached
