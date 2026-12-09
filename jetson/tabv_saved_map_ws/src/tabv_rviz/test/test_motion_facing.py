from dataclasses import replace
from math import atan2, cos, hypot, pi, sin

import pytest

from tabv_rviz.execution import Motion, wrap
from tabv_rviz.model import Config, Sample, World, has_reverse_ground_motion
from tabv_rviz.planner import face_flight_motion, plan


def test_air_yaw_follows_optimized_curve_and_reaches_requested_heading():
    cfg = Config(forward_only=True, face_motion=True, air_yaw_rate=.7)
    world = World((-3., 3., -3., 3.), ())
    start = Sample(0., 0., .3, -pi/2, 0., 'AIR', 0.)
    raw = [start]
    for i in range(1, 101):
        u = i/100.
        arc = u*u*(3.-2.*u)*pi/2.
        raw.append(replace(start, x=sin(arc), y=1.-cos(arc), t=4.*u))
    raw.append(replace(raw[-1], z=.6, t=5.))
    path = face_flight_motion(raw, world, cfg)
    assert path[-1].yaw == pytest.approx(raw[-1].yaw)
    for a,b in zip(path,path[1:]):
        assert abs(wrap(b.yaw-a.yaw)) <= cfg.air_yaw_rate*(b.t-a.t)+1e-7
        dx,dy = b.x-a.x,b.y-a.y
        if hypot(dx,dy) > 1e-8:
            mid_yaw = a.yaw+.5*wrap(b.yaw-a.yaw)
            assert abs(wrap(atan2(dy,dx)-mid_yaw)) < .015
    plant = Motion((start.x,start.y,start.yaw),cfg)
    plant.z,plant.alpha,plant.mode = start.z,start.alpha,start.mode
    plant.follow(path)
    for _ in range(int((path[-1].t+3.)/.01)):
        if not plant.running:
            break
        plant.advance(.01)
        if hypot(plant.vx,plant.vy) > 1e-5:
            assert abs(wrap(atan2(plant.vy,plant.vx)-plant.yaw)) < .01
    assert not plant.running
    assert hypot(plant.x-1.,plant.y-1.) < .012
    assert abs(plant.z-.6) < .002


def test_facing_checks_swept_yaw_before_translation(monkeypatch):
    from tabv_rviz import planner
    start = Sample(0.,0.,.4,0.,0.,'AIR',0.)
    goal = replace(start,x=-.5,t=2.)
    world = World((-2.,2.,-2.,2.),())
    monkeypatch.setattr(planner,'collision_free',lambda w,p,c: abs(p.yaw) < .5)
    with pytest.raises(ValueError, match='facing flight sweep'):
        face_flight_motion([start,goal],world,Config(face_motion=True))


def test_ground_target_behind_pivots_then_drives_forward():
    world = World((-2.,2.,-2.,2.),())
    cfg = Config(forward_only=True,face_motion=True)
    path = plan(world,(0.,0.,0.),(-.8,0.,0.),cfg)
    assert all(p.mode == 'GROUND' for p in path)
    assert not has_reverse_ground_motion(path)
    assert any(abs(wrap(p.yaw-pi)) < .03 for p in path)
    assert path[-1].yaw == pytest.approx(0.)
