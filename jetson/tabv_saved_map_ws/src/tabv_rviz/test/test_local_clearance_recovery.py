import pytest

from tabv_rviz.camera_map import CameraMap
from tabv_rviz.local_planner import LocalPlanner
from tabv_rviz.model import Config, FOLDED, Sample, _footprint, collision_free


@pytest.mark.parametrize('neighbor,accepted', [(1,False),(-1,True)])
def test_local_reference_reserves_tracking_error_at_observed_obstacles(neighbor,accepted):
    cfg = Config(forward_only=True)
    planner = LocalPlanner(cfg)
    observed = CameraMap((-1.,1.,-1.,1.))
    observed.grid[:] = 0
    observed.grid[10,:,:] = neighbor  # x in [0, .1)
    edge = _footprint(FOLDED,0.)[0].xmax
    near = Sample(-edge-.001,0.,0.,0.,FOLDED,'GROUND',0.)
    world = observed.snapshot().world()
    assert collision_free(world,near,cfg)
    assert planner._tracked_clear(world,[near]) == accepted


def test_exhausted_scan_can_revisit_observed_ground_in_forward_gear():
    planner = LocalPlanner(Config(forward_only=True))
    observed = CameraMap((-2.,2.,-2.,2.))
    observed.grid[:] = 0
    pose = Sample(0.,0.,0.,0.,FOLDED,'GROUND',0.)
    planner.breadcrumbs = [(-1.,0.),(0.,0.)]
    for k in range(16):
        planner.views.add(planner._view_key(pose,k*3.141592653589793/8))
    planner.nudges=3
    turn=planner._scan(observed.snapshot(),pose,0.,None)
    assert turn.status == 'turning to observe'
    assert all(abs(p.x)+abs(p.y)<1e-10 for p in turn.path)
    forward=planner.step(observed.snapshot(),turn.path[-1],(1.,1.,0.))
    assert forward.status == 'returning to observed ground'
    assert forward.path[-1].x == pytest.approx(-1.)
