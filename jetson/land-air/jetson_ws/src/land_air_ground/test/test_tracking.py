from dataclasses import replace
import math
from pathlib import Path

import numpy as np
import pytest

from land_air_ground.control import Alignment, Config, Tracker, pose_in_vio, IMU_R_LINK
from land_air_ground.ground_map import GroundMap
from land_air_ground.sensors import stereo_geometry
from land_air_ground.vio_interlock import VioInterlock, Limits


HERE = Path(__file__).parent
CFG = Config.load(HERE.parent / 'config/ground.yaml')
GRID = GroundMap.load(HERE / 'data/liboctomap_flat_room.bt', 0, .38, .43)


def test_camera_lever_arm_and_heading():
    cfg = replace(CFG, camera_xyz_m=[.30, .05, .2])
    pose, height, tilt = pose_in_vio([.30, .05, .2], IMU_R_LINK.inv().as_quat(), cfg)
    assert pose[:2] == pytest.approx([.01174, .00552])
    assert height == pytest.approx(-.00510)
    assert tilt == pytest.approx(0)
    anchor = Alignment((3., 4., 0.), (1., 1., math.pi / 2))
    assert anchor.apply((4., 4., 0.)) == pytest.approx((1., 2., math.pi / 2))


def test_forward_turn_and_stop():
    tracker = Tracker(GRID, [(0., 0.), (.6, 0.), (.6, .5)], math.pi / 2, CFG)
    pose = np.zeros(3)
    turned = False
    for tick in range(500):
        left, right, done = tracker.command(tuple(pose))
        assert max(abs(left), abs(right)) <= CFG.max_track_mps + 1e-8
        turned |= left < 0 < right
        if done:
            break
        distance = (left + right) * .025
        pose += [distance * math.cos(pose[2]), distance * math.sin(pose[2]),
                 (right - left)*.05 / CFG.track_width_m]
    assert done and turned and left == right == 0.
    assert math.dist(pose[:2], (.6, .5)) <= CFG.waypoint_tol_m


def test_mapless_direct_segment_and_heading():
    ctrl = Tracker(None, [(0., 0.), (1., 0.)], 0., CFG)
    left, right, done = ctrl.command((0., 0., 0.))
    assert not done and 0 < left == right <= CFG.max_track_mps
    assert ctrl.command((.98, 0., 0.)) == (0., 0., True)
    ctrl = Tracker(None, [(0., 0.), (1., 1.)], math.pi/2, CFG)
    left, right, done = ctrl.command((0., 0., 0.))
    assert not done and left < 0 < right
    assert not ctrl.command((1., 1., math.pi/4))[2]
    assert ctrl.command((1., 1., math.pi/2)) == (0., 0., True)


@pytest.mark.parametrize('grid', [None, GRID])
def test_reject_deviation_and_correct_left_offset(grid):
    ctrl = Tracker(grid, [(0, 0), (1, 0)], 0., CFG)
    l, r, _ = ctrl.command((0., .08, 0.))
    assert l > r
    with pytest.raises(ValueError, match='deviation'):
        ctrl.command((0., .30, 0.))
    with pytest.raises(ValueError):
        replace(CFG, calibrated='true')
    with pytest.raises(ValueError):
        replace(CFG, max_track_mps=float('nan'))


def test_stereo_untextured_and_disparity():
    left = np.random.default_rng(4).integers(0, 255, (240, 424), dtype=np.uint8)
    assert stereo_geometry(left, np.roll(left, -9, axis=1))
    assert not stereo_geometry(left, left)
    assert not stereo_geometry(left * 0, left * 0)


def test_gate_latches_stereo_loss_despite_fresh_poses():
    now = [1.]
    gate = VioInterlock(Limits(.3, .4, .4, .04, .12), clock=lambda: now[0])
    for t in [1., 1.1, 1.25, 1.41]:
        now[0] = t
        gate.observe(t, 'global', (0, 0, 0), [.002]*3, stereo_time=1.)
        if t == 1.1:
            assert gate.enable_after_alignment()
    assert not gate.permitted()
    assert 'stereo' in gate.fault
    assert not gate.enable_after_alignment()
