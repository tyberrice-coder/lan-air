"""Pure geometry and closed-loop tests. No ROS graph or output devices."""
import math
from pathlib import Path
import unittest

import numpy as np

from land_air_ground.control import Config
from land_air_ground.live_depth import advance, demo_frame
from land_air_ground.local_nav import LocalNavigator


CFG = Config.load(Path(__file__).resolve().parents[1] / 'config/ground.yaml')
ORIGIN = (0., 0., 0.)
GOAL = (3., 0., 0.)
CLEAR = np.empty((0, 2))


class TestLocalNav(unittest.TestCase):
    def test_receding_visible_segment_and_speed_limit(self):
        pose = (2., -1., math.pi/2)
        nav = LocalNavigator(CFG, pose, (2., 8., 0.))
        left, right, done = nav.command(pose, CLEAR)
        self.assertFalse(done)
        self.assertEqual(left, CFG.max_track_mps)
        self.assertEqual(right, left)
        np.testing.assert_allclose(nav.path, [(2., -1.), (2., 1.)])
        # A newly observed obstacle must invalidate a previously clear path.
        with self.assertRaisesRegex(ValueError, 'stopping zone'):
            nav.command(pose, [[.55, 0.]])
        self.assertEqual(nav.path, [])

    def test_outside_view_turns_without_translation(self):
        for y in (-1., 1.):
            nav = LocalNavigator(CFG, ORIGIN, (-.4, y, 0.))
            left, right, done = nav.command(ORIGIN, CLEAR)
            self.assertFalse(done)
            self.assertEqual(left + right, 0.)
            self.assertGreater(y*right, 0.)
            self.assertEqual(nav.path, [(0., 0.), (0., 0.)])

    def test_arrival_requires_heading_and_clear_turn(self):
        nav = LocalNavigator(CFG, ORIGIN, (.01, .02, math.pi/2))
        self.assertLess(nav.command(ORIGIN, CLEAR)[0], 0.)
        self.assertEqual(nav.command((0., 0., math.pi/2), CLEAR), (0., 0., True))
        with self.assertRaisesRegex(ValueError, 'stopping zone'):
            nav.command(ORIGIN, [[.1, .2]])

    def test_reject_blind_gap_and_occupied_destination(self):
        nav = LocalNavigator(CFG, ORIGIN, GOAL)
        y = np.linspace(-1., 1., 81)
        y = y[np.abs(y) > .27]  # narrow gap through an otherwise solid wall
        with self.assertRaisesRegex(ValueError, 'no visible'):
            nav.command(ORIGIN, np.column_stack((np.ones_like(y), y)))
        with self.assertRaisesRegex(ValueError, 'no visible'):
            nav.command(ORIGIN, [[1., 0.]], half_fov=math.radians(16))
        with self.assertRaisesRegex(ValueError, 'goal inside'):
            nav.command(ORIGIN, [[2.90, .09]])

    def test_never_leave_invalid_observations_on_the_path(self):
        nav = LocalNavigator(CFG, ORIGIN, GOAL)
        for p, cloud, fov in [
                (ORIGIN, [[.2, math.inf]], .6), (ORIGIN, [1., 2.], .6),
                (ORIGIN, None, .6), ((math.nan, 0., 0.), CLEAR, .6),
                (ORIGIN, CLEAR, math.nan), (ORIGIN, CLEAR, .1)]:
            with self.assertRaises(ValueError):
                nav.command(p, cloud, half_fov=fov)
            self.assertEqual(nav.path, [])
        with self.assertRaises(ValueError):
            LocalNavigator(CFG, ORIGIN, (math.inf, 0., 0.))

    def test_bypass_commitment_does_not_ignore_new_observations(self):
        nav = LocalNavigator(CFG, ORIGIN, GOAL)
        nav.command(ORIGIN, [[1.4, .08]])
        via = nav.path[1]
        self.assertLess(via[1], 0.)
        nav.command(ORIGIN, CLEAR)
        np.testing.assert_allclose(nav.path[1], via)
        with self.assertRaisesRegex(ValueError, 'stopping zone'):
            nav.command(ORIGIN, [[.5, -.1]])

    def test_offset_block_rear_corner_is_not_cut_after_losing_sight(self):
        # The front edge can disappear to one side before the tracks clear
        # the far end of an offset block. Feed in only its two visible faces.
        u = np.linspace(0., .4, 40)
        walls = np.vstack((np.column_stack((1.75 + u, np.full_like(u, .05))),
                           np.column_stack((np.full_like(u, 1.75), .05 + u))))
        nav = LocalNavigator(CFG, ORIGIN, GOAL)
        pose = ORIGIN
        for _ in range(1000):
            c, s = math.cos(pose[2]), math.sin(pose[2])
            xy = (walls-pose[:2]) @ np.array([[c, -s], [s, c]])
            scan = xy[np.abs(np.arctan2(xy[:, 1], xy[:, 0])) < .69]
            l, r, done = nav.command(pose, scan, half_fov=.69)
            if done:
                break
            pose = advance(pose, l, r, CFG, .05)
            dx = max(0., abs(pose[0]-1.95)-.20)
            dy = max(0., abs(pose[1]-.25)-.20)
            self.assertGreater(math.hypot(dx, dy), CFG.radius_m + CFG.margin_m)
        self.assertTrue(done)

    def test_complete_front_camera_detour_and_final_alignment(self):
        nav = LocalNavigator(CFG, ORIGIN, GOAL)
        pose = ORIGIN
        bypassed = False
        for _ in range(1200):
            points, fov = demo_frame(pose)
            left, right, done = nav.command(pose, points, half_fov=fov)
            self.assertLessEqual(max(abs(left), abs(right)), CFG.max_track_mps + 1e-8)
            self.assertLessEqual(abs(right-left)/CFG.track_width_m, CFG.max_yaw_rps + 1e-8)
            self.assertGreaterEqual(left + right, 0.)
            self.assertEqual(nav.path[0], pose[:2])
            if done:
                break
            pose = advance(pose, left, right, CFG, .05)
            # Distance to the closest point on the block, even after the
            # camera can no longer see it. Never pass the planner this geometry.
            dx = max(0., abs(pose[0]-1.55)-.20)
            dy = max(0., abs(pose[1])-.20)
            self.assertGreater(math.hypot(dx, dy), CFG.radius_m + CFG.margin_m)
            bypassed |= abs(pose[1]) > .58
        self.assertTrue(done and bypassed)
        self.assertEqual((left, right), (0., 0.))
        self.assertLessEqual(math.dist(pose[:2], GOAL[:2]), CFG.waypoint_tol_m)
        self.assertLessEqual(abs(pose[2]), math.radians(CFG.yaw_tol_deg))
