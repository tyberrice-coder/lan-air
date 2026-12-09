"""Offline planner/kinematic-plant regressions, independent of ROS and RViz."""
from dataclasses import replace
from math import hypot, pi
from unittest import TestCase

from tabv_rviz.execution import Motion, wrap
from tabv_rviz.model import (Box, Config, Sample, World, base_height, base_world_z,
                             collision_free, ground_morph_clear, load_world)
from tabv_rviz.planner import plan


class TestNavigation(TestCase):
    def run_scene(self, name):
        cfg = Config()
        world, start, goal = load_world(name)
        path = plan(world, start, goal, cfg)
        self.assertEqual(path[0], Sample(*start[:2], 0., start[2], -pi/2, "GROUND", 0.))
        self.assertTrue(all(b.t > a.t for a, b in zip(path, path[1:])))
        self.assertEqual(path[-1].mode, "GROUND")
        self.assertAlmostEqual(path[-1].alpha, -pi/2)
        self.assertTrue(all(collision_free(world, p, cfg) for p in path))

        robot = Motion(start, cfg)
        robot.follow(path)
        dt = 0.02
        steps = int((path[-1].t + 10.) / dt)
        for tick in range(steps):
            if not robot.running:
                break
            left, right = robot.left, robot.right
            robot.advance(dt)
            actual = Sample(robot.x, robot.y, robot.z, robot.yaw, robot.alpha,
                            robot.mode, (tick+1)*dt)
            self.assertTrue(collision_free(world, actual, cfg), (name, actual))
            self.assertLessEqual(max(abs(robot.left), abs(robot.right)), cfg.track_speed + 1e-8)
            self.assertLessEqual(max(abs(robot.left-left), abs(robot.right-right)),
                                 cfg.track_accel*dt + 1e-8)
        self.assertFalse(robot.running, name)
        self.assertLess(hypot(robot.x-goal[0], robot.y-goal[1]), 0.004)
        self.assertLess(abs(wrap(robot.yaw-goal[2])), 0.005)
        self.assertAlmostEqual(robot.alpha, -pi/2)
        self.assertLess(abs(robot.z), 1e-3)
        return cfg, path

    def test_folded_gate_then_morph_fly_and_land(self):
        cfg, path = self.run_scene("gate_wall")
        modes = [s.mode for i, s in enumerate(path) if not i or s.mode != path[i-1].mode]
        self.assertEqual(modes, ["GROUND", "TAKEOFF", "MORPH_AIR", "AIR",
                                 "MORPH_AIR", "LANDING", "GROUND"])
        through_gate = [s for s in path if 0.60 <= s.x <= 0.90]
        self.assertTrue(through_gate)
        self.assertTrue(all(s.mode == "GROUND" and s.alpha == -pi/2 for s in through_gate))
        over_wall = [s for s in path if 1.80 <= s.x <= 2.02]
        self.assertTrue(over_wall)
        self.assertTrue(all(s.mode == "AIR" and base_world_z(s) > .40 for s in over_wall))
        last_air = next(s for s in reversed(path) if s.mode == "AIR")
        first_fold = path[path.index(last_air)+1]
        landed = next(s for s in path if s.mode == "LANDING")
        self.assertAlmostEqual(last_air.z, cfg.trigger_height)
        for s in (first_fold, landed):
            self.assertAlmostEqual(last_air.x, s.x)
            self.assertAlmostEqual(last_air.y, s.y)
        for a, b in zip(path, path[1:]):
            if abs(b.alpha - a.alpha) > 1e-10:
                self.assertEqual(b.mode, "MORPH_AIR")
                self.assertAlmostEqual(a.z, cfg.trigger_height)
                self.assertAlmostEqual(b.z, cfg.trigger_height)
                self.assertAlmostEqual(a.x, b.x)
                self.assertAlmostEqual(a.y, b.y)
                self.assertLessEqual(abs(b.alpha-a.alpha), cfg.morph_rate*(b.t-a.t)+1e-8)

    def test_open_stays_grounded(self):
        _, path = self.run_scene("open")
        self.assertTrue(all(s.mode == "GROUND" for s in path))
        self.assertLess(max(abs(s.y) for s in path), 1e-8)

    def test_flight_bridges_a_transverse_wall_below_an_overhang(self):
        # Change both wall orientation and position. The overhead obstacle
        # restricts the crossing to a height band; a fixed high cruise fails.
        world = World((-.9, .9, -.7, 5.7),
                      (Box(-.9, .9, 2.4, 2.7, 0., .42),
                       Box(-.9, .9, 2.4, 2.7, .82, 2.5)))
        cfg = Config()
        path = plan(world, (0., 0., pi/2), (0., 5., pi/2), cfg)
        crossing = [p for p in path if 2.4 <= p.y <= 2.7]
        self.assertTrue(crossing)
        self.assertTrue(all(p.mode == "AIR" and .42 < base_world_z(p) < .82 for p in crossing))
        self.assertTrue(all(collision_free(world, p, cfg) for p in path))
        last_air = next(p for p in reversed(path) if p.mode == "AIR")
        self.assertAlmostEqual(last_air.z, cfg.trigger_height)
        self.assertLess(last_air.y, 5. - .25)

    def test_detour_uses_tracks(self):
        _, path = self.run_scene("detour")
        self.assertTrue(all(s.mode == "GROUND" for s in path))
        self.assertGreater(max(abs(s.y) for s in path), 0.22)

    def test_reachable_ground_detour_precedes_overflight(self):
        cfg = Config()
        # Both modes are feasible. The original clock term must not turn a
        # feasible but slower ground mission into a flight.
        world = World((-.6, 3.6, -2.7, 2.7), (Box(1.35, 1.70, -1.7, 1.7, 0., .3),))
        start, goal = (0., 0., 0.), (3., 0., 0.)
        economical = plan(world, start, goal, cfg)
        fast = plan(world, start, goal, replace(cfg, time_weight=30.))
        self.assertTrue(all(s.mode == "GROUND" for s in economical))
        self.assertTrue(all(s.mode == "GROUND" for s in fast))
        self.assertGreater(max(abs(s.y) for s in fast), 1.7)

    def test_stationary_goal_and_unreachable_goal(self):
        cfg = Config()
        world, start, goal = load_world("open")
        path = plan(world, start, start, cfg)
        robot = Motion(start, cfg)
        robot.follow(path)
        self.assertEqual(len(path), 1)
        self.assertFalse(robot.running)
        blocked = World(world.bounds, (Box(1.3, 1.7, -1., 1., 0., 2.),))
        with self.assertRaisesRegex(ValueError, "No collision-free hybrid path"):
            plan(blocked, start, goal, cfg)

    def test_stationary_ground_morph_support_height_and_round_trip(self):
        cfg = Config()
        world, start, goal = load_world("open")
        robot = Motion(start, cfg)
        heights = []
        for want_open, final_angle in ((True, 0.), (False, -pi/2)):
            self.assertTrue(robot.morph_on_ground(world, want_open))
            angles = [robot.alpha]
            for tick in range(1000):
                robot.advance(0.02)
                state = Sample(robot.x, robot.y, robot.z, robot.yaw, robot.alpha,
                               robot.mode, (tick+1)*0.02)
                self.assertAlmostEqual(robot.x, start[0])
                self.assertAlmostEqual(robot.y, start[1])
                self.assertAlmostEqual(robot.z, 0.)
                self.assertAlmostEqual(robot.left, 0.)
                self.assertAlmostEqual(robot.right, 0.)
                self.assertLessEqual(abs(robot.alpha-angles[-1]), 0.02*cfg.morph_rate+1e-8)
                self.assertAlmostEqual(base_world_z(state), base_height(robot.alpha))
                self.assertTrue(collision_free(world, state, cfg))
                heights.append(base_world_z(state))
                angles.append(robot.alpha)
                if not robot.running:
                    break
            self.assertFalse(robot.running)
            self.assertAlmostEqual(robot.alpha, final_angle)
            self.assertFalse(robot.morph_on_ground(world, want_open))
        self.assertGreater(max(heights)-min(heights), .06)
        # Ground shape affects the resting base elevation. In mid-air the base
        # reference stays fixed while the joints move.
        airborne = Sample(0., 0., .3, 0., -pi/2, "MORPH_AIR", 0.)
        self.assertAlmostEqual(base_world_z(airborne), base_world_z(replace(airborne, alpha=0.)))
        robot.follow(plan(world, start, goal, cfg))
        self.assertTrue(robot.running)
        with self.assertRaises(ValueError):
            robot.morph_on_ground(world, True)

    def test_intermediate_ground_morph_collision_rejects_entire_action(self):
        cfg = Config()
        bounds, start, _ = load_world("open")
        # The left arm sweeps through this small block while changing angle.
        # Both endpoint shapes are clear, so endpoint-only validation would pass.
        block = Box(-.162, -.158, -.162, -.158, .048, .052)
        world = World(bounds.bounds, (block,))
        start_pose = Sample(0., 0., 0., 0., -pi/2, "MORPH_GROUND", 0.)
        self.assertTrue(collision_free(world, start_pose, cfg))
        self.assertTrue(collision_free(world, replace(start_pose, alpha=0.), cfg))
        self.assertFalse(collision_free(world, replace(start_pose, alpha=-pi/4), cfg))
        self.assertFalse(ground_morph_clear(world, 0., 0., 0., -pi/2, 0., cfg))
        robot = Motion(start, cfg)
        with self.assertRaises(ValueError):
            robot.morph_on_ground(world, True)
        self.assertFalse(robot.running)
        self.assertAlmostEqual(robot.alpha, -pi/2)
