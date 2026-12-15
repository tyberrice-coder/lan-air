"""Short-horizon differential drive on flat floors, using the current frame only."""
import math

import numpy as np


def _pose(value):
    p = np.asarray(value, dtype=float)
    if p.shape != (3,) or not np.isfinite(p).all():
        raise ValueError('expected finite planar pose')
    return tuple(map(float, p))


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _swept(points, headings, length, radius):
    """For each ray, test the whole swept disk including both end caps."""
    dx = np.cos(headings)[:, None]
    dy = np.sin(headings)[:, None]
    x, y = points.T
    u = np.clip(dx*x + dy*y, 0., length)
    return (x-dx*u)**2 + (y-dy*u)**2 <= radius**2


class LocalNavigator:
    """Follow a goal or a short bypass waypoint, rechecking each frame.

    Positions in path and target are relative to the navigation origin. Only
    the waypoint and preferred passing side persist. No past depth returns
    are reused as evidence of free space. This reactive planner can refuse
    a dead end and does not guarantee a path around arbitrary obstacles.
    """
    horizon = 2.0

    def __init__(self, cfg, start, target):
        self.cfg = cfg
        self.target = _pose(target)
        self.final_yaw = self.target[2]
        self.path = [_pose(start)[:2], self.target[:2]]
        self._via = None
        self._side = 0

    def _drive(self, error, distance):
        cfg = self.cfg
        # Rotate to observe a new direction before advancing into it.
        v = 0. if abs(error) > math.radians(4) else min(cfg.max_track_mps, .85*distance)
        w = max(-cfg.max_yaw_rps, min(cfg.max_yaw_rps, 1.8*error))
        left = v - cfg.track_width_m*w/2
        right = v + cfg.track_width_m*w/2
        scale = max(1., abs(left)/cfg.max_track_mps, abs(right)/cfg.max_track_mps)
        def limited(speed):
            return max(-cfg.max_track_mps, min(speed/scale, cfg.max_track_mps))
        return limited(left), limited(right), False

    def command(self, pose, points, half_fov=math.radians(42)):
        """Return wheel m/s and completion. Raise on invalid or blocked input.

        points must be *verified* current depth obstacles in base XY (m).
        Empty means verified clear, never missing/invalid depth.
        """
        self.path = []
        x, y, yaw = _pose(pose)
        cloud = np.asarray(points, dtype=float)
        if cloud.shape == (0,):
            cloud = cloud.reshape(0, 2)
        if cloud.ndim != 2 or cloud.shape[1] != 2 or not np.isfinite(cloud).all():
            raise ValueError('invalid obstacle coordinates')
        if not math.radians(15) <= half_fov <= math.pi/2:
            raise ValueError('invalid camera field of view')

        cfg = self.cfg
        xy = (x, y)
        radius = cfg.radius_m + cfg.margin_m
        brake = cfg.radius_m + cfg.stop_clearance_m
        px, py = cloud.T
        ranges = np.hypot(px, py)
        if np.any(ranges <= radius) or np.any((px >= 0) & (px <= brake) & (np.abs(py) <= radius)):
            raise ValueError('obstacle in immediate stopping zone')

        goal = self.target[:2]
        distance = math.dist(xy, goal)
        if not math.isfinite(distance):
            raise ValueError('invalid distance to goal')
        if distance <= cfg.waypoint_tol_m:
            self.path = [xy, goal]
            err = _wrap(self.final_yaw - yaw)
            if abs(err) <= math.radians(cfg.yaw_tol_deg):
                return 0., 0., True
            return self._drive(err, 0.)

        if self._via and math.dist(xy, self._via) <= max(.09, cfg.waypoint_tol_m):
            self._via = None
            self._side = 0

        goal_heading = _wrap(math.atan2(goal[1]-y, goal[0]-x) - yaw)
        gx, gy = distance*math.cos(goal_heading), distance*math.sin(goal_heading)
        if np.any(np.hypot(px-gx, py-gy) <= radius):
            raise ValueError('goal inside observed obstacle clearance')

        aim = self._via or goal
        heading = _wrap(math.atan2(aim[1]-y, aim[0]-x) - yaw)
        length = min(self.horizon, math.dist(xy, aim))
        if abs(heading) > half_fov:
            self.path = [xy, xy]
            return self._drive(heading, 0.)

        # Inflate for tracking error during the last few degrees of alignment.
        padded = radius + .055
        points = cloud[ranges <= length + padded]
        hit = _swept(points, np.array([heading]), length, padded)[0]
        if hit.any():
            # A bypass must be observable now and make progress toward the
            # goal. Keep it until reached to avoid turning back into the
            # flank of a block as it disappears from the camera's view.
            nearest = float(np.hypot(*points[hit].T).min())
            # Leave one additional body radius beyond the first visible
            # surface before turning back toward a possibly occluded corner.
            # The steering preference can outlast one horizon; the tested
            # and displayed segment is always capped to the current scan.
            commitment = min(distance, nearest + padded + radius)
            length = min(self.horizon, commitment)
            rays = np.linspace(-half_fov, half_fov, 81)
            free = ~_swept(cloud[ranges <= length+padded], rays, length, padded+.025).any(axis=1)
            progress = distance - np.hypot(gx - commitment*np.cos(rays), gy - commitment*np.sin(rays))
            free &= progress > .02
            if not free.any():
                raise ValueError('no visible forward bypass with sufficient clearance')
            delta = rays - heading
            cost = np.abs(delta) + .10*np.abs(rays)
            if self._side:
                cost += np.where(delta*self._side < 0, math.radians(16), 0.)
            best = int(np.argmin(np.where(free, cost, np.inf)))
            self._side = 1 if delta[best] >= 0 else -1
            heading = float(rays[best])
            self._via = (x+commitment*math.cos(yaw+heading), y+commitment*math.sin(yaw+heading))

        endpoint = (x + length*math.cos(yaw+heading), y + length*math.sin(yaw+heading))
        self.path = [xy, endpoint]
        return self._drive(heading, length)
