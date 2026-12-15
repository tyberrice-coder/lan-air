"""Coordinate registration, low-speed tracking and command bounds (SI units)."""
from dataclasses import dataclass, fields
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

# T_imu_camera_link from the measured static TF, not the optical frame.
IMU_T_LINK = np.array([-0.00552, 0.00510, 0.01174])
IMU_R_LINK = Rotation.from_quat([0.5, -0.5, 0.5, 0.5])


@dataclass(frozen=True)
class Config:
    calibrated: bool
    camera_xyz_m: list
    camera_rpy_deg: list
    radius_m: float
    height_m: float
    margin_m: float
    track_width_m: float
    max_track_mps: float
    max_yaw_rps: float
    stop_clearance_m: float
    waypoint_tol_m: float
    yaw_tol_deg: float
    max_deviation_m: float
    max_tilt_deg: float
    max_sigma_m: float
    pose_timeout_s: float
    visual_timeout_s: float
    depth_timeout_s: float
    max_cells: int
    left_counts_per_mps: float = 0.
    right_counts_per_mps: float = 0.

    @classmethod
    def load(cls, filename):
        return cls(**yaml.safe_load(Path(filename).expanduser().read_text(encoding='utf8')))

    def __post_init__(self):
        if type(self.calibrated) is not bool or type(self.max_cells) is not int:
            raise ValueError('calibrated must be a boolean and max_cells an integer')
        for f in fields(self):
            v = getattr(self, f.name)
            if f.name == 'calibrated':
                continue
            if f.name in ('camera_xyz_m', 'camera_rpy_deg'):
                if not isinstance(v, list) or len(v) != 3 or not np.isfinite(v).all():
                    raise ValueError('Need three finite values for ' + f.name)
            elif f.name in ('left_counts_per_mps', 'right_counts_per_mps'):
                if type(v) not in (float, int) or not math.isfinite(v) or v < 0:
                    raise ValueError('Expected finite nonnegative ' + f.name)
            elif type(v) not in (float, int) or not math.isfinite(v) or v <= 0:
                raise ValueError('Expected positive ' + f.name)
        if self.max_track_mps > 0.30 or self.max_yaw_rps > 1.0:
            raise ValueError('Exceeds initial ground test speed envelope')
        if self.waypoint_tol_m > self.margin_m or self.max_tilt_deg >= 45 or self.yaw_tol_deg >= 30:
            raise ValueError('Check waypoint tolerance, margin and ground angles')
        if max(self.visual_timeout_s, self.pose_timeout_s, self.depth_timeout_s) > 1:
            raise ValueError('Ground test sensor timeouts must be <= 1 s')


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def pose_in_vio(position, quaternion, cfg):
    """Return base XY/yaw, height and tilt given T_global_imu and T_base_link(camera)."""
    if not np.isfinite(position).all() or not .98 <= np.linalg.norm(quaternion) <= 1.02:
        raise ValueError('invalid VIO pose')
    imu = Rotation.from_quat(quaternion)
    mount = Rotation.from_euler('xyz', cfg.camera_rpy_deg, degrees=True)
    base = imu * IMU_R_LINK * mount.inv()
    xyz = np.asarray(position) + imu.apply(IMU_T_LINK) - base.apply(cfg.camera_xyz_m)
    forward = base.apply([1, 0, 0])
    tilt = math.acos(float(np.clip(base.as_matrix()[2, 2], -1, 1)))
    return (float(xyz[0]), float(xyz[1]), math.atan2(forward[1], forward[0])), float(xyz[2]), tilt


class Alignment:
    def __init__(self, measured, anchor):
        self.measured = measured
        self.anchor = anchor
        self.angle = wrap(anchor[2] - measured[2])

    def apply(self, pose):
        x, y = pose[0] - self.measured[0], pose[1] - self.measured[1]
        c, s = math.cos(self.angle), math.sin(self.angle)
        return (self.anchor[0] + c*x - s*y, self.anchor[1] + s*x + c*y,
                wrap(pose[2] + self.angle))


def segment_distance(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    if dx == dy == 0:
        return math.dist(p, a)
    u = ((p[0] - a[0])*dx + (p[1] - a[1])*dy) / (dx*dx + dy*dy)
    t = min(1., max(0., u))
    return math.hypot(p[0] - a[0] - t*dx, p[1] - a[1] - t*dy)


class Tracker:
    """Follow straight segments, checking the saved grid when one is available."""
    def __init__(self, grid, waypoints, final_yaw, cfg):
        self.grid = grid
        self.path = list(waypoints)
        if len(self.path) == 1:
            self.path.append(self.path[0])
        self.final_yaw = final_yaw
        self.cfg = cfg
        self.index = 1

    def command(self, pose):
        xy = pose[:2]
        cfg = self.cfg
        if not all(map(math.isfinite, pose)):
            raise ValueError('invalid base pose')
        while self.index < len(self.path)-1 and math.dist(xy, self.path[self.index]) <= cfg.waypoint_tol_m:
            self.index += 1
        a, b = self.path[self.index-1:self.index+1]
        if segment_distance(xy, a, b) > cfg.max_deviation_m:
            raise ValueError('tracking deviation exceeds limit')
        if self.grid is not None and not self.grid.clear_segment(xy, b):
            raise ValueError('current segment blocked or outside known floor')
        distance = math.dist(xy, b)
        at_end = distance <= cfg.waypoint_tol_m
        target = self.final_yaw if at_end else math.atan2(b[1]-xy[1], b[0]-xy[0])
        error = wrap(target - pose[2])
        if at_end and abs(error) <= math.radians(cfg.yaw_tol_deg):
            return 0., 0., True
        # Turn on the spot before translation. Reduce both speeds by the same
        # factor when limiting a turn so the commanded curvature is preserved.
        v = 0. if at_end or abs(error) > math.radians(12) else min(cfg.max_track_mps, .85*distance)
        omega = max(-cfg.max_yaw_rps, min(cfg.max_yaw_rps, 1.6*error))
        half = cfg.track_width_m * omega / 2.
        left, right = v - half, v + half
        scale = max(1., abs(left)/cfg.max_track_mps, abs(right)/cfg.max_track_mps)
        return left/scale, right/scale, False
