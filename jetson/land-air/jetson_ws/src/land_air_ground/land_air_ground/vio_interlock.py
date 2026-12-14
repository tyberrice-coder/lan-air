"""Position-autonomy permission gate. Run on one serialized control executor.

sample_time is the measurement time converted to the same monotonic seconds
as clock(). The separate stereo timestamp is the last geometrically consistent
IR pair. It is not an OpenVINS filter innovation or an absolute reference.
Construct a new gate at first alignment or explicit operator reset,
after the caller has discarded all old targets.
"""
from dataclasses import dataclass
import math
import time


@dataclass(frozen=True)
class Limits:
    pose_timeout_s: float
    visual_timeout_s: float
    max_speed_mps: float
    jump_margin_m: float
    max_axis_sigma_m: float

    def __post_init__(self):
        if not all(math.isfinite(x) and x > 0 for x in vars(self).values()):
            raise ValueError("Use finite positive limits for the tested vehicle mode")


class VioInterlock:
    def __init__(self, limits, frame="global", clock=time.monotonic):
        self.limits = limits
        self.frame = frame
        self.clock = clock
        self.fault = None
        self._enabled = False
        self._last_pose = None
        self._position = None
        self._last_visual = None
        self._has_pair = False

    def trip(self, reason):
        """Also call on estimator reset or independent localization disagreement."""
        if self.fault is None:
            self.fault = reason
        self._enabled = False

    def _fresh(self, stamp, limit, now):
        return stamp is not None and 0 <= now - stamp <= limit

    def observe(self, sample_time, frame, xyz_m, variance_xyz_m2, *, stereo_time):
        now = self.clock()
        if self.fault is not None:
            return
        # A new sample must not hide a preceding outage between watchdog ticks.
        if self._enabled and not self._check_deadlines(now):
            return
        if frame != self.frame or not self._fresh(sample_time, self.limits.pose_timeout_s, now):
            self.trip("wrong frame or stale pose timestamp")
            return
        if len(xyz_m) != 3 or not all(math.isfinite(x) for x in xyz_m):
            self.trip("invalid position")
            return
        if len(variance_xyz_m2) != 3 or not all(
            math.isfinite(v) and 0 < v <= self.limits.max_axis_sigma_m ** 2
            for v in variance_xyz_m2
        ):
            self.trip("invalid or excessive position variance")
            return
        if self._last_pose is not None:
            dt = sample_time - self._last_pose
            max_step = self.limits.max_speed_mps * dt + self.limits.jump_margin_m
            if dt <= 0 or math.dist(xyz_m, self._position) > max_step:
                self.trip("non-increasing timestamp or implausible displacement")
                return
            self._has_pair = dt <= self.limits.pose_timeout_s
        self._last_pose = sample_time
        self._position = tuple(xyz_m)
        self._last_visual = stereo_time

    def _check_deadlines(self, now):
        if not self._fresh(self._last_pose, self.limits.pose_timeout_s, now):
            self.trip("pose timeout")
        elif not self._fresh(self._last_visual, self.limits.visual_timeout_s, now):
            self.trip("stereo correspondence timeout")
        return self.fault is None

    def enable_after_alignment(self):
        """Explicit permission request, separate from arming the aircraft."""
        now = self.clock()
        if self.fault is None and self._has_pair and (
            self._fresh(self._last_pose, self.limits.pose_timeout_s, now)
            and self._fresh(self._last_visual, self.limits.visual_timeout_s, now)
        ):
            self._enabled = True
        return self.permitted()

    def permitted(self):
        """Check on an independent timer and just before each autonomous output."""
        return self._enabled and self._check_deadlines(self.clock())
