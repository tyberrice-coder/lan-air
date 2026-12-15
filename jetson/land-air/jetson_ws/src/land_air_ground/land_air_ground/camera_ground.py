"""Ground-only D435i navigation. No map, flight topics or flight commands."""
import argparse
import math
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Vector3Stamped
from nav_msgs.msg import Path
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import TransformException

from .control import Config, wrap
from .live_depth import observations, world_xy, demo_frame, advance
from .local_nav import LocalNavigator
from .node import GroundNode, stamped_pose
from .sensors import optical_to_base


def cloud(points, stamp, frame):
    msg = PointCloud2()
    msg.header.frame_id, msg.header.stamp = frame, stamp
    msg.height, msg.width = 1, len(points)
    msg.point_step, msg.row_step = 12, 12*len(points)
    msg.fields = [PointField(name=key, offset=4*i, datatype=PointField.FLOAT32, count=1)
                  for i, key in enumerate(('x', 'y', 'z'))]
    xyz = np.full((len(points), 3), .055, dtype='<f4')
    if len(points):
        xyz[:, :2] = points
    msg.data = xyz.tobytes()
    msg.is_dense = True
    return msg


class CameraGround(GroundNode):
    def __init__(self, config, mode):
        if mode not in ('preview', 'demo', 'drive'):
            raise ValueError('Unknown camera mode')
        if mode == 'drive':
            gains = (config.left_counts_per_mps, config.right_counts_per_mps)
            if not config.calibrated or min(gains) <= 0:
                raise ValueError('drive 需要实测车体、相机安装参数和两侧履带速度系数')
            if config.max_track_mps > .12 or max(gains)*config.max_track_mps > 1000:
                raise ValueError('G4 限速为 0.12 m/s，履带原始速度上限为 1000')
        # GroundNode only creates a legacy PX4 bridge for modes usb/px4.
        super().__init__(None, config, mode)
        self.driver = None
        self.points = np.empty((0, 2))
        self.half_fov = 0.
        self.trail = deque(maxlen=500)
        self.last_plot = self.last_step = 0.
        self.planned_start = self.destination = None
        self.demo_twist = (0., 0.)
        self.origin_pending = mode != 'demo'
        self.fail_stop = ''
        self.settling = None
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.trail_pub = self.create_publisher(Path, '/land_air/trail', retained)
        self.cloud_pub = self.create_publisher(PointCloud2, '/land_air/obstacles', 1)
        self.goal_pub = self.create_publisher(PoseStamped, '/land_air/goal', retained)
        if mode == 'drive':
            if self.get_parameter('use_sim_time').value:
                raise ValueError('Hardware cannot use simulation time')
            from .ground_usb import GroundOutput
            self.driver = GroundOutput.open(config)
            self.report('IDLE: G4 USB ready, waiting for live camera')
        elif mode == 'demo':
            self.reset_demo()
        else:
            self.report('IDLE: camera preview only, no output device')

    def reset_demo(self):
        self.alignment = True
        self.base = (0., 0., 0.)
        self.aligned_ns = self.get_clock().now().nanoseconds
        self.points, self.half_fov = demo_frame(self.base)
        self.trail.clear()
        self.report('ORIGIN READY: demo, try RViz goal x=3 y=0')

    def on_depth(self, msg):
        now = time.monotonic()
        if self.info is None or now - self.last_depth_check < .045:
            return
        self.last_depth_check = now
        try:
            at = self.sample(msg, self.cfg.depth_timeout_s)
            if self.depth_at is not None and (at <= self.depth_at or
                    (self.active and now - self.depth_at >= self.cfg.depth_timeout_s)):
                raise ValueError('depth stream discontinuity')
            self.sample(self.info, self.cfg.depth_timeout_s)
            if abs(Time.from_msg(self.info.header.stamp).nanoseconds -
                   Time.from_msg(msg.header.stamp).nanoseconds) > 100000000:
                raise ValueError('camera_info out of sync')
            tf = self.buffer.lookup_transform('camera_link', msg.header.frame_id, Time())
            self.points, self.half_fov = observations(
                msg, self.info, optical_to_base(tf.transform, self.cfg), self.cfg)
            self.depth_at, self.depth_reason = at, ''
        except (ValueError, TransformException) as exc:
            self.points = np.empty((0, 2))
            self.depth_at, self.depth_reason = None, str(exc)
            if self.active:
                self.cancel('FAULT: ' + self.depth_reason, lose_alignment=True)

    def sensor_issue(self):
        if self.mode == 'demo':
            return ''
        issue = super().sensor_issue()
        if not issue and self.active and abs(self.depth_at-self.vio[0]) > .18:
            return 'depth and VIO pose time mismatch'
        return issue

    def origin(self, request, response):
        if self.mode != 'demo':
            return super().origin(request, response)
        self.cancel('RESETTING DEMO')
        self.reset_demo()
        response.success, response.message = True, self.state
        return response

    def set_alignment(self, target):
        self.trail.clear()
        self.last_plot = 0.
        super().set_alignment(target)

    def goal(self, msg):
        was_active = self.active
        self.cancel('PLANNING')
        if self.fail_stop:
            return
        try:
            if was_active:
                raise ValueError('previous run stopped; wait for rest and resend goal')
            target = self.operator_pose(msg)
            issue = self.sensor_issue()
            if issue or not self.alignment or self.base is None:
                raise ValueError(issue or 'confirm standstill then reset origin')
            if abs(msg.pose.position.z) > .02:
                raise ValueError('goal must lie on the ground plane')
            if math.dist(target[:2], self.base[:2]) > 10.:
                raise ValueError('choose a nearby goal within 10 m')
            nav = LocalNavigator(self.cfg, self.base, target)
            nav.command(self.base, self.points, half_fov=self.half_fov)
            self.tracker, self.planned_start, self.destination = nav, self.base, target
            self.planned_at = time.monotonic()
            stamp = self.get_clock().now().to_msg()
            self.goal_pub.publish(stamped_pose(target, stamp, self.frame))
            self.publish_route(stamp)
            self.report('READY: goal accepted, start within 30 s')
        except ValueError as exc:
            self.report('NO ROUTE: ' + str(exc))

    def start(self, request, response):
        try:
            if self.active:
                raise ValueError('already tracking')
            if self.fail_stop:
                raise ValueError(self.fail_stop)
            if not self.tracker or not self.alignment or self.base is None:
                raise ValueError('set origin and choose a fresh RViz goal')
            now = time.monotonic()
            if (now - self.planned_at > 30. or math.dist(self.base[:2], self.planned_start[:2]) > .05
                    or abs(wrap(self.base[2] - self.planned_start[2])) > .12):
                raise ValueError('start pose changed or goal expired')
            issue = self.sensor_issue()
            if issue:
                raise ValueError(issue)
            if self.mode != 'demo' and (not self.gate or not self.gate.enable_after_alignment()):
                raise ValueError('VIO not stable; check origin')
            self.tracker.command(self.base, self.points, half_fov=self.half_fov)
            if self.driver:
                self.driver.acquire()
            self.active = response.success = True
            self.motion_pose, self.motion_since = self.base, now
            self.run_started = self.last_step = time.monotonic()
            self.report('TRACKING')
            response.message = self.mode + ' tracking'
        except (ValueError, RuntimeError, OSError) as exc:
            if not self.active:
                self.cancel('START REFUSED: ' + str(exc))
            response.message = str(exc)
        return response

    def output(self, left, right, enable):
        if not enable:
            left = right = 0.
        if self.driver and enable:
            self.driver.send(left, right)
        self.demo_twist = (left, right)
        data = Vector3Stamped()
        data.header.frame_id = 'land_air_base'
        data.header.stamp = self.get_clock().now().to_msg()
        data.vector.x, data.vector.y = float(left), float(right)
        self.preview.publish(data)

    def stop(self, request, response):
        self.cancel('STOP: operator')
        response.success = not self.fail_stop
        response.message = self.fail_stop or 'Target cleared, output disabled'
        return response

    def cancel(self, reason, lose_alignment=False):
        if self.driver:
            try:
                self.driver.release()
                if self.driver.failed:
                    self.fail_stop = 'Output locked. Check actual stop and cut drive power before inspection.'
            except (OSError, RuntimeError, ValueError) as exc:
                self.fail_stop = 'STOP NOT CONFIRMED: ' + str(exc) + ' | cut drive power'
        self.destination = self.planned_start = None
        super().cancel(self.fail_stop or reason, lose_alignment)
        if lose_alignment:
            self.trail.clear()
            self.origin_pending = False
            self.trail_pub.publish(self.path_message([], self.get_clock().now().to_msg()))
            self.cloud_pub.publish(cloud([], self.get_clock().now().to_msg(), self.frame))
        # A Pose display has no DELETE action. Park the arrow at the base.
        if self.base is not None:
            self.goal_pub.publish(stamped_pose(self.base, self.get_clock().now().to_msg(), self.frame))

    def path_message(self, points, stamp):
        msg = Path()
        msg.header.frame_id, msg.header.stamp = self.frame, stamp
        msg.poses = [stamped_pose((x, y, 0.), stamp, self.frame) for x, y in points]
        return msg

    def publish_route(self, stamp):
        self.path_pub.publish(self.path_message(self.tracker.path, stamp))

    def plot(self, now):
        stamp = self.get_clock().now().to_msg()
        if self.mode == 'demo':
            pose = stamped_pose(self.base, stamp, self.frame)
            self.base_pub.publish(pose)
            tf = TransformStamped()
            tf.header, tf.child_frame_id = pose.header, 'land_air_base'
            tf.transform.translation.x, tf.transform.translation.y = map(float, self.base[:2])
            tf.transform.rotation = pose.pose.orientation
            self.local_tf.sendTransform(tf)
        if now - self.last_plot < .15:
            return
        self.last_plot = now
        if not self.trail or math.dist(self.base[:2], self.trail[-1]) > .025:
            self.trail.append(self.base[:2])
            self.trail_pub.publish(self.path_message(self.trail, stamp))
        self.cloud_pub.publish(cloud(world_xy(self.points, self.base), stamp, self.frame))
        if self.tracker:
            self.publish_route(stamp)

    def tick(self):
        if self.fail_stop:
            self.report(self.fail_stop)
            return
        if self.driver and not self.active:
            try:
                self.driver.poll()
            except (ValueError, OSError, RuntimeError) as exc:
                self.fail_stop = 'USB LOCKED: ' + str(exc)
                self.cancel(self.fail_stop, lose_alignment=True)
                return
        now = time.monotonic()
        if self.mode == 'demo':
            if self.active:
                self.base = advance(self.base, *self.demo_twist, self.cfg, min(.10, now-self.last_step))
            self.points, self.half_fov = demo_frame(self.base)
        issue = self.sensor_issue()
        if self.origin_pending and not issue:
            if self.settling is None:
                self.settling = (now, self.vio[1])
            t, initial = self.settling
            if math.dist(self.vio[1][:2], initial[:2]) > .03 or abs(wrap(self.vio[1][2]-initial[2])) > .06:
                self.settling = None
            elif now - t >= .6:
                self.set_alignment((0., 0., 0.))
        if issue:
            self.settling = None
            if self.alignment:
                self.cancel('FAULT: '+issue, lose_alignment=True)
            elif self.origin_pending:
                self.report('IDLE: '+issue)
            return
        if self.base is None:
            return
        if not self.active:
            self.output(0., 0., False)
            self.plot(now)
            return
        try:
            if self.mode != 'demo' and not self.gate.permitted():
                raise ValueError(self.gate.fault or 'VIO tracking lost')
            if self.driver and now-self.last_step > .16:
                raise ValueError('control deadline missed')
            self.last_step = now
            if now-self.run_started > 120.:
                raise ValueError('route time limit')
            if self.driver:
                if (math.dist(self.base[:2], self.motion_pose[:2]) > .02 or
                        abs(wrap(self.base[2]-self.motion_pose[2])) > .06):
                    self.motion_pose, self.motion_since = self.base, now
                elif now-self.motion_since > 2.:
                    raise ValueError('no measured progress')
            left, right, done = self.tracker.command(self.base, self.points, half_fov=self.half_fov)
            if done:
                self.cancel('ARRIVED')
            else:
                issue = self.sensor_issue()
                if issue:
                    raise ValueError(issue)
                self.output(left, right, True)
            self.plot(now)
        except (ValueError, OSError, RuntimeError) as exc:
            self.cancel('STOP: '+str(exc), lose_alignment=(self.mode != 'demo' and
                        (bool(self.sensor_issue()) or bool(self.gate.fault))))


def main():
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument('--mode', choices=['preview', 'demo', 'drive'], required=True)
    parser.add_argument('--config', required=True)
    args = parser.parse_args()
    cfg = Config.load(args.config)
    rclpy.init(args=[])
    node = None
    try:
        node = CameraGround(cfg, args.mode)
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except (RuntimeError, OSError, ValueError) as exc:
        raise SystemExit('Ground: ' + str(exc)) from exc
    finally:
        if node is not None:
            try:
                if node.driver:
                    node.driver.close()
            finally:
                node.destroy_node()
        rclpy.try_shutdown()
