"""Single-owner ground controller. Service start is separate from route selection."""
import argparse
from collections import deque
import math
import os
import time

from geometry_msgs.msg import PoseStamped, TransformStamped, Vector3Stamped
from nav_msgs.msg import OccupancyGrid, Path
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, Imu
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from .bridge import GroundBridge
from .control import Alignment, Config, Tracker, pose_in_vio, wrap
from .ground_map import GroundMap
from .sensors import depth_clear, image_array, optical_to_base, stereo_geometry
from .vio_interlock import Limits, VioInterlock


def quaternion(q):
    return [q.x, q.y, q.z, q.w]


def stamped_pose(pose, stamp, frame='map'):
    msg = PoseStamped()
    msg.header.frame_id, msg.header.stamp = frame, stamp
    msg.pose.position.x, msg.pose.position.y = map(float, pose[:2])
    msg.pose.orientation.z = math.sin(pose[2] / 2)
    msg.pose.orientation.w = math.cos(pose[2] / 2)
    return msg


class GroundNode(Node):
    def __init__(self, grid, config, mode):
        super().__init__('land_air_ground')
        self.grid, self.cfg, self.mode = grid, config, mode
        self.frame = 'land_air_start' if grid is None else 'map'
        self.origin_pending = grid is None
        self.aligned_ns = 0
        if mode in ('usb', 'px4') and (not config.calibrated or self.get_parameter('use_sim_time').value):
            raise ValueError('PX4 mode requires measured calibration and a real system clock')
        self.bridge = GroundBridge(self) if mode == 'px4' else None
        self.fold_usb = mode == 'usb' and os.getenv('LAND_FOLD_USB') == '1'
        self.state = ''
        self.active = False
        self.alignment = self.tracker = self.base = None
        self.vio = self.gate = self.info = None
        self.recent = deque()
        self.pair = {}
        self.stereo_at = self.depth_at = self.imu_at = None
        self.last_ir_check = self.last_depth_check = -math.inf
        self.depth_reason = 'waiting for depth and optical TF'
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        live = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/land_air/status', retained)
        if mode == 'usb':
            self.usb_status_pub = self.create_publisher(String, '/land_air/usb_status', retained)
            self._usb_last = ''
            self.create_timer(.25, self.usb_status, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.path_pub = self.create_publisher(Path, '/planner/path', retained)
        self.base_pub = self.create_publisher(PoseStamped, '/land_air/base_pose', 2)
        self.preview = self.create_publisher(Vector3Stamped, '/land_air/track_preview', 2)
        if mode != 'demo':
            self.create_subscription(PoseWithCovarianceStamped, '/ov_msckf/poseimu', self.on_pose, live)
            self.create_subscription(Imu, '/camera/camera/imu', self.on_imu, live)
            self.create_subscription(CameraInfo, '/camera/camera/depth/camera_info', self.on_info, live)
            self.create_subscription(Image, '/camera/camera/depth/image_rect_raw', self.on_depth, live)
            for side in (1, 2):
                self.create_subscription(Image, f'/camera/camera/infra{side}/image_rect_raw',
                                         lambda msg, index=side: self.on_ir(index, msg), live)
        if grid is None:
            self.local_tf = TransformBroadcaster(self)
            self.create_service(Trigger, '/land_air/origin', self.origin)
            self.create_subscription(PoseStamped, '/land_air/target', self.goal, 1)
        else:
            self.map_pub = self.create_publisher(OccupancyGrid, '/land_air/map', retained)
            self.create_subscription(PoseStamped, '/land_air/align', self.align, 1)
            self.create_subscription(PoseStamped, '/goal_pose', self.goal, 1)
            self.publish_map()
        self.create_service(Trigger, '/land_air/stop', self.stop)
        self.report('IDLE: waiting for sensor data')
        self.create_timer(.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        if mode == 'usb':
            from .usb_mavlink import FoldDriveBridge, UsbBridge
            self.bridge = (FoldDriveBridge if self.fold_usb else UsbBridge).open()
            try:
                self.create_timer(.01, self.bridge.poll, clock=Clock(clock_type=ClockType.STEADY_TIME))
                if self.fold_usb:
                    self.bridge.authorize()
                    self.get_logger().info('LAV2 已收到禁用零速 ACK，等待规划和独立 start')
            except BaseException:
                self.bridge.close()
                raise
        self.create_service(Trigger, '/land_air/start', self.start)

    def usb_status(self):
        message = self.bridge.reason
        if not message:
            message = 'tracking ACK' if self.bridge.report.tracks_active else 'disabled zero ACK'
        if message != self._usb_last:
            self.get_logger().info('USB: ' + message)
            self.usb_status_pub.publish(String(data=message))
            self._usb_last = message

    def report(self, state):
        if self.state != state:
            self.state = state
            label = ('mapless ' if self.grid is None else '') + self.mode
            self.get_logger().info(f'{label}: {state}')
            self.status_pub.publish(String(data=label + ' ' + state))

    def sample(self, msg, timeout):
        # Map the original measurement age to a steady deadline at receipt.
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if stamp <= 0 or not -.02 <= age < timeout:
            raise ValueError('stale or unsynchronized measurement')
        return time.monotonic() - max(age, 0.)

    def on_info(self, msg):
        self.info = msg

    def on_imu(self, msg):
        try:
            self.imu_at = self.sample(msg, self.cfg.pose_timeout_s)
        except ValueError:
            self.imu_at = None

    def on_ir(self, side, msg):
        now = time.monotonic()
        if now - self.last_ir_check < .075:
            return
        self.pair[side] = msg
        if len(self.pair) < 2:
            return
        left, right = self.pair[1], self.pair[2]
        diff = Time.from_msg(left.header.stamp).nanoseconds - Time.from_msg(right.header.stamp).nanoseconds
        if abs(diff) > 8_000_000:
            del self.pair[1 if diff < 0 else 2]
            return
        self.pair.clear()
        self.last_ir_check = now
        try:
            at = min(self.sample(m, self.cfg.visual_timeout_s) for m in (left, right))
            if stereo_geometry(image_array(left), image_array(right)):
                self.stereo_at = at
        except ValueError:
            self.stereo_at = None

    def on_depth(self, msg):
        if self.info is None or time.monotonic() - self.last_depth_check < .045:
            return
        self.last_depth_check = time.monotonic()
        try:
            at = self.sample(msg, self.cfg.depth_timeout_s)
            if msg.header.frame_id != 'camera_depth_optical_frame':
                raise ValueError('unexpected depth frame')
            tf = self.buffer.lookup_transform('camera_link', msg.header.frame_id, Time())
            extrinsic = optical_to_base(tf.transform, self.cfg)
            if not depth_clear(msg, self.info, extrinsic, self.cfg):
                raise ValueError('obstacle or insufficient depth coverage')
            self.depth_at, self.depth_reason = at, ''
        except (ValueError, TransformException) as exc:
            self.depth_at, self.depth_reason = None, str(exc)
            if self.active:
                self.cancel('STOP: ' + self.depth_reason, lose_alignment=True)

    def ingest_vio(self, msg):
        if msg.header.frame_id != 'global':
            raise ValueError('expected global VIO pose')
        at = self.sample(msg, self.cfg.pose_timeout_s)
        p = msg.pose.pose.position
        xyh, height, tilt = pose_in_vio([p.x, p.y, p.z], quaternion(msg.pose.pose.orientation), self.cfg)
        if tilt > math.radians(self.cfg.max_tilt_deg):
            raise ValueError('excessive base tilt')
        var = [msg.pose.covariance[i] for i in (0, 7, 14)]
        if not all(0. < v <= self.cfg.max_sigma_m**2 for v in var):
            raise ValueError('invalid or excessive VIO variance')
        if self.vio and at <= self.vio[0]:
            raise ValueError('non-increasing VIO time')
        self.vio = at, xyh, height
        if self.gate is None:
            return
        self.gate.observe(at, 'global', (*xyh[:2], height), var, stereo_time=self.stereo_at)
        if self.gate.fault:
            raise ValueError(self.gate.fault)
        if abs(height - self.anchor_z) > .10:
            raise ValueError('base height changed on flat course')
        self.base = self.alignment.apply(xyh)
        self.recent.append((at, self.base))
        while self.recent and at - self.recent[0][0] > .65:
            self.recent.popleft()
        first_at, first = self.recent[0]
        dt = at - first_at
        if math.dist(first[:2], self.base[:2]) > self.gate.limits.max_speed_mps * dt + .04:
            raise ValueError('implausible VIO motion')
        if abs(wrap(first[2] - self.base[2])) > max(1.2, 2*self.cfg.max_yaw_rps)*dt + .12:
            raise ValueError('implausible VIO rotation')
        pose = stamped_pose(self.base, msg.header.stamp, self.frame)
        self.base_pub.publish(pose)
        if self.grid is None:
            # An independent planar frame for RViz. Never re-parent imu or camera_link.
            tf = TransformStamped()
            tf.header, tf.child_frame_id = pose.header, 'land_air_base'
            tf.transform.translation.x, tf.transform.translation.y = self.base[:2]
            tf.transform.rotation = pose.pose.orientation
            self.local_tf.sendTransform(tf)

    def on_pose(self, msg):
        try:
            self.ingest_vio(msg)
        except ValueError as exc:
            self.vio = None
            if self.alignment:
                self.cancel('FAULT: ' + str(exc), lose_alignment=True)
            elif self.state.startswith('IDLE'):
                self.report('IDLE: ' + str(exc))

    def sensor_issue(self):
        now = time.monotonic()
        if self.vio is None or now - self.vio[0] >= self.cfg.pose_timeout_s:
            return 'VIO missing or stale'
        if self.imu_at is None or now - self.imu_at >= self.cfg.pose_timeout_s:
            return 'IMU missing or stale'
        if self.stereo_at is None or now - self.stereo_at >= self.cfg.visual_timeout_s:
            return 'insufficient stereo matches'
        if self.depth_at is None or now - self.depth_at >= self.cfg.depth_timeout_s:
            return self.depth_reason or 'depth timeout'
        return ''

    def operator_pose(self, msg):
        self.sample(msg, 2.)
        p, q = msg.pose.position, msg.pose.orientation
        if msg.header.frame_id != self.frame or not np.isfinite([p.x, p.y, p.z, *quaternion(q)]).all():
            raise ValueError('expected finite pose in ' + self.frame)
        if self.grid is None and Time.from_msg(msg.header.stamp).nanoseconds < self.aligned_ns:
            raise ValueError('target predates current origin')
        if abs(q.x) > .001 or abs(q.y) > .001 or abs(math.hypot(q.z, q.w) - 1) > .001:
            raise ValueError('expected planar unit quaternion')
        return (p.x, p.y, wrap(2*math.atan2(q.z, q.w)))

    def set_alignment(self, target):
        self.alignment = Alignment(self.vio[1], target)
        self.aligned_ns = self.get_clock().now().nanoseconds
        self.anchor_z = self.vio[2]
        self.base = target
        self.recent.clear()
        self.gate = VioInterlock(Limits(self.cfg.pose_timeout_s, self.cfg.visual_timeout_s,
                                        max(.35, 2*self.cfg.max_track_mps), .04, self.cfg.max_sigma_m))
        # Automatic zeroing is one-shot. A fault must never silently move the frame.
        self.origin_pending = False
        if self.grid is None:
            self.report('ORIGIN READY: target X Y YAW in land_air_start')
        else:
            self.report('ALIGNED: choose a goal in map')

    def origin(self, request, response):
        if self.active:
            self.cancel('STOP: stopped before origin change')
            response.message = 'Tracking stopped. Confirm standstill and request origin again.'
            return response
        self.cancel('RESETTING ORIGIN', lose_alignment=True)
        self.origin_pending = False
        issue = self.sensor_issue()
        if issue:
            response.message = 'ORIGIN REJECTED: ' + issue
            self.report(response.message)
            return response
        self.set_alignment((0., 0., 0.))
        response.success, response.message = True, self.state
        return response

    def align(self, msg):
        if self.active:
            self.cancel('STOP: stop before changing alignment', lose_alignment=True)
            return
        self.cancel('ALIGNING', lose_alignment=True)
        try:
            target = self.operator_pose(msg)
            issue = self.sensor_issue()
            if issue:
                raise ValueError(issue)
            if not self.grid.clear_segment(target[:2], target[:2]):
                raise ValueError('anchor outside known traversable area')
            self.set_alignment(target)
        except ValueError as exc:
            self.report('ALIGN REJECTED: ' + str(exc))

    def goal(self, msg):
        # Any replacement invalidates the previous command and requires a new start.
        self.cancel('PLANNING')
        try:
            target = self.operator_pose(msg)
            issue = self.sensor_issue()
            if not self.alignment or issue:
                raise ValueError(issue or ('set origin first' if self.grid is None else 'align first'))
            if self.grid is None:
                route = [self.base[:2], target[:2]]
            else:
                route = self.grid.route(self.base[:2], target[:2])
            self.tracker = Tracker(self.grid, route, target[2], self.cfg)
            path = Path()
            path.header.frame_id = self.frame
            path.header.stamp = self.get_clock().now().to_msg()
            for a, b in zip(route, route[1:]):
                yaw = math.atan2(b[1]-a[1], b[0]-a[0])
                path.poses.append(stamped_pose((*a, yaw), path.header.stamp, self.frame))
            path.poses.append(stamped_pose(target, path.header.stamp, self.frame))
            self.path_pub.publish(path)
            self.planned_at = time.monotonic()
            self.report(f'READY: {len(route)} ground points, start within 30 s')
        except ValueError as exc:
            self.report('NO ROUTE: ' + str(exc))

    def start(self, request, response):
        if self.active:
            response.message = 'Already tracking'
            return response
        issue = self.sensor_issue()
        if not self.tracker or not self.gate or not self.base:
            issue = 'check origin and send a fresh target' if self.grid is None else 'align and plan a fresh route first'
        elif time.monotonic() - self.planned_at > 30 or math.dist(self.base[:2], self.tracker.path[0]) > .05:
            issue = 'start moved or route expired, select goal again'
        elif not self.gate.enable_after_alignment():
            issue = self.gate.fault or 'wait for two valid poses'
        if not issue and self.bridge:
            self.bridge.reset()
            issue = self.bridge.reason
        if issue:
            response.message = issue
            return response
        self.active = response.success = True
        self.run_started = time.monotonic()
        self.motion_since, self.motion_pose = self.run_started, self.base
        self.report('TRACKING')
        response.message = self.mode + ' tracking started'
        return response

    def stop(self, request, response):
        self.cancel('STOP: operator')
        if self.fold_usb and (self.bridge.error or self.bridge.phase != 'finished'):
            response.success = False
            response.message = '已清空路线，飞控停止未确认，请检查履带。' + self.bridge.reason
            return response
        response.success, response.message = True, 'Route cleared, output disabled'
        return response

    def output(self, left, right, enable):
        if self.bridge:
            self.bridge.send(left, right, enable)
        preview = Vector3Stamped()
        preview.header.frame_id = 'base_link'
        preview.header.stamp = self.get_clock().now().to_msg()
        preview.vector.x, preview.vector.y = float(left), float(right)
        self.preview.publish(preview)

    def cancel(self, reason, lose_alignment=False):
        self.active = False
        self.tracker = None
        if self.fold_usb and reason.startswith(('STOP:', 'FAULT:', 'ARRIVED')):
            self.bridge.finish()
        self.output(0., 0., False)
        empty = Path()
        empty.header.frame_id = self.frame
        empty.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(empty)
        if lose_alignment:
            self.alignment = self.base = self.gate = None
            self.recent.clear()
        self.report(reason)

    def tick(self):
        issue = self.sensor_issue()
        if self.origin_pending and not issue:
            self.set_alignment((0., 0., 0.))
        if self.alignment and issue:
            self.cancel('FAULT: ' + issue, lose_alignment=True)
            return
        if not self.active:
            self.output(0., 0., False)
            if not self.alignment and self.state.startswith('IDLE'):
                self.report('IDLE: ' + (issue or 'sensors ready, send align'))
            return
        try:
            if not self.gate.permitted():
                raise ValueError(self.gate.fault or 'VIO permission lost')
            if self.bridge and not self.bridge.ready():
                raise ValueError(self.bridge.reason)
            if time.monotonic() - self.run_started > 120:
                raise ValueError('route time limit')
            left, right, done = self.tracker.command(self.base)
            if done:
                self.cancel('ARRIVED')
                return
            if self.bridge:
                moved = math.dist(self.base[:2], self.motion_pose[:2]) >= .02
                turned = abs(wrap(self.base[2] - self.motion_pose[2])) >= .06
                if moved or turned:
                    self.motion_since, self.motion_pose = time.monotonic(), self.base
                elif time.monotonic() - self.motion_since > 2.:
                    raise ValueError('no measured progress for 2 s')
            self.output(left, right, True)
        except ValueError as exc:
            self.cancel('FAULT: ' + str(exc), lose_alignment=True)

    def publish_map(self):
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = float(self.grid.resolution)
        msg.info.width, msg.info.height = self.grid.safe.shape
        msg.info.origin.position.x, msg.info.origin.position.y = map(float, self.grid.origin[:2])
        msg.info.origin.orientation.w = 1.
        msg.data.frombytes(np.where(self.grid.safe.T, 0, 100).astype(np.int8).tobytes())
        self.map_pub.publish(msg)


def main():
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument('map_file', nargs='?')
    parser.add_argument('floor_z', type=float, nargs='?')
    parser.add_argument('config')
    parser.add_argument('--mapless', action='store_true')
    parser.add_argument('--mode', choices=['shadow', 'usb', 'px4'], default='shadow')
    args = parser.parse_args()
    cfg = Config.load(args.config)
    if args.mapless:
        if args.map_file is not None or args.floor_z is not None:
            parser.error('omit map_file and floor_z for --mapless')
        grid = None
    else:
        if args.map_file is None or args.floor_z is None:
            parser.error('provide map_file and floor_z or explicitly select --mapless')
        grid = GroundMap.load(args.map_file, args.floor_z, cfg.radius_m + cfg.margin_m,
                              cfg.height_m + cfg.margin_m, cfg.max_cells)
    rclpy.init(args=[])
    node = GroundNode(grid, cfg, args.mode)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node.bridge:
            node.bridge.close()
        node.destroy_node()
        rclpy.try_shutdown()
