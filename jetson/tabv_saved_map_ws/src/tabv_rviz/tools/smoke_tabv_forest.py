"""Live Humble test for the captured Noetic forest. Start scene:=tabv autostart:=false."""
import argparse
import hashlib
import json
from collections import OrderedDict
from math import atan2, ceil, cos, dist, hypot, pi, sin
from time import monotonic

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState, PointCloud2
from std_msgs.msg import String
from visualization_msgs.msg import Marker

from tabv_rviz.model import Config, GROUND_BASE_Z, body_pose_clear, load_world


CLOUD_SHA256 = '70c5a3eb936b580940d8e652f6e32c03f237166e57076f6a4737f8e259f74dfc'


def wall_crossing(a, b):
    if a[0] < 0 <= b[0]:
        fraction = -a[0] / (b[0] - a[0])
        return a[2] + fraction * (b[2] - a[2])
    return None


def stamp(message):
    t = message.header.stamp
    return (t.sec, t.nanosec)


class ForestProbe(Node):
    def __init__(self):
        super().__init__('tabv_forest_probe')
        self.world, self.start, self.goal = load_world('tabv')
        assert hashlib.sha256(self.world.voxels.raw).hexdigest() == CLOUD_SHA256
        self.modes = []
        self.cloud_ok = self.sent = self.arrived = False
        self.path_size = 0
        self.stats = {}
        self.odom = self.last_angle = None
        self.angles_by_stamp = OrderedDict()
        self.open_heights, self.close_heights = [], []
        self.crossed_at = None
        self.last_body = self.paired_stamp = self.start_stamp = self.arrival_stamp = None
        self.body_checks = self.pose_pairs = 0
        self.ground_before = self.ground_after = self.air_xy = 0.
        self.climbing_xy = self.descending_xy = self.peak = 0.
        self.takeoff_xy = self.landing_xy = None
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PointCloud2, '/map_generator/global_cloud', self.cloud, retained)
        self.create_subscription(Path, '/planner/path', self.path, retained)
        self.create_subscription(String, '/planner/tabv_stats', self.diagnostics, retained)
        self.create_subscription(Odometry, '/tabv/odom', self.odometry, 300)
        self.create_subscription(JointState, '/joint_states', self.joints, 300)
        self.create_subscription(String, '/tabv/mode', self.mode, 40)
        self.create_subscription(Marker, '/tabv/label', self.label, 5)

    def cloud(self, msg):
        if self.cloud_ok:
            return
        assert msg.width * msg.height == 103260 and msg.point_step == 16 and not msg.is_bigendian
        assert msg.row_step == msg.width * msg.point_step and len(msg.data) == 1652160
        assert [(f.name, f.offset, f.datatype, f.count) for f in msg.fields] == [
            ('x', 0, 7, 1), ('y', 4, 7, 1), ('z', 8, 7, 1)]
        assert hashlib.sha256(bytes(msg.data)).hexdigest() == CLOUD_SHA256
        assert msg.header.frame_id in ('world', 'map')
        self.cloud_ok = True

    def path(self, msg):
        if not self.sent or not msg.poses:
            return
        assert msg.header.frame_id == 'map'
        positions = [pose.pose.position for pose in msg.poses]
        xyz = np.array([[p.x, p.y, p.z] for p in positions])
        assert np.isfinite(xyz).all()
        assert np.allclose(xyz[0], [*self.start[:2], GROUND_BASE_Z], atol=.005)
        assert np.allclose(xyz[-1], [*self.goal[:2], GROUND_BASE_Z], atol=.005)
        # Detect discontinuous jumps in the dense published reference.
        assert np.linalg.norm(np.diff(xyz, axis=0), axis=1).max() < .2
        crossings = [z for a, b in zip(xyz, xyz[1:]) if (z := wall_crossing(a,b)) is not None]
        assert crossings and min(crossings) > 1.0, ('reference missed centre wall', crossings)
        self.path_size = len(xyz)

    def diagnostics(self, msg):
        if self.sent:
            self.stats = json.loads(msg.data)

    def mode(self, msg):
        if self.sent and (not self.modes or self.modes[-1] != msg.data):
            self.modes.append(msg.data)

    def label(self, msg):
        if self.sent and not self.arrived and msg.text.startswith('arrived'):
            self.arrival_stamp = stamp(msg)
            self.arrived = True

    def odometry(self, msg):
        assert (msg.header.frame_id, msg.child_frame_id) == ('map', 'base_link')
        p = msg.pose.pose.position
        pt = (p.x, p.y, p.z)
        if self.sent and self.odom is not None and self.crossed_at is None:
            self.crossed_at = wall_crossing(self.odom, pt)
        self.odom = pt
        self.twist = msg.twist.twist
        q = msg.pose.pose.orientation
        self.yaw = atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.observe(stamp(msg), 'pose', (*pt, self.yaw))

    def joints(self, msg):
        joints = dict(zip(msg.name, msg.position))
        q = joints['joint1']
        assert abs(q - joints['joint2']) < 1e-6
        self.observe(stamp(msg), 'angle', q)

    def observe(self, t, key, value):
        observation = self.angles_by_stamp.setdefault(t, {})
        observation[key] = value
        if len(observation) == 2:
            self.angles_by_stamp.pop(t)
            q = observation['angle']
            body = (*observation['pose'], -q)
            height = body[2] - GROUND_BASE_Z
            if self.sent:
                self.check_body(t, body)
            if self.sent and self.last_angle is not None and .12 < q < pi/2-.12:
                if q < self.last_angle - 1e-6:
                    self.open_heights.append(height)
                    self.takeoff_xy = body[:2]
                elif q > self.last_angle + 1e-6:
                    self.close_heights.append(height)
                    self.landing_xy = body[:2]
            self.last_angle = q
            self.last_body = body
            self.paired_stamp = t
        while len(self.angles_by_stamp) > 300:
            assert not self.sent, 'Missing matching odometry/joints during the recorded trajectory'
            self.angles_by_stamp.popitem(last=False)

    def check_body(self, t, body):
        # Use the observed absolute base height. Morphology moves the CAD origin
        # differently on the ground and in the air, so inference from mode is unsafe.
        a = self.last_body or body
        xy = dist(a[:2], body[:2])
        self.peak = max(self.peak, body[2] - GROUND_BASE_Z)
        if max(a[2], body[2]) < GROUND_BASE_Z + .01 and max(a[4], body[4]) < -pi/2 + .01:
            if self.close_heights:
                self.ground_after += xy
            elif not self.open_heights:
                self.ground_before += xy
        if min(a[4], body[4]) > -.01:
            self.air_xy += xy
            # Measure horizontal travel while actually gaining / losing height.
            # Ignore numerical jitter during hovering or level motion.
            if body[2] > a[2] + 1e-4:
                self.climbing_xy += xy
            if body[2] < a[2] - 1e-4:
                self.descending_xy += xy
        turn = atan2(sin(body[3]-a[3]), cos(body[3]-a[3]))
        morph = body[4]-a[4]
        n = max(1, ceil(dist(a[:3], body[:3])/.02), ceil(abs(turn)/.05), ceil(abs(morph)/.05))
        for k in range(1, n+1):
            f = k/n
            pose = (*(v+f*(w-v) for v,w in zip(a[:3],body[:3])), a[3]+f*turn, a[4]+f*morph)
            assert body_pose_clear(self.world, *pose), f'Actual body intersects forest at {t}, pose={pose}'
        self.pose_pairs += 1
        self.body_checks += n

    def send_if_ready(self):
        if self.sent or not self.cloud_ok or self.odom is None or self.last_angle is None:
            return
        if self.goal_pub.get_subscription_count() == 0:
            return
        assert hypot(self.odom[0]-self.start[0], self.odom[1]-self.start[1]) < .01, 'Start a fresh autostart:=false launch'
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = self.goal[:2]
        msg.pose.orientation.z, msg.pose.orientation.w = sin(self.goal[2]/2), cos(self.goal[2]/2)
        self.sent = True
        self.start_stamp = self.paired_stamp
        self.goal_pub.publish(msg)
        print('Original Noetic cloud SHA256 verified. Goal sent:', self.goal, flush=True)

    def finish(self):
        assert self.pose_pairs > 0 and self.body_checks >= self.pose_pairs
        assert not any(self.start_stamp < t <= self.arrival_stamp for t in self.angles_by_stamp), 'Unpaired poses before arrival'
        assert self.path_size > 0 and self.crossed_at is not None and self.crossed_at > 1.
        assert self.modes == ['GROUND','TAKEOFF','MORPH_AIR','AIR',
                              'MORPH_AIR','LANDING','GROUND'], self.modes
        assert self.open_heights and self.close_heights, 'Both actual arm sweeps must be observed'
        heights = self.open_heights + self.close_heights
        assert max(abs(v - Config().trigger_height) for v in heights) < .025, heights
        assert self.takeoff_xy[0] < 0 < self.landing_xy[0]
        assert min(self.ground_before, self.ground_after) > .25, 'Expected tracks on both sides of the wall'
        assert min(self.climbing_xy, self.descending_xy) > .03, 'Expected coordinated horizontal and vertical flight'
        assert abs(self.last_angle - pi/2) < .01
        assert hypot(self.odom[0]-self.goal[0], self.odom[1]-self.goal[1]) < .012
        assert abs(self.odom[2]-GROUND_BASE_Z) < .012
        assert abs(atan2(sin(self.yaw-self.goal[2]), cos(self.yaw-self.goal[2]))) < .025
        assert max(abs(v) for v in (self.twist.linear.x,self.twist.linear.y,self.twist.linear.z,
                                    self.twist.angular.z)) < .02
        search = self.stats.get('search', self.stats)
        opt = self.stats.get('optimization', self.stats)
        assert search['expanded'] > 0 and search['lattice_generated'] > 0, search
        assert search['air_lattice_edges'] + search['shot_edges'] > 0, search
        assert opt['spline_runs'] > 0 and opt['spline_accepted'] > 0, opt
        assert opt['spline_ground_improved'] > 0 and opt['spline_air_improved'] > 0, opt
        print('PASS', json.dumps({'points': 103260, 'sha256': CLOUD_SHA256, 'route_samples': self.path_size,
              'actual_paired_poses': self.pose_pairs, 'actual_body_checks': self.body_checks,
              'actual_wall_crossing_z': self.crossed_at, 'actual_morph_z_range': [min(heights), max(heights)],
              'actual_takeoff_xy': self.takeoff_xy, 'actual_landing_xy': self.landing_xy,
              'actual_ground_xy_before_m': self.ground_before, 'actual_ground_xy_after_m': self.ground_after,
              'actual_air_xy_m': self.air_xy, 'actual_climbing_xy_m': self.climbing_xy,
              'actual_descending_xy_m': self.descending_xy, 'actual_peak_relative_z_m': self.peak,
              'final_xyz': self.odom, 'modes': self.modes, 'stats': self.stats}, ensure_ascii=False), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=180)
    args = parser.parse_args()
    rclpy.init()
    node = ForestProbe()
    try:
        deadline = monotonic() + args.timeout
        while monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.12)
            node.send_if_ready()
            if node.arrived and node.stats and node.path_size and node.paired_stamp >= node.arrival_stamp:
                node.finish()
                return
        raise TimeoutError(f'cloud={node.cloud_ok} sent={node.sent} route={node.path_size} '
                           f'arrived={node.arrived} modes={node.modes} odom={node.odom} stats={node.stats}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

