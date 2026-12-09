"""Black-box Humble test. Launch gate_wall with autostart:=false in its own ROS domain."""
import argparse
from collections import OrderedDict
from math import hypot, pi
from time import monotonic

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import Image, JointState, PointCloud2
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from tabv_rviz.model import Config, GROUND_BASE_Z, base_height


def stamp(msg):
    t = msg.header.stamp
    return t.sec*1_000_000_000 + t.nanosec


class Probe(Node):
    def __init__(self, expect_rviz, ground_first):
        super().__init__('tabv_acceptance')
        self.expect_rviz = expect_rviz
        self.ground_first = ground_first
        self.srv = self.create_client(SetBool, '/morphology/ground_open')
        self.open_request = None
        self.open_idle = False
        self.ground_open_samples = self.ground_close_samples = 0
        self.shape_events = []
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.odom = None
        self.by_stamp = OrderedDict()
        self.last_joint = None
        self.sent = False
        self.cubes = self.planned = self.cloud = self.depth = self.model = False
        self.climbed = self.moved = self.arrived = False
        self.modes = []
        self.opening, self.closing = [], []
        self.highest = 0.0
        self.opened = False
        self.create_subscription(Odometry, '/tabv/odom', self.odom_callback, 30)
        self.create_subscription(JointState, '/joint_states', self.joints, 30)
        self.create_subscription(MarkerArray, '/tabv/scene', self.markers, latched)
        self.create_subscription(Path, '/planner/path', self.route, latched)
        self.create_subscription(Image, '/camera/depth/image_rect_raw', self.image, 2)
        self.create_subscription(PointCloud2, '/perception/points', self.points, 2)
        self.create_subscription(String, '/tabv/mode', self.mode, 30)
        self.create_subscription(String, '/morphology/mode', self.shape, 30)
        self.create_subscription(String, '/robot_description', self.description, latched)
        self.create_subscription(Marker, '/tabv/label', self.label, 5)

    def description(self, msg):
        self.model = ('joint1' in msg.data and 'joint9' in msg.data
                      and 'package://tabv_rviz/meshes/' in msg.data)

    def markers(self, msg):
        self.cubes = sum(m.type == Marker.CUBE and m.ns == 'known_map'
                         and m.header.frame_id == 'map' for m in msg.markers) == 3

    def image(self, msg):
        if (msg.header.frame_id == 'sim_camera_optical' and msg.encoding == '32FC1'
                and msg.width*msg.height > 0 and len(msg.data) == 4*msg.width*msg.height):
            a = np.frombuffer(msg.data, dtype='<f4')
            self.depth |= bool(((a > 0.09) & np.isfinite(a)).any())

    def points(self, msg):
        if (msg.header.frame_id == 'sim_camera_optical' and msg.point_step == 12
                and len(msg.data) == msg.width*msg.height*msg.point_step
                and [f.name for f in msg.fields] == ['x', 'y', 'z']):
            points = np.frombuffer(msg.data, dtype='<f4').reshape(-1, 3)
            self.cloud |= bool(np.isfinite(points).all(axis=1).any())

    def route(self, msg):
        if self.sent and msg.header.frame_id == 'map' and len(msg.poses) >= 2:
            last = msg.poses[-1].pose.position
            above_wall = [p.pose.position.z for p in msg.poses if 1.80 <= p.pose.position.x <= 2.02]
            self.planned |= (hypot(last.x-3.0, last.y) <= 0.01 and bool(above_wall)
                             and min(above_wall) > .40)

    def mode(self, msg):
        if self.sent and (not self.modes or self.modes[-1] != msg.data):
            self.modes.append(msg.data)

    def label(self, msg):
        self.open_idle |= msg.text.startswith('open/GROUND/')
        self.arrived |= self.sent and msg.text.startswith('arrived')

    def shape(self, msg):
        if not self.shape_events or self.shape_events[-1] != msg.data:
            self.shape_events.append(msg.data)

    def odom_callback(self, msg):
        if msg.header.frame_id != 'map' or msg.child_frame_id != 'base_link':
            raise AssertionError('Unexpected odometry frames')
        self.odom = msg.pose.pose.position
        height = self.odom.z-GROUND_BASE_Z
        self.highest = max(self.highest, height)
        if self.sent:
            self.moved |= (0.1 < self.odom.x < 2.9)
            self.climbed |= height > Config().trigger_height + .01
        self.join(stamp(msg), 'height', height)

    def joints(self, msg):
        q = dict(zip(msg.name, msg.position))
        if set(q) != {'joint1','joint2','joint3','joint6','joint7','joint8','joint9'}:
            raise AssertionError('CAD joint state incomplete')
        if abs(q['joint1']-q['joint2']) > 1e-5:
            raise AssertionError('Simulated symmetric folding is inconsistent')
        self.last_joint = q['joint1']
        self.join(stamp(msg), 'joint', self.last_joint)

    def join(self, t, kind, value):
        values = self.by_stamp.setdefault(t, {})
        values[kind] = value
        if len(values) == 2:
            self.by_stamp.pop(t)
            q = values['joint']
            if (self.ground_first and self.open_request is not None and
                    values['height'] < 0.05 and 0.15 < q < pi/2-0.15):
                assert abs(values['height']+GROUND_BASE_Z-base_height(-q)) < 1e-5
                assert self.odom is not None and hypot(self.odom.x, self.odom.y) < 0.005
                if self.sent:
                    self.ground_close_samples += 1
                else:
                    self.ground_open_samples += 1
            elif self.sent and values['height'] > 0.05:
                if q < 0.03:
                    self.opened = True
                if 0.15 < q < pi/2-0.15:
                    (self.closing if self.opened else self.opening).append(values['height'])
        while len(self.by_stamp) > 200:
            self.by_stamp.popitem(last=False)

    def ready(self):
        # The dynamic link transforms require both robot_state_publisher and
        # joint_states. The optical frame exercises the independent sensor node.
        names = set(self.get_node_names())
        self.tf_ok = all(self.tf_buffer.can_transform('map', leaf, Time())
                         for leaf in ['base', 'link1', 'link2', 'link9', 'sim_camera_optical'])
        self.rviz_ok = not self.expect_rviz or bool(names.intersection({'rviz', 'rviz2'}))
        return (self.tf_ok and self.rviz_ok and self.cubes and self.model and self.depth and self.cloud
                and self.odom is not None and self.last_joint is not None
                and self.goal_pub.get_subscription_count() > 0)

    def send_goal(self):
        assert hypot(self.odom.x, self.odom.y) < 0.01, 'Use a fresh gate_wall launch with autostart:=false'
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.orientation.w = 3.0, 1.0
        self.sent = True
        self.goal_pub.publish(goal)
        print('ROS discovery, robot TF, known map and sensor streams ready. Sent (3, 0, 0).', flush=True)

    def verify_finish(self):
        expected = ['GROUND', 'TAKEOFF', 'MORPH_AIR', 'AIR',
                    'MORPH_AIR', 'LANDING', 'GROUND']
        if self.ground_first:
            assert self.modes[-len(expected):] == expected and 'MORPH_GROUND' in self.modes[:-len(expected)], self.modes
            assert self.ground_open_samples > 0 and self.ground_close_samples > 0
            required = ['FOLDED','OPENING','OPEN','CLOSING','FOLDED',
                        'OPENING','OPEN','CLOSING','FOLDED']
            assert self.shape_events == required, self.shape_events
        else:
            assert self.modes == expected, self.modes
        assert self.opening and self.closing and self.opened, 'Both joint sweeps must be sampled'
        observed = self.opening + self.closing
        assert max(abs(z-Config().trigger_height) for z in observed) < 0.025, (min(observed),max(observed))
        assert self.planned and self.moved and self.climbed, 'Expected a planned flyover and simulated motion'
        assert self.ready(), 'Missing TF, geometry or sensor after reaching goal'
        assert hypot(self.odom.x-3.0, self.odom.y) < 0.012 and abs(self.odom.z-GROUND_BASE_Z) < 0.01
        assert abs(self.last_joint-pi/2) < 0.02, 'Robot did not fold after landing'
        print(f'PASS ROS mode sequence={self.modes}, peak z={self.highest:.3f}, '
              f'morph z=[{min(observed):.3f},{max(observed):.3f}], '
              f'final xy=({self.odom.x:.4f},{self.odom.y:.4f})', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=100)
    parser.add_argument('--no-rviz', action='store_true', help='Run the same checks without requiring an RViz process')
    parser.add_argument('--ground-first', action='store_true',
                        help='Open on the ground, then verify automatic refolding before navigation')
    args = parser.parse_args()
    rclpy.init()
    node = Probe(not args.no_rviz, args.ground_first)
    try:
        deadline = monotonic() + args.timeout
        while monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.10)
            if not node.sent and node.ready():
                if not node.ground_first:
                    node.send_goal()
                elif node.open_request is None and node.srv.service_is_ready():
                    node.open_request = node.srv.call_async(SetBool.Request(data=True))
                elif node.open_request is not None and node.open_request.done():
                    response = node.open_request.result()
                    assert response.success, response.message
                    if node.open_idle:
                        node.send_goal()
            if node.arrived:
                node.verify_finish()
                return
        summary = (f'sent={node.sent} map={node.cubes} URDF={node.model} image={node.depth} '
                   f'cloud={node.cloud} modes={node.modes} planned={node.planned} '
                   f'peak_z={node.highest:.3f} opening={len(node.opening)} closing={len(node.closing)} '
                   f'nodes={node.get_node_names()}')
        raise TimeoutError(summary)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
