"""ROS 2 I/O for the self-contained, kinematic RViz navigation demonstration."""
from collections import deque
import json
from concurrent.futures import ThreadPoolExecutor
from dataclasses import fields, replace
from math import atan2, cos, degrees, hypot, isfinite, sin
from threading import Event

import rclpy
from geometry_msgs.msg import Point, PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState, PointCloud2, PointField
from std_msgs.msg import Float64, Float64MultiArray, Header, String
from std_srvs.srv import SetBool
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from .execution import Motion
from .model import Config, JOINT3_ANGLE, World, base_world_z, load_world
from .planner import plan


def yaw_quaternion(rotation, yaw):
    rotation.z, rotation.w = sin(yaw * 0.5), cos(yaw * 0.5)


def stamped_pose(sample, header):
    pose = PoseStamped(header=header)
    pose.pose.position = Point(x=float(sample.x), y=float(sample.y), z=float(base_world_z(sample)))
    yaw_quaternion(pose.pose.orientation, sample.yaw)
    return pose


def marker(header, group, index, kind, rgba):
    m = Marker(header=header, ns=group, id=index, type=kind, action=Marker.ADD)
    m.pose.orientation.w = 1.0
    m.color.r, m.color.g, m.color.b, m.color.a = rgba
    return m


def publish_forest_cloud(forest, header, publisher, broadcaster, extra_transforms=()):
    transform = TransformStamped(header=header, child_frame_id=forest.frame)
    transform.transform.rotation.w = 1.
    broadcaster.sendTransform([transform, *extra_transforms])
    fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
              for i, name in enumerate(('x', 'y', 'z'))]
    publisher.publish(PointCloud2(header=Header(stamp=header.stamp, frame_id=forest.frame),
                     height=1, width=len(forest.xyz), fields=fields, point_step=forest.point_step,
                     row_step=len(forest.raw), data=forest.raw, is_bigendian=False, is_dense=True))


def box_markers(world, hdr):
    items = []
    for index, b in enumerate(world.obstacles):
        m = marker(hdr, 'known_map', index, Marker.CUBE, (0.34, 0.45, 0.55, 0.82))
        m.pose.position = Point(x=(b.xmax+b.xmin)*0.5, y=(b.ymax+b.ymin)*0.5,
                                z=(b.zmax+b.zmin)*0.5)
        m.scale.x, m.scale.y, m.scale.z = b.xmax-b.xmin, b.ymax-b.ymin, b.zmax-b.zmin
        items.append(m)
    return items


class Demo(Node):
    camera_navigation = False

    def __init__(self):
        super().__init__('tabv_demo')
        scene = self.declare_parameter('scene', 'tabv').value
        map_file = self.declare_parameter('map_file', '').value
        if self.camera_navigation:
            # Workspace limits and mission poses are inputs. Only the sensor
            # simulator opens the scene or its point-cloud recording.
            if scene == 'tabv':
                bounds, start, goal = (-10., 10., -10., 10.), (-8., 0., 0.), (8., 4., 0.)
            else:
                bounds, start, goal = (-.6, 3.6, -1., 1.), (0., 0., 0.), (3., 0., 0.)
            self.world = World(bounds, ())
        else:
            self.world, start, goal = load_world(scene, map_file)
        defaults = Config()
        cfg_params = {f.name: self.declare_parameter(f.name, getattr(defaults, f.name)).value
                      for f in fields(defaults) if f.init and isinstance(getattr(defaults, f.name), (int, float))}
        self.config = replace(defaults, **cfg_params)
        if self.camera_navigation:
            self.config = replace(self.config, forward_only=True)
        self.playback = self.declare_parameter('playback', 1.0).value
        if not isfinite(self.playback) or self.playback <= 0:
            raise ValueError('playback must be positive and finite')
        self.motion = Motion(start, self.config)
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.future = None
        self.cancel_plan = Event()
        self.pending = None
        self.status = 'ready'
        self.history = deque(maxlen=6000)
        self.frame_count = 0
        self.previous_ns = self.get_clock().now().nanoseconds
        self.last_mode = None
        self.goal = None
        self.goal_feedback = ''
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.scene_pub = self.create_publisher(MarkerArray, '/tabv/scene', retained)
        self.stats_pub = self.create_publisher(String, '/planner/tabv_stats', retained)
        self.stats = {}
        if self.world.voxels is not None:
            self.cloud_pub = self.create_publisher(PointCloud2, '/map_generator/global_cloud', retained)
            self.world_alias = StaticTransformBroadcaster(self)
            self.publish_forest()
        self.label_pub = self.create_publisher(Marker, '/tabv/label', 1)
        self.path_pub = self.create_publisher(Path, '/planner/path', retained)
        self.trace_pub = self.create_publisher(Path, '/tabv/trace', retained)
        self.odom_pub = self.create_publisher(Odometry, '/tabv/odom', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.cmd_pub = self.create_publisher(Twist, '/ground_track/cmd_vel', 10)
        self.speeds_pub = self.create_publisher(Float64MultiArray, '/tabv/track_speeds', 10)
        self.air_pub = self.create_publisher(PoseStamped, '/aerial/setpoint', 10)
        self.angle_pub = self.create_publisher(Float64, '/morphology/state', 10)
        self.angle_cmd_pub = self.create_publisher(Float64, '/morphology/command', 10)
        self.morph_mode_pub = self.create_publisher(String, '/morphology/mode', 10)
        self.morph_srv = self.create_service(SetBool, '/morphology/ground_open', self.on_ground_open)
        self.mode_pub = self.create_publisher(String, '/tabv/mode', 10)
        self.goal_sub = self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        self.broadcaster = TransformBroadcaster(self)
        self.timer = self.create_timer(0.04, self.tick)
        self.publish_map()
        auto = self.declare_parameter('autostart', True).value
        if self.camera_navigation:
            self.init_camera_navigation()
        if auto:
            self.start_plan(goal)

    def header(self):
        return Header(stamp=self.get_clock().now().to_msg(), frame_id='map')

    def publish_forest(self):
        publish_forest_cloud(self.world.voxels, self.header(), self.cloud_pub, self.world_alias)

    def publish_map(self):
        hdr = self.header()
        items = box_markers(self.world, hdr)
        x0, x1, y0, y1 = self.world.bounds
        perimeter = marker(hdr, 'map_bounds', 0, Marker.LINE_STRIP, (0.4, 0.58, 0.65, 1.0))
        perimeter.scale.x = 0.018
        perimeter.points = [Point(x=float(x), y=float(y), z=0.004)
                            for x,y in ((x0,y0),(x1,y0),(x1,y1),(x0,y1),(x0,y0))]
        items.append(perimeter)
        if self.goal is not None:
            x, y, yaw = self.goal
            color = (1., .29, .19, 1.) if self.status == 'no feasible route' else (1., .72, .18, 1.)
            m = marker(hdr, 'requested_goal', 0, Marker.ARROW, color)
            m.pose.position = Point(x=float(x), y=float(y), z=.09)
            yaw_quaternion(m.pose.orientation, yaw)
            m.scale.x, m.scale.y, m.scale.z = .60, .13, .12
            items.append(m)
            label = marker(hdr, 'requested_goal', 1, Marker.TEXT_VIEW_FACING, color)
            label.pose.position = Point(x=float(x), y=float(y), z=.8)
            label.scale.z = .22
            label.text = f'Goal ({x:.1f}, {y:.1f})\n{self.goal_feedback}'
            items.append(label)
        else:
            # A viewer can outlive its planner. Clear this node's retained
            # goal markers when a fresh manual session starts.
            for index in (0, 1):
                items.append(Marker(header=hdr, ns='requested_goal', id=index, action=Marker.DELETE))
        self.scene_pub.publish(MarkerArray(markers=items))

    def on_goal(self, msg):
        if msg.header.frame_id != 'map':
            self.get_logger().warn('Goal must be in the map frame.')
            return
        p, q = msg.pose.position, msg.pose.orientation
        goal = (p.x, p.y, atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
        if not all(isfinite(value) for value in goal):
            self.get_logger().warn('Ignoring non-finite goal.')
            return
        self.goal = goal
        self.get_logger().info(f'Received RViz goal x={goal[0]:.2f}, y={goal[1]:.2f}')
        if self.future is None and not self.motion.running:
            self.pending = None
            self.prepare_goal(goal)
            return
        self.pending = goal
        self.status = 'new goal received'
        self.path_pub.publish(Path(header=self.header()))
        if self.future is not None:
            self.cancel_plan.set()
            self.future.cancel()
            self.goal_feedback = 'Replacing previous plan'
        else:
            self.update_stop_feedback()
        self.publish_map()

    def update_stop_feedback(self):
        if self.motion.stop_for_new_goal(self.world):
            self.goal_feedback = 'Braking for new goal'
        elif self.motion.mode == 'GROUND':
            self.goal_feedback = 'Waiting for a clear stop'
        elif self.motion.mode == 'MORPH_GROUND':
            self.goal_feedback = 'Finishing arm movement'
        else:
            self.goal_feedback = 'Replanning after landing'

    def on_ground_open(self, request, response):
        try:
            if self.future is not None or self.pending is not None:
                raise ValueError('A navigation goal is already pending.')
            moving = self.motion.morph_on_ground(self.world, request.data)
        except ValueError as error:
            response.success, response.message = False, str(error)
        else:
            if moving:
                self.status = 'ground morph'
            response.success = True
            response.message = 'Movement accepted' if moving else 'Already at requested angle'
        return response

    def prepare_goal(self, goal):
        # All navigation paths begin folded. Finish any authorised ground joint
        # motion first, then plan from the current simulated pose.
        try:
            folding = self.motion.morph_on_ground(self.world, False)
        except ValueError as error:
            self.status = 'cannot start route'
            self.goal_feedback = str(error)
            self.publish_map()
            self.get_logger().warn(str(error))
            return
        if folding:
            self.pending, self.status = goal, 'ground morph'
            self.goal_feedback = 'Folding arms'
            self.publish_map()
        else:
            self.start_plan(goal)

    def start_plan(self, goal):
        self.goal, self.status = goal, 'planning'
        self.goal_feedback = 'Planning'
        self.publish_map()
        self.path_pub.publish(Path(header=self.header()))
        start = (self.motion.x, self.motion.y, self.motion.yaw)
        self.stats = {}
        self.cancel_plan = Event()
        self.future = self.pool.submit(plan, self.world, start, goal, self.config, self.stats,
                                       self.cancel_plan.is_set)
        self.get_logger().info(f'Planning to x={goal[0]:.2f}, y={goal[1]:.2f}, yaw={goal[2]:.2f}')

    def poll_plan(self):
        if self.future is None or not self.future.done():
            return
        future, self.future = self.future, None
        if self.cancel_plan.is_set():
            return  # A newer click owns the next plan and the displayed goal.
        try:
            route = future.result()
            self.motion.follow(route)
        except ValueError as error:
            self.status = 'no feasible route'
            reason = str(error)
            if 'overlaps' in reason:
                self.goal_feedback = 'Blocked pose or map boundary'
            elif 'budget' in reason.lower():
                self.goal_feedback = 'Search budget exhausted'
            else:
                self.goal_feedback = 'No feasible route'
            self.publish_map()
            self.stats_pub.publish(String(data=json.dumps(dict(self.stats, error=str(error)))))
            self.get_logger().warn(str(error))
            return
        hdr = self.header()
        self.stats_pub.publish(String(data=json.dumps(self.stats)))
        self.path_pub.publish(Path(header=hdr, poses=[stamped_pose(s, hdr) for s in route]))
        self.status = 'tracking' if self.motion.running else 'arrived'
        self.goal_feedback = 'Tracking' if self.motion.running else 'Arrived'
        self.publish_map()
        self.get_logger().info(f'{len(route)} samples, nominal duration {route[-1].t:.1f} s')

    def tick(self):
        now = self.get_clock().now().nanoseconds
        dt = min(0.15, max(0.0, (now-self.previous_ns)*1e-9))
        self.previous_ns = now
        self.poll_plan()
        if self.pending is not None and self.motion.running:
            old_feedback = self.goal_feedback
            self.update_stop_feedback()
            if old_feedback != self.goal_feedback:
                self.publish_map()
        was_running = self.motion.running
        self.motion.advance(dt*self.playback)
        if was_running and not self.motion.running and self.pending is None:
            if self.status == 'ground morph':
                self.status = self.motion.morphology_mode.lower()
            else:
                self.status = 'arrived'
                self.goal_feedback = 'Arrived'
                self.publish_map()
                self.get_logger().info('Reached the requested ground pose.')
        if not self.motion.running and self.future is None and self.pending is not None:
            goal, self.pending = self.pending, None
            self.prepare_goal(goal)
        self.publish_state()

    def publish_state(self):
        s = self.motion
        hdr = self.header()
        p = stamped_pose(s, hdr)
        odom = Odometry(header=hdr, child_frame_id='base_link')
        odom.pose.pose = p.pose
        odom.twist.twist.linear.x = s.vx*cos(s.yaw)+s.vy*sin(s.yaw)
        odom.twist.twist.linear.y = -s.vx*sin(s.yaw)+s.vy*cos(s.yaw)
        odom.twist.twist.linear.z = s.base_vz
        odom.twist.twist.angular.z = s.omega
        self.odom_pub.publish(odom)
        tf = TransformStamped(header=hdr, child_frame_id='base_link')
        xyz = p.pose.position
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = xyz.x, xyz.y, xyz.z
        tf.transform.rotation = p.pose.orientation
        self.broadcaster.sendTransform(tf)
        joints = JointState(header=hdr,
                            name=['joint1','joint2','joint3','joint6','joint7','joint8','joint9'],
                            position=[-s.alpha, -s.alpha, JOINT3_ANGLE, 0.0, 0.0, 0.0, 0.0])
        self.joint_pub.publish(joints)
        twist = Twist()
        twist.linear.x = 0.5*(s.left+s.right)
        twist.angular.z = (s.right-s.left)/self.config.track_width
        self.cmd_pub.publish(twist)
        self.speeds_pub.publish(Float64MultiArray(data=[s.left, s.right]))
        if s.mode not in ('GROUND', 'MORPH_GROUND'):
            self.air_pub.publish(stamped_pose(s.reference, hdr))
        self.angle_pub.publish(Float64(data=float(s.alpha)))
        self.angle_cmd_pub.publish(Float64(data=float(s.reference.alpha)))
        self.morph_mode_pub.publish(String(data=s.morphology_mode))
        self.mode_pub.publish(String(data=s.mode))
        if s.mode != self.last_mode:
            self.get_logger().info(f'{s.mode} @ z={s.z:.3f} m, alpha={degrees(s.alpha):.1f} deg')
            self.last_mode = s.mode
        if self.frame_count % 5 == 0:
            if not self.history or self._separation(self.history[-1], p) >= 0.008:
                self.history.append(p)
                self.trace_pub.publish(Path(header=hdr, poses=list(self.history)))
            label = marker(hdr, 'motion', 0, Marker.TEXT_VIEW_FACING, (1.0, 0.97, 0.86, 1.0))
            label.scale.z = 0.11
            label.pose.position = Point(x=s.x, y=s.y, z=xyz.z+0.38)
            label.text = (f'{self.status}/{s.mode}/{s.morphology_mode}\n'
                          f'z={s.z:.2f}m/alpha={degrees(s.alpha):.0f}deg')
            if self.status == 'no feasible route' and self.goal is not None:
                label.text = f'{self.goal_feedback}\nGoal ({self.goal[0]:.1f}, {self.goal[1]:.1f})'
            self.label_pub.publish(label)
        self.frame_count += 1

    @staticmethod
    def _separation(a, b):
        p, q = a.pose.position, b.pose.position
        return hypot(hypot(p.x-q.x, p.y-q.y), p.z-q.z)


def main(args=None):
    rclpy.init(args=args)
    node = Demo()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        node.cancel_plan.set()
        node.pool.shutdown(wait=False, cancel_futures=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
