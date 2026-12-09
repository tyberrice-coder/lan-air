"""Rolling-horizon RViz navigation driven by timestamped forward depth observations."""
import json
from collections import OrderedDict
from concurrent.futures import CancelledError
from math import atan2, isfinite
from threading import Event
from time import monotonic

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

from .camera_map import CameraMap
from .demo_node import Demo, stamped_pose
from .local_planner import LocalPlanner
from .model import FOLDED, GROUND_BASE_Z, Sample, base_world_z, collision_free


def rotation_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def stamp(msg):
    return msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec


class CameraDemo(Demo):
    camera_navigation = True

    def init_camera_navigation(self):
        self.init_depth_mapper()
        self.world = self.observed.snapshot().world()
        self.planner = LocalPlanner(self.config)
        self.after_stamp = -1
        self.retry_after = 0.
        self.blocked_version = None

    def init_depth_mapper(self):
        resolution = self.declare_parameter('local_resolution', .10).value
        self.observed = CameraMap(self.world.bounds, resolution=resolution)
        p = self.pose()
        self.observed.seed_body(p.x, p.y, base_world_z(p), p.yaw, p.alpha)
        self.tf_buffer = Buffer()
        self.listener = TransformListener(self.tf_buffer, self)
        self.images, self.calibrations = OrderedDict(), OrderedDict()
        self.create_subscription(Image, '/camera/depth/image_rect_raw',
                                 lambda msg: self.cache(self.images, msg), 3)
        self.create_subscription(CameraInfo, '/camera/depth/camera_info',
                                 lambda msg: self.cache(self.calibrations, msg), 3)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.obstacle_pub = self.create_publisher(PointCloud2, '/local_map/occupied_points', qos)
        self.observed_pub = self.create_publisher(OccupancyGrid, '/local_map/ground_observations', qos)
        self.axis_pub = self.create_publisher(Marker, '/camera/view_axis', qos)
        self.frames = self.decisions = self.segments = 0
        self.last_image_stamp = -1
        self.last_image_wall = self.last_map_pub = 0.
        self.active_goal = False
        self.obstacle_count = 0
        self.route_recheck = False

    @staticmethod
    def cache(cache, msg):
        cache[stamp(msg)] = msg
        while len(cache) > 6:
            cache.popitem(last=False)

    def pose(self):
        m = self.motion
        return Sample(m.x, m.y, m.z, m.yaw, m.alpha, m.mode, 0.)

    def observe(self):
        common = self.images.keys() & self.calibrations.keys()
        for key in sorted(common, reverse=True):
            if key <= self.last_image_stamp:
                return
            image, info = self.images[key], self.calibrations[key]
            if (image.encoding != '32FC1' or image.header.frame_id != info.header.frame_id
                    or (image.width,image.height) != (info.width,info.height)):
                continue
            try:
                transform = self.tf_buffer.lookup_transform(
                    'map', image.header.frame_id, Time.from_msg(image.header.stamp)).transform
            except TransformException:
                continue
            pos = transform.translation
            pixels = np.ndarray((image.height, image.width), dtype='>f4' if image.is_bigendian else '<f4',
                                buffer=image.data, strides=(image.step,4))
            if not np.any(((pixels >= .10) & (pixels <= 6.)) | np.isposinf(pixels)):
                continue
            self.observed.update(pixels, info.k, np.array([pos.x,pos.y,pos.z]),
                                 rotation_matrix(transform.rotation))
            if not self.frames:
                arrow = Marker(ns='camera_view', id=0, type=Marker.ARROW, action=Marker.ADD,
                               frame_locked=True)
                arrow.header.frame_id = image.header.frame_id
                arrow.pose.orientation.w = 1.
                arrow.points = [Point(), Point(z=.48)]
                arrow.scale.x, arrow.scale.y, arrow.scale.z = .025, .07, .10
                arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = .30, 1., .38, 1.
                self.axis_pub.publish(arrow)
            self.frames += 1
            self.last_image_stamp, self.last_image_wall = key, monotonic()
            occupied = np.count_nonzero(self.observed.grid == 1)
            if occupied != self.obstacle_count:
                self.obstacle_count = int(occupied)
                self.route_recheck = True
            if self.last_image_wall - self.last_map_pub >= .45:
                self.publish_observations()
                self.last_map_pub = self.last_image_wall
            return

    def publish_observations(self):
        grid = self.observed.grid
        res = self.observed.resolution
        origin = np.asarray(self.observed.origin)
        hits = self.observed.occupied_xyz().astype('<f4')
        hdr = self.header()
        cloud = PointCloud2(header=hdr, height=1, width=len(hits), point_step=12,
                            row_step=12*len(hits), is_dense=True, is_bigendian=False,
                            fields=[PointField(name=k, offset=i*4, datatype=PointField.FLOAT32, count=1)
                                    for i,k in enumerate(('x','y','z'))], data=hits.tobytes())
        self.obstacle_pub.publish(cloud)
        # Display a horizontal slice at the folded robot's height.
        plane = grid[:,:,int((GROUND_BASE_Z-origin[2])/res)]
        msg = OccupancyGrid(header=hdr)
        msg.info.resolution = float(res)
        msg.info.width, msg.info.height = plane.shape
        msg.info.origin.position.x, msg.info.origin.position.y = float(origin[0]), float(origin[1])
        msg.info.origin.position.z = -.016
        msg.info.origin.orientation.w = 1.
        msg.data = np.where(plane.T > 0, 100, plane.T).astype(np.int8).ravel().tolist()
        self.observed_pub.publish(msg)

    def start_plan(self, goal):
        self.goal, self.active_goal = goal, True
        self.planner = LocalPlanner(self.config)
        self.decisions = self.segments = 0
        self.after_stamp, self.retry_after = self.get_clock().now().nanoseconds, 0.
        self.blocked_version = None
        self.stats = {}
        self.status = self.goal_feedback = 'Waiting for forward depth'
        self.publish_map()

    def on_ground_open(self, request, response):
        if self.active_goal:
            response.success, response.message = False, 'A local navigation goal is active'
            return response
        self.world = self.observed.snapshot().world()
        return super().on_ground_open(request, response)

    def on_goal(self, msg):
        if msg.header.frame_id != 'map':
            return
        p, q = msg.pose.position, msg.pose.orientation
        goal = (p.x, p.y, atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
        if not all(isfinite(v) for v in goal):
            return
        if self.active_goal and (self.motion.z > .001 or self.motion.mode not in ('GROUND','MORPH_GROUND')):
            self.pending = goal
            self.goal_feedback = 'New goal queued for landing'
            self.publish_map()
            return
        self.cancel_plan.set()
        if self.motion.running and self.motion.mode == 'GROUND':
            self.motion.stop_for_new_goal(self.world)
        self.path_pub.publish(Path(header=self.header()))
        self.start_plan(goal)

    def publish_decision(self, subgoal=None):
        self.stats.update(navigation='camera_local', source='/camera/depth/image_rect_raw',
                          frames=self.frames, decisions=self.decisions, segments=self.segments,
                          occupied_voxels=self.obstacle_count, subgoal=subgoal, goal=self.goal,
                          observed_free_voxels=int(np.count_nonzero(self.observed.grid == 0)),
                          status=self.status)
        self.stats_pub.publish(String(data=json.dumps(self.stats)))
        self.publish_map()

    def poll_local(self):
        if self.future is None or not self.future.done():
            return
        if not self.cancel_plan.is_set() and monotonic()-self.last_image_wall > .8:
            return
        future, self.future = self.future, None
        if self.cancel_plan.is_set():
            return
        try:
            step = future.result()
        except CancelledError:
            return
        except ValueError as error:
            self.status = self.goal_feedback = 'Local segment unavailable'
            self.stats['reason'] = str(error)
            self.blocked_version = self.planning_version
            self.publish_decision()
            return
        self.decisions += 1
        self.status = self.goal_feedback = step.status
        if step.reached:
            self.active_goal = False
            self.status = self.goal_feedback = 'arrived'
        elif step.path:
            # Sensor callbacks continue while the worker searches on its snapshot.
            self.world = self.observed.snapshot().world()
            if all(collision_free(self.world, p, self.config) for p in step.path):
                self.motion.follow(step.path)
                self.segments += 1
                hdr = self.header()
                self.path_pub.publish(Path(header=hdr, poses=[stamped_pose(p, hdr) for p in step.path]))
            else:
                self.status = self.goal_feedback = 'Rechecking newly observed obstacle'
        elif step.status in ('no observed route', 'goal outside planning bounds'):
            self.blocked_version = self.planning_version
            self.path_pub.publish(Path(header=self.header()))
        if not self.motion.running:
            self.after_stamp = self.last_image_stamp
            self.retry_after = monotonic()+.35
        self.publish_decision(step.subgoal)

    def tick(self):
        now = self.get_clock().now().nanoseconds
        dt = min(.15, max(0., (now-self.previous_ns)*1e-9))
        self.previous_ns = now
        self.observe()
        self.poll_local()
        if self.motion.running and self.route_recheck:
            self.world = self.observed.snapshot().world()
            tail = self.motion.path[self.motion.index+1:]
            if not all(collision_free(self.world, p, self.config) for p in tail):
                if not self.motion.stop_for_new_goal(self.world):
                    self.motion.running = False
                    self.motion.left = self.motion.right = 0.
                    self.motion.vx = self.motion.vy = self.motion.vz = self.motion.omega = 0.
                self.status = self.goal_feedback = 'Stopping for new observation'
                self.publish_decision()
        self.route_recheck = False
        running = self.motion.running
        # Each committed segment already has a checked, stationary endpoint.
        # Finish that segment if images pause; gate the next on a fresh frame.
        if running and not self.motion.advance_checked(dt*self.playback, self.world):
            self.stats['tracking_guard_stops'] = self.stats.get('tracking_guard_stops', 0) + 1
            self.status = self.goal_feedback = 'Stopped at last checked pose'
            self.path_pub.publish(Path(header=self.header()))
            self.publish_decision()
        if running:
            p = self.pose()
            self.observed.seed_body(p.x, p.y, base_world_z(p), p.yaw, p.alpha)
        if running and not self.motion.running:
            # A stationary view from the new pose must be fused before advancing.
            self.after_stamp = now
        if self.pending is not None and not self.motion.running and self.motion.mode == 'GROUND':
            next_goal, self.pending = self.pending, None
            self.start_plan(next_goal)
        if (self.active_goal and not self.motion.running and self.future is None and self.frames
                and self.last_image_stamp > self.after_stamp and monotonic() >= self.retry_after
                and self.blocked_version != self.observed.version
                and monotonic()-self.last_image_wall <= .8):
            snapshot = self.observed.snapshot()
            self.planning_version = snapshot.version
            self.world = snapshot.world()
            if self.motion.mode == 'GROUND' and abs(self.motion.alpha-FOLDED) > 1e-7:
                try:
                    self.motion.morph_on_ground(self.world, False)
                    self.status = self.goal_feedback = 'Folding before ground travel'
                except ValueError as error:
                    self.blocked_version = snapshot.version
                    self.status = self.goal_feedback = str(error)
                self.publish_decision()
            else:
                self.cancel_plan = Event()
                self.future = self.pool.submit(self.planner.step, snapshot, self.pose(), self.goal,
                                               self.cancel_plan.is_set)
        self.publish_state()


def main(args=None):
    rclpy.init(args=args)
    node = CameraDemo()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.cancel_plan.set()
        node.pool.shutdown(wait=False, cancel_futures=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
