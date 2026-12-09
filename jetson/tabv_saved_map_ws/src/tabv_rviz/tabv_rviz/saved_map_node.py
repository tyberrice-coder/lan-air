"""RViz start/goal selection and planning on a saved, gravity-aligned OctoMap."""
import json
from concurrent.futures import CancelledError, ThreadPoolExecutor
from itertools import groupby
from math import atan2, isfinite
from threading import Event

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Header, String
from visualization_msgs.msg import Marker, MarkerArray

from .demo_node import marker, stamped_pose, yaw_quaternion
from .model import base_world_z
from .saved_octomap import BinaryOctomap, MAX_GRID_CELLS
from .saved_plan import plan_saved_route


FRAME = 'global'


def selected_pose(pose):
    x, y = pose.position.x, pose.position.y
    q = pose.orientation
    if not all(isfinite(v) for v in (x, y, q.x, q.y, q.z, q.w)):
        raise ValueError('Pose contains a non-finite value')
    norm2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
    if abs(norm2 - 1.0) > .02:
        raise ValueError('Pose requires a unit quaternion')
    yaw = atan2(2.0*(q.w*q.z + q.x*q.y), norm2 - 2.0*(q.y*q.y + q.z*q.z))
    return x, y, yaw


def timed_path(samples, header, floor_z):
    path = Path(header=header)
    origin = Time.from_msg(header.stamp)
    for sample in samples:
        pose = stamped_pose(sample, header)
        pose.pose.position.z += floor_z
        pose.header = Header(frame_id=FRAME, stamp=(origin + Duration(seconds=sample.t)).to_msg())
        path.poses.append(pose)
    return path


class SavedMapPlanner(Node):
    def __init__(self):
        super().__init__('saved_map_planner')
        filename = self.declare_parameter('map_file', '').value
        max_cells = self.declare_parameter('max_map_cells', MAX_GRID_CELLS).value
        self.tree = BinaryOctomap.load(filename, max_cells=max_cells)
        self.horizon = self.declare_parameter('prediction_horizon', 5.).value
        if not isfinite(self.horizon) or self.horizon <= 0:
            raise ValueError('prediction_horizon must be a positive distance in metres')
        floor = self.declare_parameter('floor_z', 'pick').value
        self.grid = None if floor == 'pick' else self.tree.planning_map(float(floor))
        self.start = self.goal = None
        self.future = None
        self.cancel = Event()
        self.pool = ThreadPoolExecutor(max_workers=1)

        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.raw_pub = self.create_publisher(Path, '/planner/global_path', retained)
        self.path_pub = self.create_publisher(Path, '/planner/path', retained)
        self.stats_pub = self.create_publisher(String, '/planner/tabv_stats', retained)
        self.markers = self.create_publisher(MarkerArray, '/planner/selections', retained)
        self.create_subscription(PointStamped, '/planner/floor_point', self.pick_floor, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose',
                                 lambda msg: self.pick_pose('start', msg.header, msg.pose.pose), 10)
        self.create_subscription(PoseStamped, '/goal_pose',
                                 lambda msg: self.pick_pose('goal', msg.header, msg.pose), 10)
        self.create_timer(.1, self.collect)
        self.refresh()

    def header(self):
        return Header(frame_id=FRAME, stamp=self.get_clock().now().to_msg())

    def report(self, status, **details):
        data = dict(status=status, frame_id=FRAME, start=self.start, goal=self.goal,
                    floor_z=None if self.grid is None else self.grid.floor_z, **details)
        self.stats_pub.publish(String(data=json.dumps(data)))
        self.get_logger().info(f"{status}: {details.get('reason', details.get('modes', ''))}")

    def correct_frame(self, header):
        if header.frame_id == FRAME:
            return True
        self.get_logger().warning(f'Ignored input in frame "{header.frame_id}". Set RViz Fixed Frame to global.')
        return False

    def pick_floor(self, msg):
        if not self.correct_frame(msg.header):
            return
        try:
            floor_z = self.tree.floor_surface(msg.point.x, msg.point.y, msg.point.z)
            if self.grid is not None and abs(floor_z - self.grid.floor_z) < 1e-6:
                return
            grid = self.tree.planning_map(floor_z)
        except ValueError as error:
            self.get_logger().warning(f'Floor selection rejected: {error}')
            return
        self.grid = grid
        self.start = self.goal = None
        self.refresh()

    def pick_pose(self, role, header, pose):
        if not self.correct_frame(header):
            return
        if self.grid is None:
            self.get_logger().warning('Select the observed floor with Publish Point first.')
            return
        try:
            value = selected_pose(pose)
        except ValueError as error:
            self.get_logger().warning(f'Invalid {role}: {error}')
            return
        if role == 'start':
            self.start = value
        else:
            self.goal = value
        self.refresh()

    def refresh(self):
        # A replacement click invalidates even a completed result not yet published.
        self.cancel.set()
        if self.future is not None:
            self.future.cancel()
        self.future = None
        header = self.header()
        self.raw_pub.publish(Path(header=header))
        self.path_pub.publish(Path(header=header))
        self.draw_selection(header)
        if self.grid is None:
            self.report('waiting for floor', reason='Publish Point on the observed flat floor')
        elif self.start is None:
            self.report('waiting for start', reason='2D Pose Estimate on supported ground')
        elif self.goal is None:
            self.report('waiting for goal', reason='2D Goal Pose on supported ground')
        else:
            self.report('planning')
            self.cancel = Event()
            self.future = self.pool.submit(plan_saved_route, self.grid, self.start, self.goal,
                                           self.horizon, self.cancel.is_set)

    def draw_selection(self, header, route=()):
        items = [Marker(header=header, action=Marker.DELETEALL)]
        for role, pose, color in (('start', self.start, (.2, .9, .4, 1.)),
                                  ('goal', self.goal, (1., .55, .15, 1.))):
            if pose is None:
                continue
            arrow = marker(header, role, 0, Marker.ARROW, color)
            arrow.pose.position.x, arrow.pose.position.y = pose[:2]
            arrow.pose.position.z = float(self.grid.floor_z + .04)
            yaw_quaternion(arrow.pose.orientation, pose[2])
            arrow.scale.x, arrow.scale.y, arrow.scale.z = .32, .07, .06
            items.append(arrow)
        for index, (mode, group) in enumerate(groupby(route, key=lambda p: p.mode)):
            p = next(group)
            label = marker(header, 'phases', index, Marker.TEXT_VIEW_FACING, (.95, .95, .72, 1.))
            label.text = mode
            label.scale.z = .09
            label.pose.position.x, label.pose.position.y = float(p.x), float(p.y)
            label.pose.position.z = float(self.grid.floor_z + base_world_z(p) + .12)
            items.append(label)
        self.markers.publish(MarkerArray(markers=items))

    def collect(self):
        if self.future is None or not self.future.done():
            return
        future, self.future = self.future, None
        try:
            route, raw, diagnostics = future.result()
        except CancelledError:
            return
        except ValueError as error:
            self.report('no route', reason=str(error))
            return
        except Exception as error:
            self.report('planner error', reason=f'{type(error).__name__}: {error}')
            return
        header = self.header()
        self.raw_pub.publish(timed_path(raw, header, self.grid.floor_z))
        self.path_pub.publish(timed_path(route, header, self.grid.floor_z))
        self.draw_selection(header, route)
        phases = []
        for mode, group in groupby(enumerate(route), key=lambda pair: pair[1].mode):
            entries = list(group)
            i, first = entries[0]
            j, last = entries[-1]
            phases.append(dict(mode=mode, first=i, last=j, t_first=first.t, t_last=last.t,
                               alpha_first=first.alpha, alpha_last=last.alpha))
        self.report('ready', samples=len(route), duration_s=route[-1].t,
                    segments=diagnostics['segments'], expanded=diagnostics['expanded'],
                    modes=[phase['mode'] for phase in phases], phases=phases)

    def destroy_node(self):
        self.cancel.set()
        self.pool.shutdown(wait=True, cancel_futures=True)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SavedMapPlanner()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
