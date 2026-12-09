"""Goal-directed TABV prediction and trajectory replacement in the RViz simulator."""
import json
from concurrent.futures import CancelledError
from dataclasses import replace
from math import dist, hypot, isfinite
from threading import Event
from time import monotonic

import rclpy
from nav_msgs.msg import Path
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String

from .camera_demo import CameraDemo
from .demo_node import Demo, stamped_pose
from .execution import wrap
from .model import FOLDED, collision_free
from .prediction_search import horizon_plan


def at_goal(p, goal):
    return (p.mode == 'GROUND' and abs(p.alpha - FOLDED) < .01 and p.z < .005
            and hypot(p.x-goal[0], p.y-goal[1]) < .02 and abs(wrap(p.yaw-goal[2])) < .012)


def restartable(p):
    return ((p.mode == 'GROUND' and abs(p.alpha-FOLDED) < .01 and p.z < .002)
            or (p.mode == 'AIR' and abs(p.alpha) < .01))


def prefix_anchor(path, index, clock, horizon):
    """Splice at a low-speed knot ahead, retaining the moving prefix while computing."""
    origin = path[0]
    for k in range(max(1, index+1), len(path)-1):
        a, p, b = path[k-1:k+2]
        if (p.t < clock+.7 or not restartable(p) or a.mode != p.mode or b.mode != p.mode
                or dist((p.x,p.y,p.z),(origin.x,origin.y,origin.z)) < horizon*.45):
            continue
        for u,v in ((a,p),(p,b)):
            dt = v.t-u.t
            if (dist((u.x,u.y,u.z),(v.x,v.y,v.z)) > .045*dt
                    or abs(wrap(v.yaw-u.yaw)) > .15*dt):
                break
        else:
            return k
    return len(path)-1


class PredictiveDemo(CameraDemo):
    def init_camera_navigation(self):
        self.init_depth_mapper()
        self.config = replace(self.config, forward_only=True, face_motion=True)
        self.motion.cfg = self.config
        self.horizon = self.declare_parameter('prediction_horizon', 5.).value
        self.period = self.declare_parameter('replan_period', 1.).value
        if not all(isfinite(v) and v > 0 for v in (self.horizon, self.period)):
            raise ValueError('Prediction horizon and replanning period must be positive')
        self.world = self.observed.prediction_world()
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.raw_pub = self.create_publisher(Path, '/planner/global_path', qos)
        self.next_check = self.travel_time = 0.
        self.anchor = None
        self.prepared = None
        self.failed_map = None
        self.jobs = self.replacements = self.obstacle_stops = 0
        self.ending_at_goal = False
        self.braking = False
        self.active_goal = False

    def report(self, status):
        self.status = self.goal_feedback = status
        self.stats.update(navigation='tabv_prediction', status=status, goal=self.goal, frames=self.frames,
                          horizon_m=self.horizon, predictions=self.segments, searches=self.jobs,
                          splices=self.replacements, collision_replans=self.obstacle_stops,
                          observed_obstacles=self.obstacle_count)
        self.stats_pub.publish(String(data=json.dumps(self.stats)))
        self.publish_map()

    def clear_paths(self):
        empty = Path(header=self.header())
        self.raw_pub.publish(empty)
        self.path_pub.publish(empty)

    def timed_path(self, samples):
        hdr = self.header()
        t0 = Time.from_msg(hdr.stamp)
        poses = []
        for s in samples:
            pose = stamped_pose(s, hdr)
            # PoseStamped shares its header object when assigned by rclpy.
            pose.header = type(hdr)(frame_id=hdr.frame_id,
                                    stamp=(t0+Duration(seconds=s.t-samples[0].t)).to_msg())
            poses.append(pose)
        return Path(header=hdr, poses=poses)

    def discard_prediction(self):
        self.cancel_plan.set()
        if self.future is not None:
            self.future.cancel()
        self.prepared = self.anchor = None
        self.failed_map = None

    def start_plan(self, goal):
        self.discard_prediction()
        self.goal, self.pending, self.active_goal = goal, None, True
        self.jobs = self.replacements = self.obstacle_stops = self.segments = 0
        self.next_check = self.travel_time
        self.ending_at_goal = False
        self.stats = {}
        self.clear_paths()
        self.report('planning' if self.frames else 'waiting for first camera frame')

    def on_goal(self, msg):
        # Use the same RViz pose validation and braking mechanics as the known-map demo.
        Demo.on_goal(self, msg)
        if self.pending is not None:
            self.discard_prediction()
            self.active_goal = False
            self.raw_pub.publish(Path(header=self.header()))

    def on_ground_open(self, request, response):
        if self.active_goal:
            response.success, response.message = False, 'A navigation goal is active'
            return response
        return Demo.on_ground_open(self, request, response)

    def request_prediction(self, pose, anchor=None):
        self.anchor = anchor
        self.cancel_plan = Event()
        self.job_stats = {}
        self.job_map = self.obstacle_count
        self.future = self.pool.submit(horizon_plan, self.world, replace(pose,t=0.), self.goal,
                                       self.config, self.horizon, self.job_stats, self.cancel_plan.is_set)
        self.jobs += 1
        self.next_check = self.travel_time + self.period

    def collect(self):
        if self.future is None or not self.future.done():
            return
        future, self.future = self.future, None
        if self.cancel_plan.is_set():
            return
        try:
            route, raw = future.result()
        except (CancelledError, ValueError) as error:
            self.failed_map = self.job_map
            self.anchor = None
            self.stats['reason'] = str(error)
            if not self.motion.running:
                self.report('no feasible prediction')
            return
        if self.job_map != self.obstacle_count and not all(collision_free(self.world,p,self.config) for p in route):
            self.anchor = None
            self.next_check = self.travel_time
            return
        self.prepared = route, raw, self.job_stats

    def activate(self):
        route, raw, diagnostics = self.prepared
        self.prepared = None
        splice = self.anchor is not None
        self.anchor = None
        try:
            self.motion.follow(route)
        except ValueError as error:
            self.stats['reason'] = str(error)
            if self.motion.running:
                self.stop_for_observation()
            return
        self.failed_map = None
        self.segments += 1
        self.replacements += int(splice)
        self.stats = diagnostics
        self.ending_at_goal = at_goal(route[-1], self.goal)
        self.next_check = self.travel_time + self.period
        self.raw_pub.publish(self.timed_path(raw))
        self.path_pub.publish(self.timed_path(route))
        self.report('tracking prediction')

    def stop_for_observation(self):
        self.discard_prediction()
        self.ending_at_goal = False
        self.obstacle_stops += 1
        if self.motion.stop_for_new_goal(self.world) or self.finish_handoff():
            self.braking = self.motion.running
        else:
            self.hold()
        self.clear_paths()
        self.report('replanning around observed obstacle')

    def finish_handoff(self):
        """If a later part of a flight is blocked, finish the clear in-place handoff."""
        m = self.motion
        if m.mode not in ('MORPH_AIR', 'TAKEOFF', 'LANDING') or not m.running:
            return False
        path = [self.pose()]
        for p in m.path[m.index+1:]:
            if hypot(p.x-m.x, p.y-m.y) > .012 or not collision_free(self.world,p,self.config):
                return False
            if p.t <= m.clock+1e-8:
                continue
            path.append(replace(p,t=p.t-m.clock))
            if abs(p.alpha) < 1e-6 or (p.z < .001 and abs(p.alpha-FOLDED) < .001):
                mode = 'AIR' if abs(p.alpha) < 1e-6 else 'GROUND'
                path.append(replace(path[-1],mode=mode,t=path[-1].t+self.config.sample_dt))
                m.follow(path)
                return True
        return False

    def hold(self):
        m = self.motion
        m.running = m.stopping = False
        m.left = m.right = m.vx = m.vy = m.vz = m.omega = m.base_vz = m.alpha_rate = 0.
        m.reference = self.pose()

    def tick(self):
        now = self.get_clock().now().nanoseconds
        dt = min(.15,max(0., (now-self.previous_ns)*1e-9))*self.playback
        self.previous_ns = now
        self.travel_time += dt
        self.observe()
        m = self.motion
        if self.route_recheck:
            self.route_recheck = False
            self.world = self.observed.prediction_world()
            if self.prepared and not all(collision_free(self.world,p,self.config) for p in self.prepared[0]):
                self.prepared = self.anchor = None
            if self.active_goal and m.running and not self.braking:
                if not all(collision_free(self.world,p,self.config) for p in m.path[m.index+1:]):
                    self.stop_for_observation()
        self.collect()
        if self.pending is not None and m.running:
            self.update_stop_feedback()
        if self.prepared and self.anchor is None and not m.running:
            self.activate()
        if m.running:
            remaining = dt
            if self.prepared and self.anchor is not None:
                until_anchor = m.path[self.anchor].t - m.clock
                if until_anchor <= dt:
                    if until_anchor >= -1e-7 and m.advance_checked(max(0.,until_anchor),self.world):
                        remaining -= max(0.,until_anchor)
                        self.activate()
                    elif self.anchor == len(m.path)-1 and until_anchor < 0.:
                        self.activate()
                    else:
                        self.prepared = self.anchor = None
            if m.running and not m.advance_checked(remaining, self.world):
                self.stop_for_observation()
        if not m.running and self.prepared:
            if self.anchor is not None and self.anchor != len(m.path)-1:
                self.prepared = self.anchor = None
            else:
                self.activate()
        if not m.running:
            self.braking = False
            if self.pending is not None and self.future is None:
                goal, self.pending = self.pending, None
                if m.mode == 'GROUND':
                    self.prepare_goal(goal)
                else:
                    self.start_plan(goal)
            if self.active_goal and self.ending_at_goal and at_goal(self.pose(),self.goal):
                self.active_goal = False
                self.report('arrived')
        if self.active_goal and self.future is None and not self.prepared and self.frames:
            fresh = monotonic()-self.last_image_wall < 1.5
            if not m.running and self.failed_map != self.obstacle_count and fresh:
                if restartable(self.pose()):
                    self.request_prediction(self.pose())
                elif self.status != 'holding at transition':
                    self.report('holding at transition')
            elif (m.running and fresh and not self.braking and not self.ending_at_goal
                  and self.travel_time >= self.next_check and self.failed_map != self.obstacle_count):
                # Predict the continuation while this spline is still being tracked.
                k = prefix_anchor(m.path, m.index, m.clock, self.horizon)
                if restartable(m.path[k]):
                    self.request_prediction(m.path[k],k)
        self.publish_state()


def main(args=None):
    rclpy.init(args=args)
    node = PredictiveDemo()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.cancel_plan.set()
        node.pool.shutdown(wait=False, cancel_futures=True)
        node.destroy_node()
        rclpy.try_shutdown()
