"""Humble integration smoke. Run from a sourced build on an unused ROS_DOMAIN_ID.

The 0.1 m flat-room fixture was written with OctoMap 1.9.7 OcTree::writeBinary.
Cells in [-3.2, 3.2)^3 were set occupied below z=0 and free above it. The
rest of space is unobserved. This exercises pruned leaves in all eight octants.
"""
import json
import math
import os
import signal
import subprocess
from pathlib import Path as FilePath
from time import monotonic

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray


def check(process):
    node = rclpy.create_node('saved_map_smoke')
    retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    last = {}
    for topic, message in (('path', Path), ('global_path', Path), ('selections', MarkerArray)):
        node.create_subscription(message, '/planner/' + topic,
                                 lambda msg, name=topic: last.update({name: msg}), retained)
    node.create_subscription(String, '/planner/tabv_stats',
                             lambda msg: last.update(stats=json.loads(msg.data)), retained)
    floor = node.create_publisher(PointStamped, '/planner/floor_point', 10)
    start = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    goal = node.create_publisher(PoseStamped, '/goal_pose', 10)

    def wait(predicate, description):
        deadline = monotonic() + 60.
        while monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError(f'Launch exited ({process.returncode}) waiting for {description}')
            rclpy.spin_once(node, timeout_sec=.1)
            if predicate():
                return
        raise AssertionError(f'Timed out waiting for {description}: {last.get("stats")}')

    def status(value):
        return last.get('stats', {}).get('status') == value

    try:
        wait(lambda: status('waiting for floor') and
             all(pub.get_subscription_count() for pub in (floor, start, goal)), 'discovery')
        pick = PointStamped()
        pick.header.frame_id = 'global'
        pick.point.x, pick.point.y, pick.point.z = .35, .35, -.04
        floor.publish(pick)
        wait(lambda: status('waiting for start'), 'floor selection')
        assert abs(last['stats']['floor_z']) < 1e-6

        initial = PoseWithCovarianceStamped()
        initial.header.frame_id = 'global'
        initial.pose.pose.position.x = -.8
        initial.pose.pose.orientation.w = 1.
        start.publish(initial)
        wait(lambda: status('waiting for goal'), 'start')
        target = PoseStamped()
        target.header.frame_id = 'global'
        target.pose.position.x = .8
        target.pose.orientation.w = 1.
        goal.publish(target)
        wait(lambda: status('ready') and all(last.get(k) and last[k].poses
             for k in ('path', 'global_path')) and 'selections' in last and any(
             marker.ns == 'phases' for marker in last['selections'].markers), 'complete route')
        for name in ('path', 'global_path'):
            path = last[name]
            assert path.header.frame_id == 'global'
            first, final = (path.poses[i].pose.position for i in (0, -1))
            assert math.hypot(first.x + .8, first.y) < .05
            assert math.hypot(final.x - .8, final.y) < .05
            assert all(math.isfinite(p.pose.position.z) for p in path.poses)
        phases = [marker.text for marker in last['selections'].markers if marker.ns == 'phases']
        assert phases == last['stats']['modes'] and phases
        assert len(last['path'].poses) == last['stats']['samples']
        print(f"Ready: {len(last['path'].poses)} samples, {phases}", flush=True)

        target.pose.position.x = 5.
        goal.publish(target)
        wait(lambda: status('no route') and not last['path'].poses and
             not last['global_path'].poses, 'unknown goal rejection and path clearing')
        print(f"Unknown goal rejected: {last['stats']['reason']}", flush=True)
    finally:
        node.destroy_node()


def main():
    fixture = FilePath(__file__).resolve().parents[1] / 'test/data/liboctomap_flat_room.bt'
    command = ['ros2', 'launch', 'tabv_rviz', 'saved_map.launch.py',
               f'map_file:={fixture}', 'rviz:=false']
    # Dedicated test ROS domain keeps synthetic selections away from other sessions.
    if 'ROS_DOMAIN_ID' not in os.environ:
        raise SystemExit('Set ROS_DOMAIN_ID to an unused domain before starting the smoke test')
    rclpy.init()
    process = subprocess.Popen(command, start_new_session=True)
    try:
        check(process)
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
