"""Send a stamped target in a saved map or the fixed local start frame."""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('operation', choices=['align', 'goal', 'target', 'origin', 'start', 'stop', 'status'])
    parser.add_argument('pose', nargs='*', type=float)
    args = parser.parse_args()
    position = args.operation in ('align', 'goal', 'target')
    if len(args.pose) != (3 if position else 0) or not all(map(math.isfinite, args.pose)):
        parser.error('align/goal/target X_m Y_m YAW_deg    |    origin    |    start    |    stop')
    rclpy.init(args=[])
    node = rclpy.create_node('land_air_operator')
    try:
        if args.operation == 'status':
            reports = []
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(String, '/land_air/status', reports.append, qos)
            end = time.monotonic() + 4.
            while not reports:
                if time.monotonic() >= end:
                    raise SystemExit('No ground node status received')
                rclpy.spin_once(node, timeout_sec=.1)
            print(reports[-1].data)
        elif position:
            topic = {'align': '/land_air/align', 'goal': '/goal_pose',
                     'target': '/land_air/target'}[args.operation]
            pub = node.create_publisher(PoseStamped, topic, 1)
            end = time.monotonic() + 4.
            while not pub.get_subscription_count():
                if time.monotonic() >= end:
                    raise SystemExit('No subscriber on ' + topic)
                rclpy.spin_once(node, timeout_sec=.05)
            x, y, degrees = args.pose
            msg = PoseStamped()
            msg.header.frame_id = 'land_air_start' if args.operation == 'target' else 'map'
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.pose.position.x, msg.pose.position.y = x, y
            msg.pose.orientation.z = math.sin(math.radians(degrees) / 2)
            msg.pose.orientation.w = math.cos(math.radians(degrees) / 2)
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=.30)
            print('Request sent. Check ground node state before starting.')
        else:
            srv = node.create_client(Trigger, '/land_air/' + args.operation)
            if not srv.wait_for_service(timeout_sec=3):
                raise SystemExit('No ground service discovered')
            result = srv.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, result, timeout_sec=3)
            if not result.done():
                raise SystemExit('No acknowledgement. Check the vehicle and local stop.')
            reply = result.result()
            print(reply.message)
            if not reply.success:
                raise SystemExit(1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
