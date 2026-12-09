"""Ideal forward-facing depth camera on the kinematic RViz robot."""

import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import MarkerArray

from .depth_geometry import camera_pose, camera_rays, mount_quaternion, render_depth
from .model import load_world


class SimDepth(Node):
    def __init__(self):
        super().__init__('sim_depth')
        scene = self.declare_parameter('scene', 'tabv').value
        map_file = self.declare_parameter('map_file', '').value
        self.world = load_world(scene, map_file)[0]
        self.width, self.height = 80, 48
        self.fx = self.fy = self.width / (2 * math.tan(math.radians(75 / 2)))
        self.rays = camera_rays(self.width, self.height, self.fx, self.fy)
        self.mount = np.array(self.declare_parameter('mount_xyz', [0.10, 0.0, 0.08]).value)
        self.pitch_down = self.declare_parameter('pitch_down_deg', 0.).value
        self.frame = 'sim_camera_optical'
        self.depth = self.create_publisher(Image, '/camera/depth/image_rect_raw', 2)
        self.info = self.create_publisher(CameraInfo, '/camera/depth/camera_info', 2)
        self.points = self.create_publisher(PointCloud2, '/perception/points', 2)
        self.odom = None
        self.subscription = self.create_subscription(Odometry, '/tabv/odom', self.on_odom, 10)
        self.static_tf = StaticTransformBroadcaster(self)
        mount = TransformStamped()
        mount.header.frame_id, mount.child_frame_id = 'base_link', self.frame
        mount.header.stamp = self.get_clock().now().to_msg()
        mount.transform.translation.x, mount.transform.translation.y, mount.transform.translation.z = map(float, self.mount)
        rot = mount.transform.rotation
        rot.x, rot.y, rot.z, rot.w = map(float, mount_quaternion(self.pitch_down))
        show_scene = self.declare_parameter('publish_scene', False).value
        if show_scene:
            from .demo_node import box_markers, publish_forest_cloud
            retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            hdr = Header(stamp=self.get_clock().now().to_msg(), frame_id='map')
            self.scene_pub = self.create_publisher(MarkerArray, '/simulation/obstacles', retained)
            self.scene_pub.publish(MarkerArray(markers=box_markers(self.world, hdr)))
            if self.world.voxels is not None:
                self.cloud_pub = self.create_publisher(PointCloud2, '/map_generator/global_cloud', retained)
                publish_forest_cloud(self.world.voxels, hdr, self.cloud_pub, self.static_tf, [mount])
        if not show_scene or self.world.voxels is None:
            self.static_tf.sendTransform(mount)
        self.timer = self.create_timer(0.2, self.publish_observation)

    def on_odom(self, msg):
        self.odom = msg

    def publish_observation(self):
        if self.odom is None:
            return
        pose = self.odom.pose.pose
        q = pose.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        origin, rotation = camera_pose((pose.position.x, pose.position.y, pose.position.z),
                                       yaw, self.mount, self.pitch_down)
        if self.world.voxels is None:
            depth = render_depth(self.rays, origin, rotation, self.world.obstacles, 0.10, 6.0,
                                 distinguish_misses=True)
        else:
            depth = self.world.voxels.render_depth(self.rays, origin, rotation, 0.10, 6.0,
                                                   distinguish_misses=True)
        header = Header(stamp=self.odom.header.stamp, frame_id=self.frame)
        image = Image(header=header, height=self.height, width=self.width, encoding='32FC1',
                      is_bigendian=0, step=self.width*4, data=depth.tobytes())
        info = CameraInfo(header=header, height=self.height, width=self.width)
        cx, cy = (self.width-1)/2, (self.height-1)/2
        info.distortion_model = 'plumb_bob'
        info.d = [0.] * 5
        info.k = [self.fx, 0., cx, 0., self.fy, cy, 0., 0., 1.]
        info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
        info.p = [self.fx, 0., cx, 0., 0., self.fy, cy, 0., 0., 0., 1., 0.]
        xyz = (self.rays * np.where(np.isfinite(depth), depth, np.nan)[..., None]).astype('<f4')
        cloud = PointCloud2(header=header, height=self.height, width=self.width,
                            fields=[PointField(name=n, offset=4*i, datatype=PointField.FLOAT32, count=1)
                                    for i, n in enumerate(('x', 'y', 'z'))],
                            is_bigendian=False, point_step=12, row_step=12*self.width,
                            is_dense=False, data=xyz.tobytes())
        self.depth.publish(image)
        self.info.publish(info)
        self.points.publish(cloud)


def main(args=None):
    rclpy.init(args=args)
    node = SimDepth()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        # Humble may invalidate the publisher while a timer callback is finishing.
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
