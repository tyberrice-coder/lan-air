"""Exercise actual ROS subscriptions, service gating and synthetic D435i samples.
Run only in the isolated test domain selected by land.sh check.
"""
from pathlib import Path
from dataclasses import replace
import time
import os

import numpy as np
import pytest
import rclpy
from scipy.spatial.transform import Rotation
from nav_msgs.msg import Path as Route
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped, TransformStamped, Vector3Stamped
from sensor_msgs.msg import Image, Imu, CameraInfo
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster

from land_air_ground.node import GroundNode, stamped_pose
from land_air_ground.ground_map import GroundMap
from land_air_ground.control import IMU_R_LINK, Config


def test_drive_preflight_before_open(monkeypatch):
    from land_air_ground.camera_ground import CameraGround
    from land_air_ground.ground_usb import GroundOutput

    def forbidden(*args):
        pytest.fail('unverified drive tried to open USB')

    monkeypatch.setattr(GroundOutput, 'open', staticmethod(forbidden))
    cfg = Config.load(Path(__file__).parent.parent / 'config/ground.yaml')
    cfg = replace(cfg, calibrated=True, left_counts_per_mps=1000., right_counts_per_mps=1000.,
                  max_track_mps=.12)
    for invalid in (-1., True, float('inf'), float('nan')):
        with pytest.raises(ValueError):
            replace(cfg, left_counts_per_mps=invalid)
    for change in ({'calibrated': False}, {'left_counts_per_mps': 0.},
                   {'right_counts_per_mps': 0.}, {'right_counts_per_mps': 10000.},
                   {'max_track_mps': .13}):
        with pytest.raises(ValueError):
            CameraGround(replace(cfg, **change), 'drive')


@pytest.mark.skipif(os.environ.get('LAND_ISOLATED_CHECK') != 'yes', reason='Use bash land.sh check')
@pytest.mark.parametrize('mapless, usb, camera', [
    (False, False, ''), (True, False, ''), (True, True, ''),
    (True, False, 'preview'), (True, False, 'drive')])
def test_ros_shadow_end_to_end(mapless, usb, camera, monkeypatch):
    root = Path(__file__).parent
    cfg = Config.load(root.parent / 'config/ground.yaml')
    grid = None if mapless else GroundMap.load(root / 'data/liboctomap_flat_room.bt', 0., .38, .43)
    if usb:
        # No OS device or driver can be opened, even if this test fails.
        from land_air_ground.usb_mavlink import UsbBridge, REQUEST, RESPONSE, MAGIC
        from test_usb import MemoryPort, peer, receive, heartbeat, report
        sender = peer()
        port = MemoryPort()
        link = UsbBridge(port)
        monkeypatch.setattr(UsbBridge, 'open', staticmethod(lambda: link))
        cfg = replace(cfg, calibrated=True)
        commands = []

        def handle_frames():
            for m in port.pop(sender):
                if m.get_type() == 'HEARTBEAT':
                    receive(port, sender, heartbeat(sender))
                elif m.get_type() == 'TUNNEL':
                    _, session, epoch, challenge, seq, left_speed, right_speed, enabled = REQUEST.unpack_from(bytes(m.payload))
                    commands.append((left_speed, right_speed, enabled))
                    valid = epoch == 1 and challenge > 0
                    packet = RESPONSE.pack(MAGIC, time.monotonic_ns() // 1000, 1,
                                           session if valid else 0, seq if valid else 0,
                                           23 | (64 if enabled and valid else 0))
                    receive(port, sender, report(sender, packet))

    rclpy.init(args=[])
    if camera:
        from land_air_ground.camera_ground import CameraGround
        from land_air_ground.ground_usb import GroundOutput
        actions = []

        class FakeOutput:
            failed = owned = False

            @staticmethod
            def open(config):
                assert camera == 'drive' and config == cfg
                actions.append('open')
                return FakeOutput()

            def poll(self):
                assert not self.owned
                actions.append('poll')

            def acquire(self):
                assert not self.owned
                self.owned = True
                actions.append('acquire')

            def send(self, left_speed, right_speed):
                assert self.owned
                actions.append((left_speed, right_speed))

            def release(self):
                if self.owned:
                    self.owned = False
                    actions.append('release')

            def close(self):
                self.release()
                actions.append('close')

        monkeypatch.setattr(GroundOutput, 'open', staticmethod(FakeOutput.open))
        if camera == 'drive':
            cfg = replace(cfg, calibrated=True, left_counts_per_mps=1000., right_counts_per_mps=1000.)
        controller = CameraGround(cfg, camera)
    else:
        controller = GroundNode(grid, cfg, 'usb' if usb else 'shadow')
    fixture = rclpy.create_node('land_air_test')
    if usb:
        fixture.create_timer(.005, handle_frames)
    executor = SingleThreadedExecutor()
    executor.add_node(fixture)
    executor.add_node(controller)
    sensors = '/camera/camera/'
    pubs = [(fixture.create_publisher(cls, name, 2), cls()) for cls, name in [
        (Imu, sensors + 'imu'), (CameraInfo, sensors + 'depth/camera_info'),
        (Image, sensors + 'depth/image_rect_raw'), (Image, sensors + 'infra1/image_rect_raw'),
        (Image, sensors + 'infra2/image_rect_raw'), (PoseWithCovarianceStamped, '/ov_msckf/poseimu')]]
    align_pub = fixture.create_publisher(PoseStamped, '/land_air/align', 1)
    goal_pub = fixture.create_publisher(PoseStamped, '/land_air/target' if mapless else '/goal_pose', 1)
    routes = []
    fixture.create_subscription(Route, '/planner/path', routes.append, 5)
    seen = []
    fixture.create_subscription(Vector3Stamped, '/land_air/track_preview',
                                lambda m: seen.append((m.vector.x, m.vector.y)), 2)
    client = fixture.create_client(Trigger, '/land_air/start')
    tf = StaticTransformBroadcaster(fixture)
    transform = TransformStamped()
    transform.header.frame_id = 'camera_link'
    transform.child_frame_id = 'camera_depth_optical_frame'
    q = transform.transform.rotation
    q.x, q.y, q.z, q.w = -.5, .5, -.5, .5
    tf.sendTransform(transform)
    imu, info, depth, left, right, pose = [msg for _, msg in pubs]
    info.header.frame_id = depth.header.frame_id = 'camera_depth_optical_frame'
    info.width, info.height = 320, 180
    info.k = [220., 0., 160., 0., 220., 90., 0., 0., 1.]
    pose.header.frame_id = 'global'
    q = pose.pose.pose.orientation
    pose.pose.pose.position.x, pose.pose.pose.position.y = 7., -3.
    rotation = Rotation.from_euler('z', 90, degrees=True) * IMU_R_LINK.inv()
    q.x, q.y, q.z, q.w = rotation.as_quat().tolist()
    for i in [0, 7, 14]:
        pose.pose.covariance[i] = .002
    noise = np.random.default_rng(7).integers(0, 255, (180, 320), dtype=np.uint8)
    for msg, values, enc in [(left, noise, 'mono8'), (right, np.roll(noise, -10, 1), 'mono8'),
                             (depth, np.full(noise.shape, 1500, dtype='<u2'), '16UC1')]:
        msg.width, msg.height = info.width, info.height
        msg.step = values.strides[0]
        msg.encoding = enc
        msg.data = values.tobytes()

    def stamp():
        return fixture.get_clock().now().to_msg()

    def run_until(condition, seconds=2.5, with_pose=True):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            when = stamp()
            for pub, msg in (pubs if with_pose else pubs[:-1]):
                msg.header.stamp = when
                pub.publish(msg)
            end = time.monotonic() + .035
            while time.monotonic() < end:
                executor.spin_once(timeout_sec=.005)
            if condition():
                return
        pytest.fail(f'{controller.state}, sensor issue = {controller.sensor_issue()}')

    try:
        run_until(lambda: not controller.sensor_issue() and client.service_is_ready())
        if not mapless:
            align_pub.publish(stamped_pose((0., 0., 0.), stamp()))
        run_until(lambda: controller.alignment is not None and len(controller.recent) >= 3)
        assert controller.base == pytest.approx((0., 0., 0.))
        frame = 'land_air_start' if mapless else 'map'
        if mapless:
            assert fixture.count_publishers('/land_air/map') == 0
            assert align_pub.get_subscription_count() == 0
            run_until(lambda: controller.buffer.can_transform(frame, 'land_air_base', rclpy.time.Time()))
            goal_pub.publish(stamped_pose((1., 0., 0.), stamp(), 'map'))
            run_until(lambda: controller.state.startswith('NO ROUTE'))
            assert controller.tracker is None
        goal_pub.publish(stamped_pose((1., 0., 0.), stamp(), frame))
        run_until(lambda: controller.tracker is not None and routes and routes[-1].poses)
        assert routes[-1].header.frame_id == frame
        assert all(p.header.frame_id == frame for p in routes[-1].poses)
        assert seen and not any(l or r for l, r in seen)
        if usb:
            run_until(lambda: link.ready())
            assert commands and not any(cmd[2] for cmd in commands)
        if camera == 'drive':
            assert actions[0] == 'open' and 'poll' in actions
            assert set(actions) == {'open', 'poll'}
        response = client.call_async(Trigger.Request())
        run_until(lambda: response.done() and any(l > 0 and r > 0 for l, r in seen))
        assert response.result().success and controller.active
        if camera == 'drive':
            assert actions.count('acquire') == 1
            assert any(isinstance(a, tuple) and min(a) > 0 for a in actions)
        pose.pose.pose.position.y += .01
        run_until(lambda: controller.base is not None and controller.base[0] > .005)
        assert controller.base == pytest.approx((.01, 0., 0.))
        depth.data = np.full(noise.shape, 450, dtype='<u2').tobytes()
        run_until(lambda: not controller.active and seen[-1] == (0., 0.))
        assert controller.tracker is None
        if camera == 'drive':
            assert actions.count('release') == 1 and not controller.driver.owned
        elif camera == 'preview':
            assert not actions and controller.driver is None
        if usb:
            run_until(lambda: commands[-1] == (0, 0, 0))
            assert any(l > 0 and r > 0 and en for l, r, en in commands)
        else:
            assert controller.bridge is None
        if mapless:
            reset = fixture.create_client(Trigger, '/land_air/origin')
            depth.data = np.full(noise.shape, 1500, dtype='<u2').tobytes()
            run_until(lambda: not controller.sensor_issue() and reset.service_is_ready())
            assert (camera or controller.alignment is None) and not controller.active
            old = stamped_pose((1., 0., 0.), stamp(), frame)
            response = reset.call_async(Trigger.Request())
            run_until(lambda: response.done() and len(controller.recent) >= 3)
            assert response.result().success and not controller.active
            assert controller.base == pytest.approx((0., 0., 0.))
            goal_pub.publish(old)
            run_until(lambda: 'predates' in controller.state)
            assert controller.tracker is None
            goal_pub.publish(stamped_pose((.5, 0., 0.), stamp(), frame))
            run_until(lambda: controller.tracker is not None)
            response = client.call_async(Trigger.Request())
            run_until(lambda: response.done() and controller.active)
            run_until(lambda: not controller.active and seen[-1] == (0., 0.), with_pose=False)
            assert 'VIO' in controller.state and controller.tracker is None
            if camera == 'drive':
                assert actions.count('acquire') == actions.count('release') == 2
                assert not controller.driver.owned
            elif camera == 'preview':
                assert not actions
            run_until(lambda: not controller.sensor_issue())
            assert controller.alignment is None and not controller.active
        assert not [name for name, _ in fixture.get_topic_names_and_types() if name.startswith('/fmu/in/')]
    finally:
        if usb:
            link.close()
        if camera == 'drive':
            controller.driver.close()
        executor.shutdown()
        fixture.destroy_node()
        controller.destroy_node()
        rclpy.shutdown()
