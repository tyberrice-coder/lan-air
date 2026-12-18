"""Live D435i + OpenVINS monitor. The ROS executor never writes to the USB port."""
from collections import Counter, deque
from contextlib import contextmanager
import math
import os
from threading import Event, RLock, Thread
import time

import numpy as np

from .camera_measure import CameraOrigin, base_track, require, stationary
from .sensors import image_array, stereo_geometry


TOPICS = {
    'pose': ('/ov_msckf/poseimu', 'global'),
    'imu': ('/camera/camera/imu', 'camera_imu_optical_frame'),
    'depth': ('/camera/camera/depth/image_rect_raw', 'camera_depth_optical_frame'),
    'left': ('/camera/camera/infra1/image_rect_raw', 'camera_infra1_optical_frame'),
    'right': ('/camera/camera/infra2/image_rect_raw', 'camera_infra2_optical_frame'),
}
AGES = {'pose': .30, 'imu': .15, 'depth': .40, 'stereo': .50}


def central_depth(msg):
    depth = image_array(msg, True)
    h, w = depth.shape
    z = depth[h//4:2*h//3:6, w//4:3*w//4:6].astype(float)
    if msg.encoding == '16UC1':
        z *= .001
    valid = np.isfinite(z) & (z > 0)
    coverage = valid.mean()
    require(coverage >= .45, f'中央有效深度 {coverage:.1%}，要求至少 45%，检查遮挡、光照和反光')
    near = (z[valid] < .45).mean()
    require(near < .03, f'中央有效点中不足 45 cm 的占 {near:.1%}，要求低于 3%，检查近物、机臂和地面')
    return float(np.median(z[valid]))


class Feed:
    def __init__(self, mount):
        self.mount = mount
        self.off = time.monotonic() - time.time()
        self.lock = RLock()
        self.p, self.i = deque(maxlen=2400), deque(maxlen=10000)
        self.last, self.pair = {}, {}
        self.rx, self.ok = Counter(), Counter()
        self.received, self.lag, self.bad = {}, {}, {}
        self.depth_format = ''
        self.depth = None
        self.active = False
        self.failure = self.last_error = ''
        self.good_since = time.monotonic()

    def reject(self, message):
        with self.lock:
            if self.active and not self.failure:
                self.failure = message
            self.good_since = time.monotonic()
            self.last_error = message

    def sample(self, key, msg):
        now = time.monotonic()
        with self.lock:
            self.rx[key] += 1
            self.received[key] = now
        try:
            stamp = msg.header.stamp
            t = stamp.sec + stamp.nanosec * 1e-9 + self.off
            with self.lock:
                self.lag[key] = now-t
                if key == 'depth':
                    self.depth_format = f'{msg.width}x{msg.height} {msg.encoding} {msg.header.frame_id}'
            require(msg.header.frame_id == TOPICS[key][1],
                    f'坐标系 {msg.header.frame_id!r}，预期 {TOPICS[key][1]}')
            require(-.03 <= now-t < AGES.get(key, .4), f'时间戳过期或超前，延迟 {(now-t)*1000:+.0f} ms')
            require(t > self.last.get(key, -math.inf), '时间戳重复或倒退')
            row = None
            stereo = None
            if key == 'pose':
                xyz, q, cov = msg.pose.pose.position, msg.pose.pose.orientation, msg.pose.covariance
                var = [cov[j] for j in (0, 7, 14)]
                require(all(0 < v <= .18**2 for v in var), 'VIO 协方差异常')
                row = [t, xyz.x, xyz.y, xyz.z, q.x, q.y, q.z, q.w, math.sqrt(max(var))]
                require(abs(np.linalg.norm(row[4:8])-1) < .02, '姿态四元数异常')
                if self.active and self.p:
                    base_track(np.asarray([self.p[-1], row]), self.mount, self.rpy)
            elif key == 'imu':
                w, a = msg.angular_velocity, msg.linear_acceleration
                row = [t, w.x, w.y, w.z, a.x, a.y, a.z]
                require(np.linalg.norm(row[1:4]) <= 3.5, '角速度过大')
            elif key == 'depth':
                self.depth = central_depth(msg)
            else:
                self.pair[key] = t, image_array(msg)
                if len(self.pair) == 2 and t-self.last.get('stereo', -math.inf) > .09:
                    (tl, left), (tr, right) = self.pair['left'], self.pair['right']
                    if abs(tl-tr) <= .008:
                        self.pair.clear()
                        if stereo_geometry(left, right):
                            stereo = min(tl, tr)
            with self.lock:
                if row is not None:
                    require(all(map(math.isfinite, row)), key+' 存在非有限数值')
                    queue = self.p if key == 'pose' else self.i
                    if queue and t-queue[-1][0] > (.22 if key == 'pose' else .085):
                        self.reject(key+' 时间戳中断')
                    queue.append(row)
                if stereo is not None:
                    self.last['stereo'] = stereo
                self.last[key] = t
                self.ok[key] += 1
                self.bad.pop(key, None)
        except Exception as e:
            with self.lock:
                self.bad[key] = key+' '+str(e)
                self.reject(self.bad[key])

    def missing(self, key, now):
        if key == 'stereo':
            for eye in ('left', 'right'):
                if now-self.last.get(eye, -math.inf) > AGES['stereo']:
                    return 'stereo '+self.missing(eye, now)
            return 'stereo 双目匹配过期或缺失，请检查纹理和同步'
        if key not in self.received:
            return f'{key} 未收到消息，请检查 {TOPICS[key][0]}'
        if now-self.received[key] > AGES.get(key, .50):
            return f'{key} 已断流，距上次收到消息 {now-self.received[key]:.2f} 秒'
        return self.bad.get(key, f'{key} 无新鲜有效帧，请检查 {TOPICS[key][0]}')

    def diagnostics(self, node):
        """Inspect the ROS graph outside the motion loop. Do not retain depth images."""
        pubs = {key: node.count_publishers(topic) for key, (topic, _) in TOPICS.items()}
        lines = [f"感知诊断  ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0')}  "
                 f"ROS_LOCALHOST_ONLY={os.environ.get('ROS_LOCALHOST_ONLY', '0')}"]
        with self.lock:
            now = time.monotonic()
            for key, count in pubs.items():
                line = f'{key:5} 发布端={count} 收到={self.rx[key]} 通过={self.ok[key]}'
                if key in self.received:
                    line += f' 距上帧={(now-self.received[key])*1000:.0f}ms'
                    if key in self.lag:
                        line += f' 入站延迟={self.lag[key]*1000:+.0f}ms'
                lines.append(line)
                if key in self.bad:
                    lines.append('  '+self.bad[key])
            if self.depth_format:
                lines.append('深度帧 '+self.depth_format)
            if self.depth is not None:
                lines.append(f'上次通过的中央深度中位 {self.depth:.2f} m')
            if 'stereo' in self.last:
                lines.append(f"距上次双目匹配成功 {now-self.last['stereo']:.2f} 秒")
        if not pubs['depth']:
            other = [topic for topic, types in node.get_topic_names_and_types()
                     if 'depth' in topic and 'sensor_msgs/msg/Image' in types and node.count_publishers(topic)]
            lines.append('深度发布话题 '+(' '.join(other) if other else '未发现'))
        return '\n'.join(lines)

    def check(self):
        with self.lock:
            if self.failure:
                raise ValueError(self.failure)
            now = time.monotonic()
            if abs(now-time.time()-self.off) > .04:
                raise ValueError('系统时钟跳变，请同步后重启相机和标定程序')
            for key, age in AGES.items():
                if now-self.last.get(key, -math.inf) > age:
                    self.reject(self.missing(key, now))
                    raise ValueError(self.last_error)
            if now-self.good_since < 1.05:
                raise ValueError(self.last_error or '等待连续有效数据')

    def begin(self, activate=True):
        with self.lock:
            self.check()
            now = time.monotonic()
            p = [r for r in self.p if r[0] >= now-1.]
            i = [r for r in self.i if r[0] >= now-1.]
            rpy, _, bias, noise = stationary(p, i, self.mount)
            self.rpy = rpy
            if activate:
                self.active, self.start = True, now
        label = '相机原点 camera_link，调平角' if isinstance(self.mount, CameraOrigin) else '安装角'
        return (f'静止检查通过。VIO {len(p)} 帧，IMU {len(i)} 帧，中央深度中位 {self.depth:.2f} m，'
                f'静止散布 {noise*100:.2f} cm，陀螺零偏模 {np.linalg.norm(bias):.4f} rad/s，'
                f'{label} {np.round(rpy, 2)}°')

    def wait_ready(self, seconds=12.):
        end = time.monotonic()+seconds
        while True:
            try:
                return self.begin(activate=False)
            except ValueError as exc:
                if time.monotonic() >= end:
                    raise ValueError('感知未就绪。'+str(exc)) from exc
                time.sleep(.10)

    def finish(self, cue, window):
        while time.monotonic() < cue + 1.80:
            self.check()
            time.sleep(.03)
        with self.lock:
            self.check()
            self.active = False
            return dict(poses=[r for r in self.p if r[0] >= self.start-1.05],
                        imu=[r for r in self.i if r[0] >= self.start-1.05],
                        start=self.start, cue=cue, window=window)


@contextmanager
def live(mount, *, feed_factory=Feed):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Image, Imu
    from geometry_msgs.msg import PoseWithCovarianceStamped

    feed, done = feed_factory(mount), Event()
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('camera_calibration', start_parameter_services=False)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def spin():
        try:
            while not done.is_set():
                executor.spin_once(timeout_sec=.03)
        except Exception as e:
            feed.reject('ROS 订阅退出 '+str(e))

    worker = Thread(target=spin, daemon=True)
    try:
        def callback(key):
            return lambda msg: feed.sample(key, msg)
        for key, (topic, _) in TOPICS.items():
            cls = {'pose': PoseWithCovarianceStamped, 'imu': Imu}.get(key, Image)
            node.create_subscription(cls, topic, callback(key), qos_profile_sensor_data)
        worker.start()
        print('保持静止，检查 OpenVINS、IMU、双目和深度。', flush=True)
        try:
            print(feed.wait_ready(), flush=True)
        except ValueError:
            print(feed.diagnostics(node), flush=True)
            raise
        yield feed
    finally:
        done.set()
        if worker.is_alive():
            worker.join()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
