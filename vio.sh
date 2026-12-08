#!/usr/bin/env bash
# Check live stereo, record inputs or replay VIO using driver-reported D435i calibration.
set -e
source /opt/ros/humble/setup.bash
if [[ ${1:-} == stereo ]]; then
    if [[ $# != 1 ]]; then
        echo "用法：bash ~/vio.sh stereo" >&2
        exit 2
    fi
    exec /usr/bin/python3 -u - <<'STEREO'
import time
from bisect import bisect_left, bisect_right
from collections import deque

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu

try:
    import cv2
except ImportError:
    cv2 = None


def stamp_ns(message):
    stamp = message.header.stamp
    return stamp.sec * 10**9 + stamp.nanosec


def frame_array(message):
    if message.encoding.lower() not in ("mono8", "8uc1"):
        raise ValueError(f"不支持此红外编码：{message.encoding}")
    if not message.width or not message.height or message.step < message.width:
        raise ValueError("红外图像尺寸或行步长异常")
    size = message.height * message.step
    if len(message.data) < size:
        raise ValueError("红外图像字节数少于 height × step")
    rows = np.frombuffer(message.data, dtype=np.uint8, count=size).reshape(message.height, message.step)
    return rows[:, :message.width]


def mutual_matches(matcher, desc_left, desc_right):
    if desc_left is None or desc_right is None or min(len(desc_left), len(desc_right)) < 2:
        return []

    def distinctive(source, target):
        return {(m.queryIdx, m.trainIdx) for m, n in matcher.knnMatch(source, target, k=2)
                if m.distance < 0.8 * n.distance}

    forward = distinctive(desc_left, desc_right)
    reverse = distinctive(desc_right, desc_left)
    return [(left, right) for left, right in forward if (right, left) in reverse]


def report_geometry(samples):
    image_pairs = [(frame_array(l), frame_array(r)) for l, r in samples]
    for left, right in image_pairs:
        if left.shape != right.shape:
            raise ValueError(f"左右图尺寸不同：{left.shape} 和 {right.shape}")
    identical = sum(np.array_equal(l, r) for l, r in image_pairs)
    print(f"几何抽查 {len(samples)} 对，左右像素完全相同 {identical}/{len(samples)} 对")
    if cv2 is None:
        raise SystemExit("像素和时间戳已检查；独立特征匹配需要 /usr/bin/python3 可导入 cv2（Ubuntu 包 python3-opencv）。")
    cv2.setNumThreads(1)
    detector = cv2.ORB_create(nfeatures=800)
    matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
    offsets, key_counts, match_counts = [], [], []
    for left, right in image_pairs:
        try:
            kl, dl = detector.detectAndCompute(left, None)
            kr, dr = detector.detectAndCompute(right, None)
            matches = mutual_matches(matcher, dl, dr)
        except cv2.error as exc:
            raise ValueError(f"OpenCV 无法处理这对红外图：{exc}") from exc
        key_counts.append((len(kl), len(kr)))
        match_counts.append(len(matches))
        for i, j in matches:
            xl, yl = kl[i].pt
            xr, yr = kr[j].pt
            offsets.append((xl - xr, yl - yr))

    print("每图 ORB 点数中位数（左、右）：", np.median(key_counts, axis=0).astype(int).tolist())
    print("各对图的双向比率匹配数（几何筛选前）：", match_counts)
    if not offsets:
        print("没有足够的独特匹配可判断视差；可对准近处有纹理的静止物体再测。")
        return
    dx, dy = np.array(offsets).T
    aligned = np.abs(dy) <= 2
    disparities = dx[aligned]
    positive = np.count_nonzero(disparities > 1)
    negative = np.count_nonzero(disparities < -1)
    near_zero = len(disparities) - positive - negative
    print(f"全部 {len(dy)} 个匹配：|上下偏差| 中位数 {np.median(np.abs(dy)):.2f} px，"
          f"上下偏差 ≤2 px 的有 {len(disparities)}/{len(dy)}")
    print(f"上述同行匹配（左 x 减右 x）：正视差 {positive}，负视差 {negative}，"
          f"近零 {near_zero}（±1 px）")
    if len(disparities):
        print(f"同行匹配的水平视差中位数 {np.median(disparities):.2f} px")
    print("这些是独立 ORB 匹配的像素统计；匹配稀少时不足以判断标定。")


def report_stream(label, stamps):
    if not stamps:
        print(f"{label}：0 条")
        return
    delta = np.diff(stamps)
    forward = delta[delta > 0]
    gap = f"{max(forward) * 1e-6:.1f} ms" if len(forward) else "无"
    print(f"{label}：{len(stamps)} 条，首末时间戳(ns) {stamps[0]} → {stamps[-1]}，"
          f"最大正间隔 {gap}，重复/倒退 {sum(delta == 0)}/{sum(delta < 0)}")


def pair_headers(left, right, limit):
    # Pick the smallest available separation first; each header can be used once.
    right = sorted({s for s in right if s > 0})
    candidates = []
    for t in {s for s in left if s > 0}:
        begin = bisect_left(right, t - limit)
        end = bisect_right(right, t + limit)
        candidates.extend((abs(t - other), t, other) for other in right[begin:end])
    used_left, used_right, pairs = set(), set(), []
    for _, l_stamp, r_stamp in sorted(candidates):
        if l_stamp not in used_left and r_stamp not in used_right:
            pairs.append((l_stamp, r_stamp))
            used_left.add(l_stamp)
            used_right.add(r_stamp)
    return pairs


def main():
    limit = 8_000_000  # header tolerance for this 30 Hz D435i profile, nanoseconds
    stamps = [[], []]
    imu_stamps = []
    recent = [deque(maxlen=6), deque(maxlen=6)]
    sampled_stamps = [set(), set()]
    samples = []
    next_sample = 0.0
    rclpy.init()
    node = rclpy.create_node("d435i_live_stereo_check")

    def on_image(side, message):
        nonlocal next_sample
        t = stamp_ns(message)
        if not stamps[side]:
            print(f"infra{side + 1}: {message.width}×{message.height}, "
                  f"{message.encoding}, step={message.step}")
        stamps[side].append(t)
        now = time.monotonic()
        if t <= 0 or t in sampled_stamps[side]:
            return
        recent[side].append((t, message))
        other = recent[1 - side]
        if now < next_sample or not other or len(samples) >= 10:
            return
        other_t, other_msg = min(other, key=lambda entry: abs(entry[0] - t))
        if abs(t - other_t) <= limit:
            pair = (message, other_msg) if side == 0 else (other_msg, message)
            samples.append(pair)
            sampled_stamps[side].add(t)
            sampled_stamps[1 - side].add(other_t)
            next_sample = now + 0.9
            for queue in recent:
                queue.clear()

    try:
        for side in (0, 1):
            topic = f"/camera/camera/infra{side + 1}/image_rect_raw"
            node.create_subscription(Image, topic, lambda m, i=side: on_image(i, m),
                                     qos_profile_sensor_data)
        node.create_subscription(Imu, "/camera/camera/imu",
                                 lambda m: imu_stamps.append(stamp_ns(m)), qos_profile_sensor_data)
        print("采集实时数据 10 秒。朝向约 1–2 米处有纹理的静止场景，保持相机平稳。")
        deadline = time.monotonic() + 10
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    report_stream("左图", stamps[0])
    report_stream("右图", stamps[1])
    report_stream("IMU", imu_stamps)
    pairs = pair_headers(*stamps, limit)
    print(f"按消息头时间差 ≤8 ms 唯一配对：{len(pairs)} 对；收到左/右 {len(stamps[0])}/{len(stamps[1])} 帧")
    if not pairs:
        raise SystemExit("未获得可配对的左右图像，请检查相机话题和时间戳。")
    dt = np.array([abs(l - r) for l, r in pairs]) * 1e-6
    print(f"左右图绝对时间差：中位数 {np.median(dt):.3f} ms，最大 {np.max(dt):.3f} ms")
    times = sorted({s for s in imu_stamps if s > 0})
    nearest = []
    for left, _ in pairs:
        if times and times[0] <= left <= times[-1]:
            index = bisect_left(times, left)
            nearest.append(min(abs(t - left) for t in times[max(0, index - 1):index + 1]))
    if nearest:
        print(f"IMU 时间范围覆盖 {len(nearest)}/{len(pairs)} 对图；左图至最近 IMU 消息头 "
              f"时间差中位数 {np.median(nearest) * 1e-6:.3f} ms。该值仅比较时间戳。")
    else:
        print("IMU 时间范围未覆盖配对图像，请核对 IMU 发布和时钟。")
    if not samples:
        raise SystemExit("图像时间戳可配对，但到达间隔超出抽查缓存；未检查像素。")
    report_geometry(samples)


try:
    main()
except KeyboardInterrupt:
    raise SystemExit("实时检查已结束。")
except ValueError as error:
    raise SystemExit(f"检查未完成：{error}")
STEREO
fi
if [[ ${1:-} == record ]]; then
    if [[ $# != 2 || ! $2 =~ ^[a-zA-Z0-9_-]+$ ]]; then
        echo "用法：bash ~/vio.sh record map01" >&2
        exit 2
    fi
    mkdir -p "$HOME/camera_bags"
    dest="$HOME/camera_bags/$2"
    if [[ -e "$dest" ]]; then
        echo "目录已存在，请换一个录包名：$dest" >&2
        exit 1
    fi
    echo "录到 $dest。用 Ctrl+C 结束录制。"
    exec ros2 bag record -o "$dest" /camera/camera/{infra1,infra2,depth}/{image_rect_raw,camera_info} /camera/camera/imu /tf_static
fi
if (( $# > 1 )); then
    echo "用法：bash ~/vio.sh [录包名]" >&2
    exit 2
fi
source "$HOME/openvins_ws/install/setup.bash"
export ROS_LOCALHOST_ONLY=1
exec /usr/bin/python3 -u - "$@" <<'PY'
import csv
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import time
from collections import deque
from contextlib import ExitStack, contextmanager

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped

home = Path.home()
bag = home / "camera_bags" / (Path(sys.argv[1]).expanduser() if len(sys.argv) > 1 else "d435i_test02")
inputs = home / "d435i_vio_inputs"
out = home / "d435i_vio_runs"
images = [f"/camera/camera/infra{i}/image_rect_raw" for i in (1, 2)]
imu = "/camera/camera/imu"
# Each translation is the IMU origin in that camera's optical frame (metres).
# Driver-reported transforms can be SDK CAD defaults if device calibration is unavailable.
# Both TF rotations printed as identity at eight decimal places.
translations = [(0.00552000, -0.00510000, -0.01174000),
                (-0.04464277, -0.00510000, -0.01174000)]


def set_scalar(text, key, value):
    pattern = rf"^(\s*{key}:)[^\n]*"
    updated, count = re.subn(pattern, lambda m: m[1] + " " + str(value), text, flags=re.M)
    if count != 1:
        raise ValueError(f"配置模板中 {key} 出现 {count} 次")
    return updated


def stereo_info(metadata, by_topic):
    topics = [name.replace("image_rect_raw", "camera_info") for name in images]
    if not all(by_topic.get(t, {}).get("message_count", 0) for t in topics):
        if bag != home / "camera_bags/d435i_test02":
            raise ValueError("新录包缺少左右 CameraInfo，无法核对本次录制的相机参数")
        result = []
        for side in ("left", "right"):
            with (inputs / f"{side}.yaml").open() as f:
                result.append(next(yaml.safe_load_all(f)))
        return result

    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CameraInfo

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=metadata["storage_identifier"]),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    result = {}
    while len(result) < len(topics) and reader.has_next():
        name, buffer, _ = reader.read_next()
        if name not in result:
            msg = deserialize_message(buffer, CameraInfo)
            result[name] = {"width": msg.width, "height": msg.height, "p": list(msg.p)}
    if len(result) != len(topics):
        raise ValueError("无法从录包读出左右 CameraInfo")
    return [result[t] for t in topics]


def prepare(folder):
    metadata = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    by_topic = {x["topic_metadata"]["name"]: x for x in metadata["topics_with_message_count"]}
    for topic in [*images, imu]:
        entry = by_topic.get(topic)
        expected = "sensor_msgs/msg/Imu" if topic == imu else "sensor_msgs/msg/Image"
        if not entry or entry["topic_metadata"]["type"] != expected or entry["message_count"] < 2:
            raise ValueError(f"录包缺少可用输入 {topic}")
        print(topic, entry["message_count"], "条")
    duration = metadata["duration"]["nanoseconds"] * 1e-9
    if duration <= 0:
        raise ValueError("录包时长为零")

    cameras = "%YAML:1.0\n"
    for i, info in enumerate(stereo_info(metadata, by_topic)):
        p = info["p"]
        intr = [p[0], p[5], p[2], p[6]]
        if (info["width"], info["height"]) != (848, 480) or not all(map(math.isfinite, intr)) or min(intr[:2]) <= 0:
            raise ValueError(f"{images[i]} 的分辨率或焦距与所用 D435i 配置不符")
        if i == 1:
            baseline = -p[3] / p[0]
            if not math.isclose(baseline, translations[0][0] - translations[1][0], abs_tol=0.00005):
                raise ValueError(f"投影与 TF 的基线不一致，P 给出 {baseline} m")
            print(f"双目基线 {1000 * baseline:.5f} mm")
        xyz = translations[i]
        cameras += f"""cam{i}:
  T_cam_imu:
    - [1.0, 0.0, 0.0, {xyz[0]}]
    - [0.0, 1.0, 0.0, {xyz[1]}]
    - [0.0, 0.0, 1.0, {xyz[2]}]
    - [0.0, 0.0, 0.0, 1.0]
  cam_overlaps: [{1-i}]
  camera_model: pinhole
  distortion_model: radtan
  distortion_coeffs: [0.0, 0.0, 0.0, 0.0]
  intrinsics: {json.dumps(intr)}
  resolution: [848, 480]
  rostopic: "{images[i]}"
  timeshift_cam_imu: 0.0
"""
    (folder / "cameras.yaml").write_text(cameras)

    config = Path(get_package_share_directory("ov_msckf")) / "config/euroc_mav"
    estimator = (config / "estimator_config.yaml").read_text()
    for key, value in {"relative_config_imu": '"imu.yaml"', "relative_config_imucam": '"cameras.yaml"',
                       "use_stereo": "true", "max_cameras": 2, "calib_cam_intrinsics": "false",
                       "calib_cam_extrinsics": "false", "calib_cam_timeoffset": "false",
                       "try_zupt": "true", "zupt_only_at_beginning": "true"}.items():
        estimator = set_scalar(estimator, key, value)
    (folder / "estimator.yaml").write_text(estimator)
    print("已启用静止初始化，零速更新仅用于起步阶段。")
    imu_config = (config.parent / "rs_d455/kalibr_imu_chain.yaml").read_text()
    imu_config = set_scalar(imu_config, "rostopic", f'"{imu}"')
    imu_config = set_scalar(imu_config, "update_rate", round(by_topic[imu]["message_count"] / duration, 2))
    (folder / "imu.yaml").write_text(imu_config)
    print("首次回放借用上游 D455 模板的 IMU 噪声，固定相机与 IMU 时差为零。两者均待本机标定。")
    # Reliable playback is compatible with both reliable and best-effort readers.
    qos = {topic: {"reliability": "reliable", "durability": "volatile",
                   "history": "keep_last", "depth": 10} for topic in [*images, imu]}
    (folder / "play_qos.yaml").write_text(yaml.safe_dump(qos))


@contextmanager
def run_child(args, log):
    with log.open("w") as stream:
        child = subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=stream,
                                 stderr=subprocess.STDOUT, start_new_session=True)
        try:
            yield child
        finally:
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait()


def replay(folder):
    # Use a different local DDS domain from the user's running bag player.
    os.environ["ROS_DOMAIN_ID"] = "81" if os.environ.get("ROS_DOMAIN_ID") == "80" else "80"
    log = folder / "openvins.log"
    topics = [*images, imu]
    pose_topic = "/ov_msckf/poseimu"
    binary = Path(get_package_prefix("ov_msckf")) / "lib/ov_msckf/run_subscribe_msckf"
    count, first, last = 0, None, None
    with ExitStack() as stack:
        rclpy.init()
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("d435i_replay_monitor")
        stack.callback(node.destroy_node)
        csvfile = stack.enter_context((folder / "poses.csv").open("w", newline="", buffering=1))
        writer = csv.writer(csvfile)
        writer.writerow(["stamp_ns", "x_m", "y_m", "z_m", "qx", "qy", "qz", "qw"])

        def save(msg):
            nonlocal count, first, last
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
            if not all(map(math.isfinite, values)):
                raise ValueError("位姿含非有限值，请检查同步与初始化")
            if last is not None and stamp < last:
                raise ValueError("位姿时间戳倒退")
            if stamp == last:
                return
            first = stamp if first is None else first
            last = stamp
            count += 1
            writer.writerow((stamp, *values))
            if count == 1:
                print("收到首个位姿，正在写入 poses.csv。")

        node.create_subscription(PoseWithCovarianceStamped, pose_topic, save, 100)
        solver = stack.enter_context(run_child([str(binary), str(folder / "estimator.yaml"),
                                                "--ros-args", "-r", "__ns:=/ov_msckf"], log))
        deadline = time.monotonic() + 25
        while not all(node.count_subscribers(t) for t in topics) or not node.count_publishers(pose_topic):
            if solver.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError(f"OpenVINS 未就绪，请查看 {log}")
            rclpy.spin_once(node, timeout_sec=0.1)
        if any(node.count_publishers(t) for t in topics) or node.count_publishers(pose_topic) != 1:
            raise RuntimeError("离线 ROS 域已有相机、播放器或第二个估计器，请结束重复的验证再运行")
        print("估计器就绪，开始以 0.5 倍速单次回放。")
        player = stack.enter_context(run_child(["ros2", "bag", "play", str(bag), "--rate", "0.5",
                                                "--disable-keyboard-controls", "--delay", "1",
                                                "--read-ahead-queue-size", "80",
                                                "--qos-profile-overrides-path", str(folder / "play_qos.yaml"),
                                                "--topics", *topics], folder / "play.log"))
        while player.poll() is None:
            if solver.poll() is not None:
                raise RuntimeError(f"估计器提前退出，请查看 {log}")
            rclpy.spin_once(node, timeout_sec=0.1)
        if player.returncode:
            raise RuntimeError(f"录包回放失败，请查看 {folder / 'play.log'}")
        until = time.monotonic() + 3
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.1)
        if count < 2:
            raise RuntimeError(f"收到 {count} 个有效位姿，请检查初始化、双目图像和 IMU 时序。日志 {log}")
        print(f"收到 {count} 个位姿，首末相隔 {(last-first) / 1e9:.2f} 秒。轨迹 {folder / 'poses.csv'}")


out.mkdir(exist_ok=True)
folder = Path(tempfile.mkdtemp(prefix="run-", dir=out))
print(f"回放录包 {bag}")
print(f"本次结果目录 {folder}")
try:
    prepare(folder)
    replay(folder)
except KeyboardInterrupt:
    raise SystemExit("回放已停止。")
except (OSError, ValueError, KeyError, RuntimeError) as exc:
    log_path = folder / "openvins.log"
    if log_path.is_file():
        with log_path.open(errors="replace") as stream:
            recent = deque((line.rstrip() for line in stream if "[init" in line), maxlen=4)
        if recent:
            print("最近的初始化日志：", *recent, sep="\n")
    raise SystemExit(f"检查未完成：{exc}")
PY
