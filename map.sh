#!/usr/bin/env bash
# ROS 2 Humble, Jetson + D435i. Run in the same environment as the camera driver.
set -e
if [[ ${ROS_DISTRO:-} != humble ]] || ! command -v ros2 >/dev/null; then
    source /opt/ros/humble/setup.bash
fi
if [[ -r "$HOME/openvins_ws/install/local_setup.bash" ]]; then
    source "$HOME/openvins_ws/install/local_setup.bash"
fi
exec /usr/bin/python3 -u - <<'PY'
import fcntl
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
from datetime import datetime

import rclpy
import yaml
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

home = Path.home()
config = Path(os.environ.get("VIO_CONFIG", home / "d435i_vio_runs/run-axwlfc2n/estimator.yaml")).expanduser()
depth = "/camera/camera/depth"
points = depth + "/points"
pose = "/ov_msckf/poseimu"
markers = "/occupied_cells_vis_array"
folder = home / "handheld_maps"
folder.mkdir(exist_ok=True)
lock = (folder / ".map.lock").open("a")
try:
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
except BlockingIOError:
    sys.exit("另一个 map.sh 正在运行，请回到它的终端。")
run = Path(tempfile.mkdtemp(prefix=datetime.now().strftime("%Y%m%d-%H%M%S-"), dir=folder))
children = {}
ready = False
stopping = False


def request_stop(*_):
    global stopping
    stopping = True


def executable(package, name):
    try:
        binary = Path(get_package_prefix(package)) / "lib" / package / name
        if os.access(binary, os.X_OK):
            return str(binary)
    except LookupError:
        pass
    hint = {
        "octomap_server": "sudo apt install ros-humble-octomap-server",
        "depth_image_proc": "sudo apt install ros-humble-depth-image-proc",
    }.get(package, "请在之前能启动这个节点的 Jetson 终端运行脚本")
    raise RuntimeError(f"找不到 {package}/{name}。{hint}")


def start(label, args):
    with (run / (label + ".log")).open("w") as log:
        children[label] = subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=log,
                                           stderr=subprocess.STDOUT, start_new_session=True)


def spin():
    if stopping:
        raise KeyboardInterrupt
    for label, proc in children.items():
        if proc.poll() is not None:
            raise RuntimeError(f"{label} 已退出，日志 {run / (label + '.log')}")
    rclpy.spin_once(node, timeout_sec=0.1)


def wait_for(check, seconds, message):
    deadline = time.monotonic() + seconds
    while not check():
        if time.monotonic() >= deadline:
            raise RuntimeError(message)
        spin()


def stop_children():
    groups = list(reversed(children.values()))
    for sig, grace in [(signal.SIGINT, 5), (signal.SIGTERM, 2), (signal.SIGKILL, 0)]:
        for proc in groups:
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                pass
        until = time.monotonic() + grace
        while time.monotonic() < until and any(p.poll() is None for p in groups):
            time.sleep(0.1)
    for proc in groups:
        proc.wait()


def track_pose(msg):
    global last_pose
    p = msg.pose.pose.position
    if all(math.isfinite(x) for x in (p.x, p.y, p.z)):
        last_pose = time.monotonic()


def track_map(msg):
    global ready
    ready = any(m.action == Marker.ADD and len(m.points) > 0 for m in msg.markers)


def bridge():
    # Values measured on this unit, parent imu, child camera_link, quaternion xyzw.
    xyz = (-0.00552, 0.00510, 0.01174)
    quat = (0.5, -0.5, 0.5, 0.5)
    if not tf.can_transform("imu", "camera_link", Time()):
        args = [executable("tf2_ros", "static_transform_publisher")]
        for key, value in zip(("--x", "--y", "--z", "--qx", "--qy", "--qz", "--qw"), xyz + quat):
            args.extend((key, str(value)))
        start("bridge", args + ["--frame-id", "imu", "--child-frame-id", "camera_link"])
    wait_for(lambda: tf.can_transform("imu", "camera_link", Time()), 15, "未收到 imu → camera_link 的 TF。")
    t = tf.lookup_transform("imu", "camera_link", Time()).transform
    offset, rot = t.translation, t.rotation
    dot = sum(a*b for a, b in zip(quat, (rot.x, rot.y, rot.z, rot.w)))
    if not (math.dist(xyz, (offset.x, offset.y, offset.z)) <= 0.001 and abs(dot) >= 0.99999):
        raise RuntimeError("当前 imu → camera_link 与实测外参不同，请检查现有 TF 发布器。")


def rviz():
    display = "rviz_default_plugins/"
    cfg = {"Panels": [{"Class": "rviz_common/Displays", "Name": "Displays"}],
           "Visualization Manager": {
               "Class": "", "Enabled": True, "Global Options": {"Fixed Frame": "global", "Frame Rate": 15},
               "Displays": [
                   {"Class": display+"Grid", "Name": "Grid", "Enabled": True, "Cell Size": 1.0},
                   {"Class": display+"MarkerArray", "Name": "OctoMap", "Enabled": True,
                    "Topic": {"Value": markers, "Reliability Policy": "Reliable", "Durability Policy": "Volatile"}},
                   {"Class": display+"Path", "Name": "VIO Path", "Enabled": True,
                    "Topic": {"Value": "/ov_msckf/pathimu", "Reliability Policy": "Best Effort"},
                    "Color": "55; 220; 90", "Buffer Length": 1}],
               "Views": {"Current": {"Class": display+"Orbit", "Distance": 4.0}}}}
    path = run / "handheld.rviz"
    path.write_text(yaml.safe_dump(cfg, sort_keys=False))
    start("rviz", [executable("rviz2", "rviz2"), "-d", str(path)])


def save_map():
    path = run / "room.bt"
    temp = run / "saving.bt"
    log = run / "save.log"
    with log.open("w") as out:
        subprocess.run([saver, "--ros-args", "-p", "octomap_path:=" + str(temp)], check=True,
                       timeout=90, stdout=out, stderr=subprocess.STDOUT, start_new_session=True)
    if not temp.is_file():
        raise RuntimeError(f"没有生成地图文件。请查看 {log}")
    with temp.open("rb") as f:
        header = f.read(512)
    if not header.startswith(b"# Octomap OcTree binary file") or b"\ndata\n" not in header:
        raise RuntimeError(f"地图文件头不完整。请查看 {log}")
    if temp.stat().st_size <= header.index(b"\ndata\n") + len(b"\ndata\n"):
        raise RuntimeError(f"地图没有体素数据。请查看 {log}")
    temp.rename(path)
    print(f"已保存 {path}（{path.stat().st_size:,} 字节）")


print(f"本次地图和日志目录：{run}")
print("请把相机放稳，等终端显示“可以手持扫描”再移动。")
rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
signal.signal(signal.SIGINT, request_stop)
signal.signal(signal.SIGTERM, request_stop)
node = rclpy.create_node("handheld_mapping_monitor_" + str(os.getpid()))
tf = Buffer()
listener = TransformListener(tf, node)
last_pose = None
exit_code = 0
try:
    server = executable("octomap_server", "octomap_server_node")
    saver = executable("octomap_server", "octomap_saver_node")
    discovery = time.monotonic() + 3
    wait_for(lambda: time.monotonic() >= discovery, 5, "等待 ROS 节点发现超时。")
    if any(name == "/octomap_binary" for name, _ in node.get_service_names_and_types()):
        raise RuntimeError("已有 OctoMap 正在建图。请先保存并结束它，再开始新地图。")
    camera_topics = [depth + "/image_rect_raw", depth + "/camera_info", "/camera/camera/imu",
                     "/camera/camera/infra1/image_rect_raw", "/camera/camera/infra2/image_rect_raw"]
    if not any(node.count_publishers(t) for t in camera_topics):
        start("camera", ["ros2", "launch", "realsense2_camera", "rs_launch.py",
                         "enable_color:=false", "enable_depth:=true", "enable_infra1:=true", "enable_infra2:=true",
                         "depth_module.infra_profile:=848x480x30", "depth_module.depth_profile:=848x480x30",
                         "enable_gyro:=true", "enable_accel:=true", "gyro_fps:=200", "accel_fps:=100", "unite_imu_method:=2"])
    wait_for(lambda: all(node.count_publishers(t) for t in camera_topics), 45,
             "相机的双红外、IMU 或深度话题缺失。请检查相机启动参数和 camera.log。")
    pose_sub = node.create_subscription(PoseWithCovarianceStamped, pose, track_pose, qos_profile_sensor_data)
    if not node.count_publishers(pose):
        if not config.is_file():
            raise RuntimeError(f"找不到已验证的配置 {config}。可用 VIO_CONFIG=/实际路径/estimator.yaml bash ~/map.sh 指定。")
        start("vio", ["ros2", "launch", "ov_msckf", "subscribe.launch.py",
                      "config_path:=" + str(config), "rviz_enable:=false"])
    print("正在等 OpenVINS 初始化并发布首个位姿……")
    wait_for(lambda: last_pose is not None, 120, "120 秒内没有收到有效位姿。请查看 vio.log 或现有 OpenVINS 终端。")
    print("已收到位姿，请继续静置 15 秒。")
    until = time.monotonic() + 15
    wait_for(lambda: time.monotonic() >= until, 20, "静置等待超时。")
    if time.monotonic() - last_pose > 2:
        raise RuntimeError("静置结束时已超过 2 秒没有收到位姿，请检查 VIO 输入。")
    bridge()
    wait_for(lambda: tf.can_transform("global", "camera_depth_optical_frame", Time()), 20,
             "global 到 camera_depth_optical_frame 未连通，请检查 OpenVINS 和静态桥。")
    if not node.count_publishers(points):
        start("points", [executable("depth_image_proc", "point_cloud_xyz_node"), "--ros-args",
                         "-r", "__ns:=" + depth, "-r", "image_rect:=image_rect_raw"])
    map_sub = node.create_subscription(MarkerArray, markers, track_map, qos_profile_sensor_data)
    start("octomap", [server, "--ros-args", "-p", "frame_id:=global", "-p", "base_frame_id:=camera_link",
                      "-p", "resolution:=0.10", "-p", "sensor_model.max_range:=3.0",
                      "-r", "cloud_in:=" + points])
    if os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"):
        rviz()
    else:
        print("当前终端没有图形显示，地图仍会生成。")
    print("正在等首批占据体素，请让相机看向约 1 米处的墙角或纸箱。")
    wait_for(lambda: ready, 60, f"60 秒内未收到占据体素。请检查 {points} 是否有数据，以及 octomap.log 中的 TF 报错。")
    node.destroy_subscription(map_sub)
    node.destroy_subscription(pose_sub)
    print("可以手持扫描。结束时回到这个终端按一次 Ctrl+C，等待地图保存。")
    while True:
        spin()
except KeyboardInterrupt:
    pass
except Exception as exc:
    print(f"运行中断：{exc}", file=sys.stderr)
    exit_code = 1
finally:
    try:
        if ready:
            print("正在保存地图……")
            save_map()
        else:
            print("尚未收到占据体素，本次没有地图可保存。")
    except Exception as exc:
        print(f"保存失败：{exc}。日志目录：{run}", file=sys.stderr)
        mapper = children.get("octomap")
        if mapper is not None and mapper.poll() is None:
            del children["octomap"]
            print("地图仍保留在运行中的 OctoMap，重试保存命令如下：", file=sys.stderr)
            print(f'ros2 run octomap_server octomap_saver_node --ros-args -p octomap_path:="{run}/retry.bt"')
            print(f"重试成功后可运行 kill -INT {mapper.pid} 关闭建图节点。")
        exit_code = 1
    finally:
        stop_children()
        node.destroy_node()
        rclpy.shutdown()
sys.exit(exit_code)
PY
