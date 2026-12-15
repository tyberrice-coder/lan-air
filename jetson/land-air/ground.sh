#!/usr/bin/env bash
# Mapless ground workflow with the ground-only CH11 firmware.
set -e
export ROS_LOCALHOST_ONLY=1
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
ws="$root/jetson_ws"
pkg="$ws/src/land_air_ground"
op=${1:-help}
fail() { echo "$*" >&2; exit 1; }

if [[ $op == target ]]; then
    [[ $# == 4 ]] || fail '用法：bash ground.sh target 前方米 左方米 朝向度'
    exec bash "$root/land.sh" "$@"
fi
[[ $# -le 1 ]] || fail '每次只输入一个操作。运行 bash ground.sh help 查看用法。'
case "$op" in
    help|-h|--help)
        cat <<'USAGE'
无地图地面规划    bash ground.sh <操作>

首次准备    build 编译，check 运行隔离测试
飞控 USB    board 查看地面固件状态和当前控制权。以下命令可单独运行：
            halt 请求切到 STOP，manual 从 STOP 申请遥控，auto 从 STOP 申请 JETSON。
            fold 在 JETSON 状态下单独请求折叠，等机构停稳，用 board 核对反馈。
终端 A      sensors 启动 D435i 和 OpenVINS。静置至“定位就绪”。demo 跳过此步。
终端 B      三选一，保持运行
            demo      用模拟输入演练，离线预览
            preview   用真实相机手推验证，不向飞控发指令
            drive     通过 USB 核实飞控处于 JETSON，独占串口，用已标定参数进行地面测试
终端 C      rviz 打开俯视图。用 2D Goal Pose 按下目标点、拖出朝向后松开。
            也可用 target 前方米 左方米 朝向度，坐标相对本次起点。
终端 D      status 查看状态，确认目标和模式后用 start 启动
            stop 请求停车并取消任务，检查实际停转
            origin 停稳后重设起点，重新选目标

drive 中要切回遥控，依次执行：
  1. 在终端 D 执行 bash ground.sh stop，确认履带已停稳。
  2. 在终端 B 按 Ctrl+C，等 drive 退出并释放串口。
  3. 执行 bash ground.sh halt，确认 STOP，再执行 bash ground.sh manual。
若停车未确认，立即使用独立急停。结束感知时在终端 A 按 q，也可用 sensors-stop 清理旧会话。
LAND_GROUND_CONFIG 可指定地面参数文件。
USAGE
        exit 0 ;;
    board|manual|auto|fold|halt)
        export PYTHONPATH="$pkg${PYTHONPATH:+:$PYTHONPATH}"
        exec /usr/bin/python3 -m land_air_ground.ground_usb "$op" ;;
    build|check|sensors|sensors-stop)
        # land.sh sensors selects LAND_SENSORS_ONLY=1: review40.yaml and the
        # measured imu -> camera_link transform, without depth conversion or mapping.
        exec bash "$root/land.sh" "$op" ;;
    start|stop|origin|status)
        # The existing operator CLI waits for the Trigger reply or retained status.
        exec bash "$root/land.sh" "$op" ;;
    rviz)
        source /opt/ros/humble/setup.bash
        exec rviz2 -d "$pkg/config/camera_ground.rviz" --ros-args -r /goal_pose:=/land_air/target ;;
    preview|drive|demo)
        source /opt/ros/humble/setup.bash
        [[ -r "$ws/install/setup.bash" ]] || fail '请先执行 bash ground.sh build'
        source "$ws/install/setup.bash"
        config="${LAND_GROUND_CONFIG:-$pkg/config/ground.yaml}"
        [[ -r "$config" ]] || fail "无法读取地面参数 $config"
        export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
        # Share the legacy ground node lock to avoid competing service providers.
        lock="${XDG_RUNTIME_DIR:-/tmp}/land-air-$UID-${ROS_DOMAIN_ID:-0}.lock"
        exec 8>"$lock"
        flock -n 8 || fail '本机当前 ROS 域已有地面规划进程。先停止旧进程再切换模式。'
        echo "地面模式 $op。先用 RViz 选目标，再在另一终端检查 status 并执行 start。"
        exec ros2 run land_air_ground camera_ground --mode "$op" --config "$config" ;;
    *) fail '未知操作，运行 bash ground.sh help 查看用法。' ;;
esac
