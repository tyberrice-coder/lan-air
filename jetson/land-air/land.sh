#!/usr/bin/env bash
# Run from any directory. Sensor bring-up retains the measured Jetson paths.
set -e
# Only the two explicitly selected fold modes can open the LAV2 drive path.
unset LAND_FOLD_USB
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
ws="$root/jetson_ws"
pkg="$ws/src/land_air_ground"
op=${1:-help}
if (( $# )); then shift; fi
fail() { echo "$*" >&2; exit 1; }

case "$op" in
    rc)
        [[ $# == 0 ]] || fail '用法：bash land.sh rc'
        export PYTHONPATH="$pkg${PYTHONPATH:+:$PYTHONPATH}"
        exec /usr/bin/python3 -m land_air_ground.rc_check ;;
    track)
        [[ $# == 1 ]] || fail '用法：bash land.sh track status|left|right|stop'
        export PYTHONPATH="$pkg${PYTHONPATH:+:$PYTHONPATH}"
        exec /usr/bin/python3 -m land_air_ground.track "$1" ;;
    solo)
        [[ $# == 1 ]] || fail '用法：bash land.sh solo status|left|right|stop'
        export PYTHONPATH="$pkg${PYTHONPATH:+:$PYTHONPATH}"
        exec /usr/bin/python3 -m land_air_ground.track --solo "$1" ;;
    bench)
        [[ $# == 1 ]] || fail '用法：bash land.sh bench status|left|right'
        export PYTHONPATH="$pkg${PYTHONPATH:+:$PYTHONPATH}"
        exec /usr/bin/python3 -m land_air_ground.bench "$1" ;;
    usb|usb-probe)
        [[ $# -le 1 ]] || fail '用法：bash land.sh usb [设备路径]'
        if (( $# )); then export LAND_USB_DEV="$1"; fi
        export PYTHONPATH="$pkg${PYTHONPATH:+:$PYTHONPATH}"
        exec /usr/bin/python3 -m land_air_ground.usb_mavlink "$op" ;;
    sensors) export LAND_SENSORS_ONLY=1; exec bash "$root/sensors/handheld.sh" start ;;
    sensors-stop) exec bash "$root/sensors/handheld.sh" stop ;;
    mapping) export LAND_SENSORS_ONLY=0; exec bash "$root/sensors/handheld.sh" start ;;
    agent)
        [[ $# == 2 && -c $1 && $2 =~ ^[1-9][0-9]*$ ]] || fail 'agent 串口设备 波特率（两端按现机核对）'
        exec MicroXRCEAgent serial --dev "$1" -b "$2" ;;
    help|-h|--help)
        echo 'bash land.sh rc （USB 只读查看接收机、通道、机型及机构模块，无需 QGC）'
        echo 'bash land.sh build | check | sensors | mapping | sensors-stop | rviz'
        echo 'bash land.sh usb [设备] | usb-probe [设备] （USB 心跳 / 禁用零速握手）'
        echo 'bash land.sh track status|left|right|stop （CH11-RC3 / FOLD2，遥控变形，无需额外通道）'
        echo 'bash land.sh solo status|left|right|stop （仅 LAS3 无遥控架空台架，必须预先折叠并机械固定）'
        echo 'bash land.sh bench status|left|right （仅 LAB1 台架专版，单侧点动）'
        echo 'bash land.sh mapless [shadow|usb|px4|fold] | target 前方米 左方米 航向度 | origin | rviz-mapless'
        echo 'bash land.sh mapless fold | fold-map 地图.bt 地面Z （仅 LAV2 标定自主版）'
        echo 'bash land.sh inspect 地图.bt [地面Z]'
        echo 'bash land.sh shadow 地图.bt 地面Z | usb-map 地图.bt 地面Z | px4 地图.bt 地面Z'
        echo 'bash land.sh align X Y 航向度 | goal X Y 航向度 | start | stop | status'
        echo 'FOLD2 先看 FOLD.txt，无额外授权通道。usb-probe、mapless usb 和 usb-map 仅用于旧 LAG1。'
        exit 0 ;;
esac

source /opt/ros/humble/setup.bash
case "$op" in
    build)
        cd "$ws"
        exec colcon build --symlink-install --packages-select land_air_ground ;;
    check)
        cd "$pkg"
        export ROS_DOMAIN_ID="${LAND_TEST_DOMAIN:-87}" ROS_LOCALHOST_ONLY=1 LAND_ISOLATED_CHECK=yes
        exec /usr/bin/python3 -m pytest -q test ;;
esac
[[ -r "$ws/install/setup.bash" ]] || fail '请先执行 bash land.sh build'
source "$ws/install/setup.bash"
config="${LAND_CONFIG:-$pkg/config/ground.yaml}"
case "$op" in
    inspect) exec ros2 run land_air_ground inspect_map "$config" "$@" ;;
    shadow|px4|mapless|usb-map|fold-map)
        mode="$op"
        if [[ $op == usb-map ]]; then mode=usb; fi
        if [[ $op == mapless ]]; then
            mode=${1:-shadow}
            [[ $# -le 1 && ( $mode == shadow || $mode == usb || $mode == px4 || $mode == fold ) ]] || fail '用法：bash land.sh mapless [shadow|usb|px4|fold]'
            args=(--mapless "$config")
        else
            [[ $# == 2 && -s "$1" ]] || fail '请指定现有 .bt 文件和地面高度，单位为米'
            args=("$1" "$2" "$config")
        fi
        if [[ $op == fold-map || $mode == fold ]]; then
            mode=usb
            export LAND_FOLD_USB=1
        fi
        if [[ $mode == px4 && -n ${LAND_PX4_SETUP:-} ]]; then
            source "$LAND_PX4_SETUP"
        fi
        export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
        lock="${XDG_RUNTIME_DIR:-/tmp}/land-air-$UID-${ROS_DOMAIN_ID:-0}.lock"
        exec flock -n -E 73 "$lock" ros2 run land_air_ground ground "${args[@]}" --mode "$mode" ;;
    align|goal|target|origin|start|stop|status) exec ros2 run land_air_ground operator_cli "$op" "$@" ;;
    rviz) exec rviz2 -d "$pkg/config/ground.rviz" ;;
    rviz-mapless) exec rviz2 -d "$pkg/config/mapless.rviz" --ros-args -r /goal_pose:=/land_air/target ;;
    *) fail '未知命令，运行 bash land.sh help 查看用法' ;;
esac
