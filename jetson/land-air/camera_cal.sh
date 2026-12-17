#!/usr/bin/env bash
set -e
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
export ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
unset LAND_FOLD_USB
case "${1:-help}" in
    sensors|sensors-stop)
        [[ $# == 1 ]] || exit 2
        export LAND_SENSORS_ONLY=1
        if [[ "$1" == sensors ]]; then exec bash sensors/handheld.sh start; fi
        exec bash sensors/handheld.sh stop ;;
    status|hand|forward|left|right)
        source /opt/ros/humble/setup.bash ;;
    help|-h|--help)
        cat <<'HELP'
先读 D435I-CAL.txt。D435i + OpenVINS + CH11-USB5，无地图。
  bash camera_cal.sh check                      离线自测
  bash camera_cal.sh sensors                    终端 A，静置至定位就绪，按 q 结束
  bash camera_cal.sh mount --xyz-cm X Y Z       填实际安装位置，车体前左上为正
  bash camera_cal.sh status                     只读感知检查
  bash camera_cal.sh hand                       隔离驱动后手动左转检查，不开飞控串口
  bash camera_cal.sh plan                       查看测量进度
  bash camera_cal.sh forward 1000               真实单趟，确认 RUN3 后行驶 3 秒
  bash camera_cal.sh left 1000                  真实单趟左转
  bash camera_cal.sh right 1000                 真实单趟右转
  bash camera_cal.sh report                     汇总
  bash camera_cal.sh replay 记录编号              离线复算
  bash camera_cal.sh pack                       在本机打包
档位 1000、1500、2000、2500。单趟和报告支持 --session floor1，report/pack 可加 --track-cm 履带中心距厘米。
HELP
        exit 0 ;;
esac
export PYTHONPATH="$PWD/jetson_ws/src/land_air_ground${PYTHONPATH:+:$PYTHONPATH}"
if [[ "$1" == check ]]; then
    [[ $# == 1 ]] || exit 2
    exec /usr/bin/python3 -B -m unittest discover -s jetson_ws/src/land_air_ground/test -p 'test_camera_*.py'
fi
exec /usr/bin/python3 -B -m land_air_ground.camera_cal "$@"
