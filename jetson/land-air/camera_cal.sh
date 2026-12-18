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
    slide)
        [[ $# == 1 ]] || { echo '用法 bash camera_cal.sh slide' >&2; exit 2; }
        source /opt/ros/humble/setup.bash
        export PYTHONPATH="$PWD/jetson_ws/src/land_air_ground${PYTHONPATH:+:$PYTHONPATH}"
        exec /usr/bin/python3 -B -m land_air_ground.camera_slide ;;
    slide-logs)
        [[ $# == 2 ]] || { echo '用法 bash camera_cal.sh slide-logs slide-记录编号' >&2; exit 2; }
        exec /usr/bin/python3 -B jetson_ws/src/land_air_ground/land_air_ground/camera_slide_logs.py "$2" ;;
    status|hand|forward|left|right)
        source /opt/ros/humble/setup.bash ;;
    help|-h|--help)
        cat <<'HELP'
先读 D435I-CAL.txt。D435i + OpenVINS + CH11-USB5，无地图。
  bash camera_cal.sh check                      离线自测
  bash camera_cal.sh sensors                    终端 A，静置至定位就绪，按 q 结束
  bash camera_cal.sh mount --xyz-cm X Y Z       填实际安装位置，车体前左上为正
  bash camera_cal.sh status                     只读感知检查
  bash camera_cal.sh status --camera            使用相机原点，无需安装位置
  bash camera_cal.sh slide                      无动力直线复核，记录卷尺、VIO、深度和话题频率，不开飞控串口
  bash camera_cal.sh slide-logs slide-记录编号    离线提取对应会话的定位和图像流诊断，不启动设备
  bash camera_cal.sh hand                       隔离驱动后手动左转检查，不开飞控串口
  bash camera_cal.sh plan                       查看测量进度
  bash camera_cal.sh forward 1000               真实单趟，确认 RUN3 后行驶 3 秒
  bash camera_cal.sh left 1000                  真实单趟左转
  bash camera_cal.sh right 1000                 真实单趟右转
  bash camera_cal.sh report                     汇总
  bash camera_cal.sh replay 记录编号              离线复算
  bash camera_cal.sh pack                       在本机打包
  bash camera_cal.sh pack --camera --session 旧组名   额外输出相机原点直行对照，支持 --tape 记录编号 实测前移厘米
status、hand、forward、left、right、plan、replay、report、pack 均可加 --camera。
--camera 默认组 camera1，直行和转向请使用新组。旧组仅离线复算，未更改原记录和汇总坐标系。
相机原点不能推算车体中心、轮距和履带增益。转向时相机可以绕车体走弧线。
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
