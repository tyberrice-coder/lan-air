#!/usr/bin/env bash
# Camera-free bench / ground check. Never launch ROS or probe an alternate protocol.
set -eu
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
case "${1:-help}" in
    -h|--help|help)
        cat <<'USAGE'
JOG4 地面点动    bash jog.sh <操作>    每次一个动作，无需相机或 ROS
  check      依赖和模拟点动测试，不打开串口
  board      只查询飞控模式、接收机、机臂位置、履带速度及停稳状态
  halt       停车并回 STOP（stop 同义），不撤销已发出的机臂位置目标
  auto       从 STOP 选中 Jetson 控制，输入 AUTO，不会自动前进
  fold       在 JETSON 模式请求机臂下折，输入 FOLD
  manual     从 STOP 切至遥控，输入 MANUAL，未折叠时会自动下折
  left-track / right-track    单独点动左 / 右履带
  forward / back              前进 / 后退
  left / right                原地左转 / 右转
每次点动输入 JOG 确认，约 0.30 秒后自动释放。本终端 Ctrl+C 尝试停车，未停立即独立断电。
独占 USB，不能依靠第二个终端急停。无定位或避障。拆桨，隔离旋翼动力，首次架空履带，
确保独立物理断电可用。先阅读 JOG4.txt。只适配 CH11-JOG4 地面固件。
USAGE
        exit 0 ;;
esac
if [[ $# != 1 ]]; then echo '每次仅允许一个操作，详见 bash jog.sh help' >&2; exit 2; fi
export PYTHONPATH="$root/jetson_ws/src/land_air_ground${PYTHONPATH:+:$PYTHONPATH}"
cd -- "$root"
if [[ $1 == check ]]; then
    /usr/bin/python3 -B -c 'import serial; from pymavlink.dialects.v20 import common'
    exec /usr/bin/python3 -B jetson_ws/src/land_air_ground/test/test_jog4.py
fi
exec /usr/bin/python3 -B -m land_air_ground.jog4 "$1"
