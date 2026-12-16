#!/usr/bin/env bash
set -eu
case "${1:-help}" in
    help|-h|--help)
        cat <<'HELP'
CH11-USB3/USB4/USB5    bash ch11.sh <操作>    一次一个动作，默认由原版 CH11 控制
  check      离线自检，不打开 USB
  board      只查飞控接口和遥控输入状态
  rc         只读检查 SBUS 驱动、串口、协议、遥控通道和机型
  probe      确认后检查新心跳和二次查询，不发动作，按提示输入 CHECK
  meter      stop 后只读显示 15 秒原车地面档遥控速度指令
  tracks     读取履带模式、扭矩使能、目标速度与当前速度，不发动作
  fold       仅下折机臂，现场输入 FOLD
  left-track / right-track    左履带 / 右履带单独点动
  forward / back              前进 / 后退
  left / right                原地左转 / 右转
  --speed N  仅履带点动，USB3/4/5 支持 1 至 2500，省略沿用 200。按现场实测的起转值选择
  stop       禁止 Jetson 继续申请，核实原版收到新遥控帧。不影响原遥控和已发的机臂位置目标
  enable     恢复单次申请资格，不执行动作
原版飞行功能保留。只在未解锁、拆桨、隔离旋翼动力、履带架空且有独立断电急停的台架测试。
如接遥控器，CH1/2 回中、CH3 和 CH6 低、CH7 中。原版切地面档可触发折臂，提前清空周围。
目视确认机臂到位再输入 JOG 点动 1 秒。单次授权结束后等新中立帧交回原版控制。
本终端 Ctrl+C 尝试撤销，USB 独占，不依赖第二个终端。未停立即独立切断驱动动力。
HELP
        exit 0 ;;
esac
if [[ $# != 1 && ! ( $# == 3 && $2 == --speed && $1 =~ ^(left-track|right-track|forward|back|left|right)$ ) ]]; then
    echo '每次仅允许一个操作，详见 bash ch11.sh help' >&2
    exit 2
fi
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
export PYTHONPATH="$PWD/jetson_ws/src/land_air_ground${PYTHONPATH:+:$PYTHONPATH}"
if [[ $1 == check ]]; then
    /usr/bin/python3 -B -c 'import serial; from pymavlink.dialects.v20 import common'
    exec /usr/bin/python3 -B jetson_ws/src/land_air_ground/test/test_ch11.py
fi
exec /usr/bin/python3 -B -m land_air_ground.ch11 "$@"
