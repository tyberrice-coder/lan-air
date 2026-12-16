#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
export PYTHONPATH="$PWD/jetson_ws/src/land_air_ground${PYTHONPATH:+:$PYTHONPATH}"
case "${1:-help}" in
    check)
        [[ $# == 1 ]] || exit 2
        /usr/bin/python3 -B jetson_ws/src/land_air_ground/test/test_speed_cal.py
        exec /usr/bin/python3 -B jetson_ws/src/land_air_ground/test/test_calibration.py ;;
    help|-h|--help)
        cat <<'HELP'
CH11-USB5，先阅读 CH11-USB5.txt。每次仅一次 3 秒动作，遥控地面档回中，确认 RUN3。
  bash calibrate.sh check                 离线测试
  bash calibrate.sh plan                  查看四档进度，无动作
  bash calibrate.sh forward 1000 --bench  真实动作，架空测试，不录数据
  bash calibrate.sh forward 1000          前进，同时测速度、偏航和停车余移
  bash calibrate.sh left 1000             原地左转
  bash calibrate.sh right 1000            原地右转
  bash calibrate.sh brake 编号 厘米        录像后补录缺少的停车余移，无动作
  bash calibrate.sh report                汇总 CSV、JSON
  bash calibrate.sh pack                  导出实测记录到本机 ZIP
可用幅值 1000、1500、2000、2500。每档实测，不能自动连续运行。除 check 外可加 --session floor1。
report 和 pack 可加 --track-cm 实际履带中心距厘米数。校正量只能参考，不自动启用导航。
HELP
        exit 0 ;;
esac
exec /usr/bin/python3 -B -m land_air_ground.calibrate_cli "$@"
