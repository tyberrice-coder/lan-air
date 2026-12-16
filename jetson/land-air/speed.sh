#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
export PYTHONPATH="$PWD/jetson_ws/src/land_air_ground${PYTHONPATH:+:$PYTHONPATH}"
case "${1:-help}" in
    check) exec /usr/bin/python3 -B jetson_ws/src/land_air_ground/test/test_speed_cal.py ;;
    help|-h|--help) cat <<'HELP'
USB3 地面直行测速。遥控驾驶，Jetson 只读。先整车上电，再接 USB，执行 bash ch11.sh stop。
  bash speed.sh check                 离线自检
  bash speed.sh run 1000              卷尺测一次。1000 是参考档，不发送动作
  bash speed.sh report                显示本组汇总
  bash speed.sh pack                  导出本组已确认记录和 CSV
  bash speed.sh timed 幅值 厘米 秒    另有匀速过线测时数据时离线录入
以上除 check 外可加 --session floor1 区分地面与负载。详见 TRACK-SPEED.txt。
HELP
    exit 0 ;;
esac
exec /usr/bin/python3 -B -m land_air_ground.speed_cal "$@"
