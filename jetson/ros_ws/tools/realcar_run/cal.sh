#!/bin/bash
# ブレーキ較正の 1 本。スタックが無ければ待機起動し、cmd_arbiter を止めてから brake_cal.py を走らせる。
# usage: cal.sh <throttle> <brake> [brake_cal.py の追加引数]   例: cal.sh 0.20 -0.20
# 終わったら back_to_start.py --front <開始の正面距離> で戻す。周回に戻るときは arm.sh (スタックを作り直す)
S="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/humble/setup.bash; source /home/jetson/ros_ws/install/setup.bash; source /home/jetson/ros_ws/scratchpad/realcar_run/car_env.sh
export PYTHONNOUSERSITE=1
[ -e /dev/ttyUSB0 ] || { echo "★ /dev/ttyUSB0 が無い (Nano の USB)"; exit 2; }
if ! pgrep -f '[r]os2 launch minicar' >/dev/null; then
  pkill -TERM -f '[r]un_watch.py'; bash $S/standby.sh 1; sleep 35
fi
pkill -TERM -f '[c]md_arbiter'; sleep 1
python3 -u $S/brake_cal.py --throttle "$1" --brake "$2" "${@:3}"
