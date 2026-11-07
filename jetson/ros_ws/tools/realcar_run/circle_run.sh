#!/bin/bash
# 広い場所で「一定の舵で N 周まわる」(circle_run.py)。スタックが無ければ待機起動 (素通し・録画あり) し、
# cmd_arbiter と run_watch を止めてから走らせる。地図は使わない。usage: circle_run.sh [circle_run.py の引数]  例: circle_run.sh --dir right --laps 10
# 終わったら stop_all.sh。コースで周回に戻るときは arm.sh (スタックを作り直す)
S="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/humble/setup.bash; source /home/jetson/ros_ws/install/setup.bash; source /home/jetson/ros_ws/scratchpad/realcar_run/car_env.sh
export PYTHONNOUSERSITE=1
[ -e /dev/ttyUSB0 ] || { echo "★ /dev/ttyUSB0 が無い (Nano の USB)"; exit 2; }
pkill -TERM -f '[r]un_watch.py'
if ! pgrep -f '[r]os2 launch minicar' >/dev/null; then
  VMAX=1.0 ROUTE=outer_u bash $S/standby.sh 1 || exit 1; echo "起動待ち 35 秒"; sleep 35
fi
pkill -TERM -f '[c]md_arbiter'; sleep 1
python3 -u $S/circle_run.py "$@"
