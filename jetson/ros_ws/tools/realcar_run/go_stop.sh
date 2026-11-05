#!/bin/bash
# 広い場所で「まっすぐ D m 進んで止まる」(go_stop.py)。スタックが無ければ待機起動 (素通し・録画あり) し、
# cmd_arbiter と run_watch を止めてから走らせる。地図は使わない。usage: go_stop.sh [go_stop.py の引数]  例: go_stop.sh --reps 3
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
python3 -u $S/go_stop.py "$@"
