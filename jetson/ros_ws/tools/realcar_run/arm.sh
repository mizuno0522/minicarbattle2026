#!/bin/bash
# 待機起動 + 発進待ちの常駐。usage: arm.sh <start_lane 1|2|3> [race.launch.py の追加引数]
# 発進は go.sh (go ファイルを作るだけ)。1 周してスタート付近で止まり、また待つ。途中で止めるのは touch go.stop
S="$(cd "$(dirname "$0")" && pwd)"
bash $S/stop_all.sh >/dev/null 2>&1
bash $S/standby.sh "$@" || exit 1
source /opt/ros/humble/setup.bash; source /home/jetson/ros_ws/install/setup.bash; source /home/jetson/ros_ws/scratchpad/realcar_run/car_env.sh
export PYTHONNOUSERSITE=1
nohup python3 -u $S/run_watch.py 240 --armed >> $S/armed.log 2>&1 &
# PC との橋 (2026-10-15)。走行スタックとは別に常駐させ、stop_all.sh では落とさない。止めるのは net_down.sh
pgrep -f 'realcar_run/[n]et_watch.py' >/dev/null || bash $S/net_up.sh
