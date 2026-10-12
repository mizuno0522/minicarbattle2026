#!/bin/bash
# 待機起動 + 発進待ちの常駐。usage: arm.sh <start_lane 1|2|3> [race.launch.py の追加引数]
# 発進は go.sh (go ファイルを作るだけ)。1 周してスタート付近で止まり、また待つ。途中で止めるのは touch go.stop
S="$(cd "$(dirname "$0")" && pwd)"
bash $S/stop_all.sh >/dev/null 2>&1
bash $S/standby.sh "$@"
source /opt/ros/humble/setup.bash; source /home/jetson/ros_ws/install/setup.bash
export PYTHONNOUSERSITE=1
nohup python3 -u $S/run_watch.py 240 --armed >> $S/armed.log 2>&1 &
