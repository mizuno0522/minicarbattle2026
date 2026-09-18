#!/bin/bash
# 予選 ⑤仕切りあり の再評価をひと晩で回す。
#   nohup setsid bash tools/sweep/night2_all.sh > /dev/null 2>&1 &
#   bash tools/sweep/night2_all.sh C      # 一部の Phase だけ
cd /home/jetson/ros_ws
source install/setup.bash
export PYTHONNOUSERSITE=1
for ph in ${@:-A N S B C}; do
  python3 tools/sweep/night2.py $ph >> scratchpad/sweep/night2.log 2>&1
done
echo "$(date +%T) NIGHT2_ALL_DONE" >> scratchpad/sweep/night2.log
