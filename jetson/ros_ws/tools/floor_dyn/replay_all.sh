#!/bin/bash
# 昨日までの録画を全部、床フィルタに通す (3 並列・nice 19)
cd "$(dirname "$0")"; source /opt/ros/humble/setup.bash
for p in part_00 part_01 part_02; do
  nice -n 19 python3 replay_floor.py $(cat $p) > replay_all_$p.log 2>&1 &
done
wait; echo ALLDONE_REPLAY
