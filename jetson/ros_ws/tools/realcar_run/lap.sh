#!/bin/bash
# 置いた位置を 1 秒確かめて発進し、止まるまで追う (スタックは arm.sh で待機済みのこと)
S="$(cd "$(dirname "$0")" && pwd)"; cd $S
source /opt/ros/humble/setup.bash; source /home/jetson/ros_ws/install/setup.bash; source /home/jetson/ros_ws/scratchpad/realcar_run/car_env.sh; export PYTHONNOUSERSITE=1
python3 place_chk.py || { echo "発進しない"; exit 1; }
L0=$(wc -l < armed.log); bash go.sh; n=0
until tail -n +$((L0+1)) armed.log | grep -q '^停止' || [ $n -ge 90 ]; do n=$((n+1)); python3 -c 'import time; time.sleep(1)'; done
tail -n +$((L0+1)) armed.log
grep -a 'スタック\|下がった\|後ろにつく\|再位置決め\|no_progress\|oscillation' race_run.log | cut -c40-190 | tail -8
