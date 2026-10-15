#!/bin/bash
# 新しい経路の 1 本目用: 次の発進の 1 周目 (低速) が復帰なしで通ったら、その場で速度の段を上げる (1 回だけ)。
# usage: step_up_after_lap1.sh <tune.py の引数...>    例: step_up_after_lap1.sh v=3.0 decel=2.0 ay=5.5
S="$(cd "$(dirname "$0")" && pwd)"; cd "$S"
source /opt/ros/humble/setup.bash; source /home/jetson/ros_ws/install/setup.bash; source /home/jetson/ros_ws/scratchpad/realcar_run/car_env.sh; export PYTHONNOUSERSITE=1
A0=$(wc -l < armed.log); R0=$(wc -l < race_run.log)
for i in $(seq 1 3000); do
  NEW=$(tail -n +$((A0+1)) armed.log)
  if echo "$NEW" | grep -q '^停止'; then echo "$(date +%T) 1 周目の前に停止 → 段は上げない" >> step_up.log; exit 0; fi
  if echo "$NEW" | grep -q 'LAP 1:'; then
    BAD=$(tail -n +$((R0+1)) race_run.log | grep -ac 'スタック検出\|衝突検出\|飛んだ → ')
    if [ "$BAD" -eq 0 ]; then python3 tune.py "$@" >> step_up.log 2>&1; echo "$(date +%T) 1 周目 復帰なし → 段を上げた: $*" >> step_up.log
    else echo "$(date +%T) 1 周目に復帰・衝突・位置の飛びが $BAD 回 → 段は上げない" >> step_up.log; fi
    exit 0
  fi
  sleep 0.2
done
