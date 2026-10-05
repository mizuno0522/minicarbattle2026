#!/bin/bash
# 05:45 になっても錬成が続いていたら止めて、yaml を復元し、途中結果で報告を書く (6:00 までに終える約束)
SW=/home/jetson/ros_ws/scratchpad/sweep
now=$(date +%s); target=$(date -d 'tomorrow 05:45' +%s)
sleep $(( target - now ))
if pgrep -f 'sweep/overnight.py' > /dev/null; then
  echo "$(date +%H:%M:%S) watchdog: 05:45 到達。途中で停止する" >> $SW/overnight.log
  pkill -f 'sweep/overnight.py'; sleep 3
  pkill -f 'scripts/benchmark.py'; pkill -f 'bench_eval.py'; sleep 2
  P=$("$(dirname "$0")/../own_stack_pids.sh"); [ -n "$P" ] && kill $P; sleep 2   # このワークスペースのものだけ (同じ PC の jetracer_sim を止めない)
  cp $SW/planning.yaml.overnight.bak /home/jetson/ros_ws/src/minicar_planning/config/planning.yaml
  cd /home/jetson/ros_ws && python3 $SW/overnight_report.py > /dev/null 2>&1
  echo "$(date +%H:%M:%S) watchdog: yaml 復元・途中結果で overnight_report.md を生成。WATCHDOG_STOPPED" >> $SW/overnight.log
fi
