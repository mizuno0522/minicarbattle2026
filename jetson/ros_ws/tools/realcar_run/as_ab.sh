#!/bin/bash
# 11/8: 前後の広い探索 (match_along_search_m) の A/B を今朝の録画で。usage: as_ab.sh
H=/home/jetson/ros_ws/scratchpad/realcar_run; B=$H/b1108c
C="-p wheel_speed_window_s:=0.0 -p match_along_min_gain:=0.0005 -p obs_match_gain:=0.0 -p scan_latency_s:=0.015 -p use_magnetometer:=false"
i=0
for R in "r0948 368 50" "r0956 849 52" "r1001 1126 60" "r0959 1013 45"; do
  set -- $R; i=$((i+1))
  bash $H/replay_fusion2.sh $B as_base_$1 $((60+i*2)) $2 $3 rec $C &
  bash $H/replay_fusion2.sh $B as_on_$1 $((61+i*2)) $2 $3 rec $C -p match_along_search_m:=1.5 &
  wait
done
echo ALLDONE
