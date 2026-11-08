#!/bin/bash
H=/home/jetson/ros_ws/scratchpad/realcar_run; B=$H/b1108c
C="-p wheel_speed_window_s:=0.0 -p match_along_min_gain:=0.0005 -p obs_match_gain:=0.0 -p scan_latency_s:=0.015 -p use_magnetometer:=false"
for V in "xn [0.0]" "x3 [7.10,4.53,8.15,4.53,6.05,3.25,6.60,3.25,3.50,3.45,4.15,3.45]"; do
  set -- $V; N=$1; X=$2; i=0
  for R in "r0948 368 50" "r0956 849 52" "r1001 1126 60" "r0959 1013 45"; do
    set -- $R; i=$((i+1))
    bash $H/replay_fusion2.sh $B ${N}_$1 $((80+i)) $2 $3 rec $C -p "match_extra_walls:=$X" &
  done; wait
done; echo ALLDONE
