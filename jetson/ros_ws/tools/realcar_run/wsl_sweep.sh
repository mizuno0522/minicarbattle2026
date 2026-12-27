#!/bin/bash
# wsl_sweep.sh <名前:率:上限>...  2 本の録画 (cut_2292/2504) を並列に再生
cd /home/jetson/ros_ws/scratchpad/realcar_run
C="-p wheel_speed_window_s:=0.0 -p match_along_min_gain:=0.0005 -p obs_match_gain:=0.0 -p scan_latency_s:=0.015 -p use_magnetometer:=false -p front_along_gain:=0.5"
k=${K0:-70}; for a in "$@"; do IFS=: read n g c <<< "$a"; for o in 2292 2504; do k=$((k+1)); bash replay_fusion2.sh cut_$o ws_${n}_$o $k 0 64 rec $C -p wheel_scale_learn_gain:=$g -p wheel_scale_corr_max_m:=$c >/dev/null 2>&1 & done; done; wait
