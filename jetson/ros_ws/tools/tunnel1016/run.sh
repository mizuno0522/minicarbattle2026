#!/bin/bash
# 10/16 午後: 今の src・fusion.yaml の既定 (照合の直し 4 点込み) と standby.sh の起動引数で、実機 10/12 の録画 4 本を机上再生する。
# CUR = 今夜の既定 (EST=lag、録画の車輪の距離そのまま)、ESC = EST=esc、OLD = 10/12 当日の設定 (直し無し、比較用)
R=/home/jetson/ros_ws/scratchpad/realcar_run; O=/home/jetson/ros_ws/scratchpad/tunnel1016
CUR="-p use_magnetometer:=false -p scan_latency_s:=0.015"
OLD="-p use_magnetometer:=false -p match_motion_comp:=false -p scan_latency_s:=0.11 -p match_drop_beyond_m:=0.0 -p match_extra_walls:=[0.0]"
for bo in 162411:166 163100:85 161652:283 160905:135; do b=${bo%:*}; off=${bo#*:}; B=/home/jetson/bags/20261012_${b}_qualify
  bash $R/replay_fusion2.sh $B ../tunnel1016/r${b}_CUR 71 $off 75 rec $CUR
  bash $R/replay_fusion2.sh $B ../tunnel1016/r${b}_ESC 71 $off 75 esc $CUR
  bash $R/replay_fusion2.sh $B ../tunnel1016/r${b}_OLD 71 $off 75 rec $OLD
  echo "$(date +%T) $b done"
done
echo ALLDONE
