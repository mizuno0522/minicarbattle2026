#!/bin/bash
# 録画 1 本を「外周の外の点を除く」設定で机上再生する。usage: replay_set3.sh <bag> <開始オフセット秒> <再生秒> <頭> [H I J K ...]
B=$1; OFF=$2; DUR=$3; P=$4; shift 4; H="$(cd "$(dirname "$0")" && pwd)"; C="-p use_magnetometer:=false -p match_motion_comp:=true -p scan_latency_s:=0.015 -p match_drop_beyond_m:=0.4"
E5="[7.25,2.08,8.20,2.08, 7.35,3.10,8.25,3.10, 7.10,4.53,8.15,4.53, 6.05,3.25,6.60,3.25, 3.50,3.45,4.15,3.45]"
for k in "$@"; do case $k in
  A) bash $H/replay_fusion2.sh $B ${P}_A 71 $OFF $DUR rec -p use_magnetometer:=false -p match_motion_comp:=false -p scan_latency_s:=0.11;;
  H) bash $H/replay_fusion2.sh $B ${P}_H 71 $OFF $DUR esc $C;;
  I) bash $H/replay_fusion2.sh $B ${P}_I 71 $OFF $DUR esc $C -p "match_extra_walls:=$E5";;
  K) bash $H/replay_fusion2.sh $B ${P}_K 71 $OFF $DUR rec $C -p "match_extra_walls:=$E5";;
  L) bash $H/replay_fusion2.sh $B ${P}_L 71 $OFF $DUR rec -p use_magnetometer:=false -p match_motion_comp:=false -p scan_latency_s:=0.11 -p match_drop_beyond_m:=0.4;;
esac; done
echo finished
