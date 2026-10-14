#!/bin/bash
# 録画 1 本を、照合の地図に壁を足した設定で机上再生する。usage: replay_set2.sh <bag> <開始オフセット秒> <再生秒> <頭>
B=$1; OFF=$2; DUR=$3; P=$4; H="$(cd "$(dirname "$0")" && pwd)"; C="-p use_magnetometer:=false -p match_motion_comp:=true -p scan_latency_s:=0.015"
EX="[7.25,2.08,8.20,2.08, 7.35,3.10,8.25,3.10, 7.10,4.53,8.15,4.53, 6.05,3.25,6.60,3.25, 3.50,3.45,4.15,3.45]"
bash $H/replay_fusion2.sh $B ${P}_E 71 $OFF $DUR esc $C -p "match_extra_walls:=$EX"
bash $H/replay_fusion2.sh $B ${P}_F 71 $OFF $DUR esc $C -p "match_extra_walls:=$EX" -p match_min_inlier:=0.6 -p match_along_min_gain:=0.0005
bash $H/replay_fusion2.sh $B ${P}_G 71 $OFF $DUR rec $C -p "match_extra_walls:=$EX"
echo finished
