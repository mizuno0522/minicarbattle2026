#!/bin/bash
# 録画 1 本を、融合の設定 4 通りで机上再生する。usage: replay_set.sh <bag> <開始オフセット秒> <再生秒> <頭>
B=$1; OFF=$2; DUR=$3; P=$4; H="$(cd "$(dirname "$0")" && pwd)"; C="-p use_magnetometer:=false"
bash $H/replay_fusion2.sh $B ${P}_A 71 $OFF $DUR rec $C -p match_motion_comp:=false -p scan_latency_s:=0.11
bash $H/replay_fusion2.sh $B ${P}_B 71 $OFF $DUR esc $C -p match_motion_comp:=false -p scan_latency_s:=0.11
bash $H/replay_fusion2.sh $B ${P}_C 71 $OFF $DUR esc $C -p match_motion_comp:=true -p scan_latency_s:=0.015
bash $H/replay_fusion2.sh $B ${P}_D 71 $OFF $DUR esc $C -p match_motion_comp:=true -p scan_latency_s:=0.015 -p match_min_inlier:=0.6 -p match_along_min_gain:=0.0005
echo finished
