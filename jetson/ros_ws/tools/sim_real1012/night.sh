#!/bin/bash
# 10/13 夜: 実機 10/12 の構成の sim を繰り返す。結果は night.log (1 行 1 本)
D=$(cd $(dirname $0) && pwd); L=$D/night.log
echo "== $(date '+%m/%d %H:%M') 開始" >> $L
echo "-- outer_u (10/12 に 55.81 / 55.96 秒の線) x 8" >> $L; bash $D/batch.sh n_u 8 >> $L 2>&1
echo "-- outer (元の線。実機は U ターンで膨らみ 1 周目に後退 2 回・68.5 秒 / 3.4 の段で停止) x 4" >> $L; bash $D/batch.sh n_o 4 route_name:=outer lap_length_m:=37.63 >> $L 2>&1
echo "-- outer_u2 (北東の角を半径 1 m に。実機は未走行) x 6" >> $L; bash $D/batch.sh n_u2 6 route_name:=outer_u2 lap_length_m:=38.69 >> $L 2>&1
echo "== $(date '+%m/%d %H:%M') 終了" >> $L
