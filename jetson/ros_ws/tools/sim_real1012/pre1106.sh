#!/bin/bash
# 11/4 試走会前の回帰 + Jetson の負荷試験: いまのコード (5d91a5a と同じ) で outer_u 3 周を v1.0 / 2.0 / 3.0 × N 本。速度の式は実機 10/29
D=/home/jetson/ros_ws/scratchpad/sim_real1012
SPD="real_fwd_gain:=9.0 real_fwd_offset:=0.045 rpm_model_fwd_gain:=9.0 rpm_model_fwd_offset:=0.045"
N=${N:-6}
for i in $(seq ${START:-1} $N); do
  for c in 1 2 3; do
    case $c in 1) V=1.0; MT=0.189; TO=200;; 2) V=2.0; MT=0.334; TO=150;; 3) V=3.0; MT=0.38; TO=150;; esac
    t=q4_v${c}_$i
    bash $D/run.sh $t 3 $TO route_name:=outer_u v_max:=$V rpm_model_max_throttle:=$MT $SPD > $D/out_$t.txt 2>&1
    echo "$(date +%H:%M) $t aeb=$(grep -c '強制ブレーキ' $D/launch_$t.log) coll=$(grep -c '衝突検出' $D/launch_$t.log) $(python3 -c "import json;d=json.load(open('$D/res_$t.json'));print(d['completed'],d['total_time_s'],'res',d['rescues'],'wall',d['wall_hits'],'bclr',d['body_clear_min_m'],'p95ms',d['mppi_solve_p95_ms'])" 2>&1)"
  done
done
echo ALLDONE_Q4
