#!/bin/bash
# 11/4 夜: 前方の強制ブレーキを早める案の sim A/B (実機は動かさない)。
#   base: front_aeb_margin_mps 0.2・front_stop_distance_m 0.18 (いま)
#   new : front_aeb_margin_mps 0.05・front_stop_distance_m 0.24 (先端は LiDAR の 0.06 m 前 → 先端で 0.18 m)
# 速度の式は実機 10/29 (pre1106.sh と同じ)。v2.0 / v3.0 × N 本、base と new を交互。
# ★ run.sh は own_stack_pids.sh で実機の arduino_bridge も kill -9 する。ドメインは 61 で走らせる。
D=/home/jetson/ros_ws/scratchpad/sim_real1012
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID_SIM:-61}
SPD="real_fwd_gain:=9.0 real_fwd_offset:=0.045 rpm_model_fwd_gain:=9.0 rpm_model_fwd_offset:=0.045"
N=${N:-4}
for i in $(seq ${START:-1} $N); do
  for c in 2 3; do
    case $c in 2) V=2.0; MT=0.334; TO=150;; 3) V=3.0; MT=0.38; TO=150;; esac
    for var in base new; do
      t=ab_${var}_v${c}_$i
      if [ $var = new ]; then T="cmd_arbiter.front_aeb_margin_mps=0.05 cmd_arbiter.front_stop_distance_m=0.24"; else T=""; fi
      TUNE="$T" bash $D/run.sh $t 3 $TO route_name:=outer_u v_max:=$V rpm_model_max_throttle:=$MT $SPD > $D/out_$t.txt 2>&1
      echo "$(date +%H:%M) $t aeb=$(grep -c '強制ブレーキ' $D/launch_$t.log) coll=$(grep -c '衝突検出' $D/launch_$t.log) tune=$(grep -c successful $D/launch_$t.tune 2>/dev/null) $(python3 -c "import json;d=json.load(open('$D/res_$t.json'));print(d['completed'],d['total_time_s'],'res',d['rescues'],'wall',d['wall_hits'],'bclr',d['body_clear_min_m'],'p95ms',d['mppi_solve_p95_ms'])" 2>&1)"
    done
  done
done
echo ALLDONE_AB
