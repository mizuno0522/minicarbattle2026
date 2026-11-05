#!/bin/bash
# 11/4 夜: いまの LiDAR の台の傾きを sim に入れた A/B。M = 速度の式を実機 10/29 に合わせた版、T = M + 傾き
# ★ run.sh は own_stack_pids.sh で実機の arduino_bridge も kill -9 する。ドメイン 61 で走らせる。
D=/home/jetson/ros_ws/scratchpad/sim_real1012
export ROS_DOMAIN_ID=61
SPD="real_fwd_gain:=12.0 real_fwd_offset:=0.045 rpm_model_fwd_gain:=9.0 rpm_model_fwd_offset:=0.045"
TILT="lidar_height_m:=0.08 lidar_pitch_deg:=0.93 lidar_roll_deg:=0.5 lidar_pitch_per_decel_deg:=0.2 lidar_vib_deg:=0.25"
N=${N:-3}
for i in $(seq ${START:-1} $N); do
  for c in 1 2 3; do
    case $c in 1) V=1.0; MT=0.189; TO=200;; 2) V=2.0; MT=0.334; TO=150;; 3) V=3.0; MT=0.38; TO=150;; esac
    for var in M T; do
      t=tilt_${var}_v${c}_$i; X=""; [ $var = T ] && X="$TILT"
      bash $D/run.sh $t 3 $TO route_name:=outer_u v_max:=$V rpm_model_max_throttle:=$MT $SPD $X > $D/out_$t.txt 2>&1
      echo "$(date +%H:%M) $t aeb=$(grep -c '強制ブレーキ' $D/launch_$t.log) coll=$(grep -c '衝突検出' $D/launch_$t.log) doubt=$(grep -c '疑わし' $D/launch_$t.log) $(python3 -c "import json;d=json.load(open('$D/res_$t.json'));print(d['completed'],d['total_time_s'],'res',d['rescues'],'wall',d['wall_hits'],'bclr',d['body_clear_min_m'],'p95ms',d['mppi_solve_p95_ms'])" 2>&1)"
    done
  done
done
echo ALLDONE_TILT
