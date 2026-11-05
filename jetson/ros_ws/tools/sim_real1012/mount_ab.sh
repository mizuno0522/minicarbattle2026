#!/bin/bash
# 11/4: LiDAR は実測で前後輪の中点から 0.19 m 前 (ユーザー実測)。sim の車の LiDAR を 0.19 に置き、
#   A = 融合 0.0 (いまの実機の設定) / B = 融合 0.19 を v2.0・v3.0 × N 本で比べる。終わったら fusion.yaml を 0.0 に戻す
D=/home/jetson/ros_ws/scratchpad/sim_real1012
FY=/home/jetson/ros_ws/src/minicar_fusion/config/fusion.yaml
while ! grep -q ALLDONE_Q4 $D/pre1106.log; do sleep 30; done
SPD="real_fwd_gain:=9.0 real_fwd_offset:=0.045 rpm_model_fwd_gain:=9.0 rpm_model_fwd_offset:=0.045"
setm() { sed -i "s/^    lidar_mount_x_m: .*/    lidar_mount_x_m: $1/" $FY; }
trap 'setm 0.0' EXIT
N=${N:-5}
for i in $(seq 1 $N); do
  for c in A2 B2 A3 B3; do
    case $c in A*) setm 0.0;; B*) setm 0.19;; esac
    case $c in *3) V=3.0; MT=0.38;; *2) V=2.0; MT=0.334;; esac
    t=mt_${c}_$i
    bash $D/run.sh $t 3 150 route_name:=outer_u v_max:=$V rpm_model_max_throttle:=$MT lidar_mount_x_m:=0.19 $SPD > $D/out_$t.txt 2>&1
    echo "$(date +%H:%M) $t aeb=$(grep -c '強制ブレーキ' $D/launch_$t.log) $(python3 -c "import json;d=json.load(open('$D/res_$t.json'));print(d['completed'],d['total_time_s'],'res',d['rescues'],'wall',d['wall_hits'],'bclr',d['body_clear_min_m'],'ref95',d['ref_err_p95'])" 2>&1)"
  done
done
setm 0.0; grep -n "^    lidar_mount_x_m" $FY
echo ALLDONE_MT
