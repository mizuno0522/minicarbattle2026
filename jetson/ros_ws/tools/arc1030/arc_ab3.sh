#!/bin/bash
# 10/30: 速度の式を実機 10/29 (9.0x(thr-0.045)) に合わせ、前方制限 (front_arc) と衝突の閾値 (判定E) を各 10 本で比べる。
#   A=従来の帯 B=弧、C=従来の帯+閾値 20 (旧)。末尾の数字が v_max。終わったら yaml を front_arc true・閾値 15 に戻す
D=/home/jetson/ros_ws/scratchpad/sim_real1012
YC=/home/jetson/ros_ws/src/minicar_control/config/vehicle_m05real.yaml
YB=/home/jetson/ros_ws/src/minicar_behavior/config/vehicle_m05real.yaml
set_arc() { sed -i "s/^    front_arc: .*/    front_arc: $1/" $YC; }
set_th() { sed -i "s/^    collision_accel_th: .*/    collision_accel_th: $1/" $YB; }
SPD="real_fwd_gain:=9.0 real_fwd_offset:=0.045 rpm_model_fwd_gain:=9.0 rpm_model_fwd_offset:=0.045"
N=${N:-10}
for i in $(seq 1 $N); do
  for c in A3 B3 C3 A2 B2; do
    case $c in A*) set_arc false; set_th 15.0;; B*) set_arc true; set_th 15.0;; C*) set_arc false; set_th 20.0;; esac
    case $c in *3) V=3.0; MT=0.38;; *2) V=2.0; MT=0.334;; esac
    t=s${c}_$i
    bash $D/run.sh $t 3 150 route_name:=outer_u v_max:=$V rpm_model_max_throttle:=$MT $SPD > $D/out_$t.txt 2>&1
    echo "$t aeb=$(grep -c '強制ブレーキ' $D/launch_$t.log) coll=$(grep -c '衝突検出' $D/launch_$t.log) $(python3 -c "import json;d=json.load(open('$D/res_$t.json'));print(d['completed'],d['total_time_s'],'res',d['rescues'],'wall',d['wall_hits'],'wfrac',d['wall_contact_frac'])" 2>&1)"
  done
done
set_arc true; set_th 15.0
grep -n "front_arc:\|collision_accel_th:" $YC $YB
echo ALLDONE3
