#!/bin/bash
# 10/30 舵の表の A/B。A=MPPI と path_follow が従来の比例 (steer_scale 3.4)、B=表。sim の車はどちらも実測の表。
# 速度の式は実機 10/29 (9.0x(thr-0.045))。終わったら planning の yaml を表の版に戻す
D=/home/jetson/ros_ws/scratchpad/sim_real1012; S=/home/jetson/ros_ws/scratchpad/steer_cal1030
P=/home/jetson/ros_ws/src/minicar_planning/config/vehicle_m05real.yaml
SPD="real_fwd_gain:=9.0 real_fwd_offset:=0.045 rpm_model_fwd_gain:=9.0 rpm_model_fwd_offset:=0.045"
N=${N:-10}; CONDS=${CONDS:-"A3 B3 A2 B2"}
for i in $(seq ${I0:-1} $N); do
  for c in $CONDS; do
    case $c in A*) cp $S/planning_prop.yaml $P;; B*) cp $S/planning_table.yaml $P;; esac
    case $c in *3) V=3.0; MT=0.38;; *2) V=2.0; MT=0.334;; esac
    t=t${c}_$i
    bash $D/run.sh $t 3 150 route_name:=outer_u v_max:=$V rpm_model_max_throttle:=$MT $SPD > $D/out_$t.txt 2>&1
    echo "$t map=$(grep -c '舵は表で指令に直す' $D/launch_$t.log) aeb=$(grep -c '強制ブレーキ' $D/launch_$t.log) coll=$(grep -c '衝突検出' $D/launch_$t.log) $(python3 -c "import json;d=json.load(open('$D/res_$t.json'));print(d['completed'],d['total_time_s'],'res',d['rescues'],'wall',d['wall_hits'],'bclr',d['body_clear_min_m'],'jit',d['steer_jitter'],'yj',d['yawrate_jitter'],'ref95',d['ref_err_p95'])" 2>&1)"
  done
done
cp $S/planning_table.yaml $P
echo ALLDONE_ST
