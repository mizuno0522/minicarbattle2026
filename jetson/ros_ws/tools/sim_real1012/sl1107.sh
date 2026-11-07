#!/bin/bash
# 11/7 夕: 今の舵の表 (vehicle m05real = 10/30 較正、舵いっぱい 左 1.34・右 1.24 1/m) で近道 scg_r085 を通れるか。sim のみ
D=/home/jetson/ros_ws/scratchpad/sim_real1012
export MINICAR_SLOPE_GAP=6.35,7.35
export MINICAR_EXTRA_WALLS=7.25,2.08,8.20,2.08,7.35,3.10,8.25,3.10,7.10,4.53,8.15,4.53,3.50,3.45,4.15,3.45
SPD="real_fwd_gain:=9.0 real_fwd_offset:=0.045 rpm_model_fwd_gain:=9.0 rpm_model_fwd_offset:=0.045"
for i in 1 2; do
  for V in 1.5 3.0; do
    MT=$(python3 -c "print(round(min(0.38,max(0.16,1.3*$V/9.0+0.045)),3))")
    t=sl7_v${V}_$i
    bash $D/run.sh $t 3 150 vehicle:=m05l2120 route_name:=scg_r085 lap_length_m:=27.955 v_max:=$V rpm_model_max_throttle:=$MT $SPD > $D/out_$t.txt 2>&1
    echo "$(date +%H:%M) $t $(python3 -c "import json;d=json.load(open('$D/res_$t.json'));print('完走',d['completed'],d['total_time_s'],d['lap_times'],'救済',d['rescues'],'壁',d['wall_hits'],'接触',d['body_contacts'],'すき間',d['body_clear_min_m'],d['body_contact_xy'][:3])" 2>&1)" >> $D/sl1107.log
  done
done
echo DONE >> $D/sl1107.log
