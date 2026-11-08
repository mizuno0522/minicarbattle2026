#!/bin/bash
# 11/8 昼: 本番の構成 (再位置決めの直し + front_along 0.5) で v3/v2 を速さのずれ 10.2/12.0/13.8 で
D=/home/jetson/ros_ws/scratchpad/sim_real1012; export ROS_DOMAIN_ID=61
export FARGS='-p enable:=true -p pitch_deg:=0.7 -p roll_deg:=0.0 -p height_m:=0.08'
TILT="lidar_height_m:=0.08 lidar_pitch_deg:=0.7 lidar_roll_deg:=0.0 lidar_pitch_per_decel_deg:=0.2 lidar_vib_deg:=0.25"
BASE="ff_gain:=0.0833 ff_offset:=0.060 rpm_model_kind:=esc rpm_model_esc_gain:=${ESTG:-12.0} match_along_min_gain:=0.0005 obs_spin_max_s:=0.0 obs_min_ratio_nowheel:=0.0 lap_length_m:=38.693 wheel_speed_window_s:=0.0 obs_match_gain:=0.0 front_along_gain:=${FAG:-0.5}"
LOG=$D/${LOGN:-qf9}.log
for n in $(seq ${N:-4}); do for V in ${VS:-3 2}; do for G in ${GS:-10.2 12.0 13.8}; do
  case $V in 2) VM=2.0; MT=0.334; HX="";; 3) VM=3.0; MT=0.38; HX="";; 35) VM=3.5; MT=0.42; HX="real_v_max:=4.5 rpm_model_v_max:=4.3";; esac
  t=${LOGN:-qf9}_v${V}_g${G}_$n
  bash $D/run_f.sh $t 3 150 route_name:=outer_u2 v_max:=$VM rpm_model_max_throttle:=$MT real_fwd_gain:=$G real_fwd_offset:=0.060 rpm_model_fwd_gain:=9.0 rpm_model_fwd_offset:=0.060 $TILT $BASE $HX > $D/out_$t.txt 2>&1
  aeb=$(grep -c '強制ブレーキ' $D/launch_$t.log); osc=$(grep -c 'スタック検出' $D/launch_$t.log)
  r=$(python3 -c "
import json;d=json.load(open('$D/res_$t.json'))
print(d['completed'], d['total_time_s'], '救済', d['rescues'], '壁', d['wall_hits'], '接触', d.get('body_contacts'), 'すき間', d['body_clear_min_m'], d.get('body_contact_xy',[])[:2])" 2>&1)
  echo "$(date +%H:%M) $t aeb=$aeb stuck=$osc $r" >> $LOG
done; done; done
echo ALLDONE >> $LOG
