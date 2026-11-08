#!/bin/bash
# 11/8 昼: 実機の「速さの見積もりのずれ」を sim で。車の実ゲイン G を見積もり 12.0 からずらし、v3.0 で 前後の広い探索 なし/あり。
D=/home/jetson/ros_ws/scratchpad/sim_real1012; export ROS_DOMAIN_ID=61
export FARGS='-p enable:=true -p pitch_deg:=0.7 -p roll_deg:=0.0 -p height_m:=0.08'
TILT="lidar_height_m:=0.08 lidar_pitch_deg:=0.7 lidar_roll_deg:=0.0 lidar_pitch_per_decel_deg:=0.2 lidar_vib_deg:=0.25"
BASE="ff_gain:=0.0833 ff_offset:=0.060 rpm_model_kind:=esc rpm_model_esc_gain:=12.0 match_along_min_gain:=0.0005 obs_spin_max_s:=0.0 obs_min_ratio_nowheel:=0.0 lap_length_m:=38.693 wheel_speed_window_s:=0.0 obs_match_gain:=0.0"
LOG=$D/${LOGN:-qmis}.log
for n in 1 2 3; do for G in ${GS:-13.8 10.2}; do for AS in ${ASS:-0 1}; do
  t=${LOGN:-qmis}_g${G}_as${AS}_$n; X=""; [ $AS = 1 ] && X="match_along_search_m:=1.5"; [ $AS = 2 ] && X="front_along_gain:=0.5"
  bash $D/run_f.sh $t 3 150 route_name:=outer_u2 v_max:=3.0 rpm_model_max_throttle:=0.38 real_fwd_gain:=$G real_fwd_offset:=0.060 rpm_model_fwd_gain:=9.0 rpm_model_fwd_offset:=0.060 $TILT $BASE $X > $D/out_$t.txt 2>&1
  aeb=$(grep -c '強制ブレーキ' $D/launch_$t.log); osc=$(grep -c 'スタック検出' $D/launch_$t.log)
  r=$(python3 -c "
import json;d=json.load(open('$D/res_$t.json'))
print(d['completed'], d['total_time_s'], d['lap_times'], '救済', d['rescues'], '壁', d['wall_hits'], '接触', d.get('body_contacts'), 'すき間', d['body_clear_min_m'], d.get('body_contact_xy',[])[:2])" 2>&1)
  echo "$(date +%H:%M) $t aeb=$aeb stuck=$osc $r" >> $LOG
done; done; done
echo ALLDONE >> $LOG
