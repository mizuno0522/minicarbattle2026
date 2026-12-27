#!/bin/bash
# A1M8 の模擬で予選 3 周。  LOGN=名前 CASES="a1:1 a1:2 raw:1 ust:2" N=1 bash a1sweep.sh
#   a1 = 歪みを直す / raw = 直さない / ust = 従来の LiDAR。: の後ろは v_max
D=/home/jetson/ros_ws/scratchpad/sim_real1012; export ROS_DOMAIN_ID=61
BASE="ff_gain:=0.0833 ff_offset:=0.060 rpm_model_kind:=esc rpm_model_esc_gain:=12.0 match_along_min_gain:=0.0005 obs_spin_max_s:=0.0 obs_min_ratio_nowheel:=0.0 lap_length_m:=38.693 wheel_speed_window_s:=0.0 obs_match_gain:=0.0 front_along_gain:=0.5"
LOG=$D/$LOGN.log
for n in $(seq ${N:-1}); do for c in $CASES; do
  K=${c%%:*}; V=${c#*:}; HX=""; export A1=1 FARGS="-p enable:=true"
  case $K in raw) FARGS="-p enable:=false";; ust) A1="";; esac
  case $V in 1) VM=1.0; MT=0.25; TM=220;; 1.5) VM=1.5; MT=0.292; TM=150;; 2) VM=2.0; MT=0.334; TM=130;; 2.5) VM=2.5; MT=0.36; TM=110;; 3) VM=3.0; MT=0.38; TM=110;; esac
  G=""; [ $K != ust ] && G="health_age_grace_s:=0.17"
  t=${LOGN}_${K}_v${V}_$n
  bash $D/run_a1.sh $t 3 $TM route_name:=outer_u2 v_max:=$VM rpm_model_max_throttle:=$MT real_fwd_gain:=12.0 real_fwd_offset:=0.060 rpm_model_fwd_gain:=9.0 rpm_model_fwd_offset:=0.060 $BASE $G $XA > $D/out_$t.txt 2>&1
  r=$(python3 -c "
import json;d=json.load(open('$D/res_$t.json'))
print(d['completed'], d['total_time_s'], '救済', d['rescues'], '壁', d['wall_hits'], '接触', d.get('body_contacts'), 'すき間', d['body_clear_min_m'], d.get('body_contact_xy',[])[:2])" 2>&1 | tail -1)
  echo "$(date +%H:%M) $t aeb=$(grep -c '強制ブレーキ' $D/launch_$t.log) stuck=$(grep -c 'スタック検出' $D/launch_$t.log) $r" >> $LOG
done; done
echo ALLDONE >> $LOG
