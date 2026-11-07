#!/bin/bash
# 11/7 夜: 修正後の構成で、段ごとに 10 本連続の成功を確かめる (成功 = 完走・救済 0・壁 0・接触 0・強制ブレーキ 0・スタック検出 0)。
#   失敗したらその段はそこで止める (直してからやり直す)。usage: STAGES="1 2 3" EXTRA="..." TAG=q10 bash q10.sh
D=/home/jetson/ros_ws/scratchpad/sim_real1012
export ROS_DOMAIN_ID=61 FARGS="${FARGS:--p enable:=false}"
SPD=${SPD:-"real_fwd_gain:=12.0 real_fwd_offset:=0.045 rpm_model_fwd_gain:=9.0 rpm_model_fwd_offset:=0.045"}
TILT="lidar_height_m:=0.08 lidar_pitch_deg:=${PITCH:-0.7} lidar_roll_deg:=0.0 lidar_pitch_per_decel_deg:=${PDEC:-0.2} lidar_vib_deg:=${VIB:-0.25}"
TAG=${TAG:-q10}; LOG=$D/$TAG.log; NEED=${NEED:-10}
for c in ${STAGES:-1 2 3}; do
  case $c in 1) V=1.0; MT=0.189; TO=200;; 2) V=2.0; MT=0.334; TO=150;; 3) V=3.0; MT=0.38; TO=150;; esac
  ok=0; n=0
  while [ $ok -lt $NEED ]; do
    n=$((n+1)); t=${TAG}_v${c}_$n
    bash $D/${RUN:-run_d.sh} $t 3 $TO route_name:=${ROUTE:-outer_u} v_max:=$V rpm_model_max_throttle:=$MT $SPD $TILT $EXTRA > $D/out_$t.txt 2>&1
    aeb=$(grep -c '強制ブレーキ' $D/launch_$t.log); osc=$(grep -c 'スタック検出' $D/launch_$t.log)
    r=$(python3 -c "
import json;d=json.load(open('$D/res_$t.json'))
good=d['completed'] and d['rescues']==0 and d['wall_hits']==0 and (d.get('body_contacts') or 0)==0 and $aeb==0 and $osc==0
print(('OK' if good else 'NG'), d['completed'], d['total_time_s'], d['lap_times'], '救済', d['rescues'], '壁', d['wall_hits'], '接触', d.get('body_contacts'), 'すき間', d['body_clear_min_m'], d.get('body_contact_xy',[])[:2])" 2>&1)
    echo "$(date +%H:%M) $t aeb=$aeb stuck=$osc $r" >> $LOG
    if [ "${r%% *}" = OK ]; then ok=$((ok+1)); else echo "$(date +%H:%M) ★ 段 $c で失敗 ($ok 本連続の後) → この段は止める" >> $LOG; break; fi
  done
  [ $ok -ge $NEED ] && echo "$(date +%H:%M) ★ 段 $c: $NEED 本連続で成功 (計 $n 本)" >> $LOG
done
echo ALLDONE >> $LOG
