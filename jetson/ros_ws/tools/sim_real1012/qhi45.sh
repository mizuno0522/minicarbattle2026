#!/bin/bash
# ✎ 11/8 6:4x 段 4.5: スロットル上限 0.44 (4.56 m/s)・見積もりの上限 4.8・sim の車の最高速 5.0 (仮)
# 11/8 4:0x: 時間が余ったときの挑戦用 段 3.5 (v 3.5)・段 4 (v 4.0) を 10 本連続で確かめる。最終構成 + 速さの頭打ちを上げる
#   スロットル上限 0.42 (実機の式 12×(0.42−0.060)=4.32 m/s)・見積もりの上限 4.3・sim の車の最高速 4.5 (⚠️ 実機の最高速は未測定)
D=/home/jetson/ros_ws/scratchpad/sim_real1012
export ROS_DOMAIN_ID=61 FARGS='-p enable:=true -p pitch_deg:=0.7 -p roll_deg:=0.0 -p height_m:=0.08'
SPD="real_fwd_gain:=12.0 real_fwd_offset:=0.060 rpm_model_fwd_gain:=9.0 rpm_model_fwd_offset:=0.060 real_v_max:=5.0 rpm_model_v_max:=4.8"
TILT='lidar_height_m:=0.08 lidar_pitch_deg:=0.7 lidar_roll_deg:=0.0 lidar_pitch_per_decel_deg:=0.2 lidar_vib_deg:=0.25'
EXTRA='ff_gain:=0.0833 ff_offset:=0.060 rpm_model_kind:=esc rpm_model_esc_gain:=12.0 match_along_min_gain:=0.0005 obs_spin_max_s:=0.0 obs_min_ratio_nowheel:=0.0 lap_length_m:=38.693 wheel_speed_window_s:=0.0 obs_match_gain:=0.0'
for V in 4.5; do
  ok=0; n=0; TAG=qhi${V/./}; LOG=$D/$TAG.log
  while [ $ok -lt ${NEED:-10} ]; do
    n=$((n+1)); t=${TAG}_$n
    bash $D/run_f.sh $t 3 150 route_name:=outer_u2 v_max:=$V rpm_model_max_throttle:=0.44 $SPD $TILT $EXTRA > $D/out_$t.txt 2>&1
    aeb=$(grep -c '強制ブレーキ' $D/launch_$t.log); osc=$(grep -c 'スタック検出' $D/launch_$t.log)
    r=$(python3 -c "
import json;d=json.load(open('$D/res_$t.json'))
good=d['completed'] and d['rescues']==0 and d['wall_hits']==0 and (d.get('body_contacts') or 0)==0 and $aeb==0 and $osc==0
print(('OK' if good else 'NG'), d['completed'], d['total_time_s'], d['lap_times'], '救済', d['rescues'], '壁', d['wall_hits'], '接触', d.get('body_contacts'), 'すき間', d['body_clear_min_m'], d.get('body_contact_xy',[])[:2])" 2>&1)
    echo "$(date +%H:%M) $t v$V aeb=$aeb stuck=$osc $r" >> $LOG
    if [ "${r%% *}" = OK ]; then ok=$((ok+1)); else echo "$(date +%H:%M) ★ v$V で失敗 ($ok 本連続の後)" >> $LOG; break; fi
  done
  [ $ok -ge ${NEED:-10} ] && echo "$(date +%H:%M) ★ v$V: 10 本連続で成功" >> $LOG
done
echo HIDONE >> $D/qhi45.log
