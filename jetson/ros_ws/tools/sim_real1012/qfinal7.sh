#!/bin/bash
# 11/8 1:4x: もう一度 v3 → v2 → v1 を 10 本連続 (救済・強制ブレーキ・壁・接触・スタック 0)。
#   qmg3 (obs_match_gain 0 の A/B) が 3 本連続で通れば 0、だめなら従来の 0.3 で
D=/home/jetson/ros_ws/scratchpad/sim_real1012
MG=0.3; grep -q '段 3: 3 本連続で成功' $D/qmg3.log && MG=0.0
echo "$(date +%H:%M) obs_match_gain = $MG で確かめる" >> $D/qu3.log
export RUN=run_f.sh FARGS='-p enable:=true -p pitch_deg:=0.7 -p roll_deg:=0.0 -p height_m:=0.08' ROUTE=outer_u2
export SPD='real_fwd_gain:=12.0 real_fwd_offset:=0.060 rpm_model_fwd_gain:=9.0 rpm_model_fwd_offset:=0.060'
export EXTRA="ff_gain:=0.0833 ff_offset:=0.060 rpm_model_kind:=esc rpm_model_esc_gain:=12.0 match_along_min_gain:=0.0005 obs_spin_max_s:=0.0 obs_min_ratio_nowheel:=0.0 lap_length_m:=38.693 wheel_speed_window_s:=0.0 obs_match_gain:=$MG"
unset TUNE
for st in 3 2 1; do NEED=10 STAGES="$st" TAG=qu$st bash $D/q10r.sh; done
echo FINALDONE >> $D/qu1.log
