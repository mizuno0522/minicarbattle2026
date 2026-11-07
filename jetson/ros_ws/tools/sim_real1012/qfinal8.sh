#!/bin/bash
# ✎ 11/8 2:2x 再位置決めの飛びを走った距離で制限 (reloc_jump_base_m 0.5・per_m 0.2、sensor_fusion の既定) を入れてやり直し
# 11/8 1:4x: もう一度 v3 → v2 → v1 を 10 本連続 (救済・強制ブレーキ・壁・接触・スタック 0)。
#   qmg3 (obs_match_gain 0 の A/B) が 3 本連続で通れば 0、だめなら従来の 0.3 で
D=/home/jetson/ros_ws/scratchpad/sim_real1012
MG=0.0
echo "$(date +%H:%M) obs_match_gain = $MG で確かめる" >> $D/qt3.log
export RUN=run_f.sh FARGS='-p enable:=true -p pitch_deg:=0.7 -p roll_deg:=0.0 -p height_m:=0.08' ROUTE=outer_u2
export SPD='real_fwd_gain:=12.0 real_fwd_offset:=0.060 rpm_model_fwd_gain:=9.0 rpm_model_fwd_offset:=0.060'
export EXTRA="ff_gain:=0.0833 ff_offset:=0.060 rpm_model_kind:=esc rpm_model_esc_gain:=12.0 match_along_min_gain:=0.0005 obs_spin_max_s:=0.0 obs_min_ratio_nowheel:=0.0 lap_length_m:=38.693 wheel_speed_window_s:=0.0 obs_match_gain:=$MG"
unset TUNE
for st in 3 2 1; do NEED=10 STAGES="$st" TAG=qt$st bash $D/q10r.sh; done
echo FINALDONE >> $D/qt1.log
