#!/bin/bash
# 段 3 のやり直し (強制ブレーキの横加速度の上限 4.0 → 7.0 の後)
D=/home/jetson/ros_ws/scratchpad/sim_real1012
export RUN=run_f.sh FARGS='-p enable:=true -p pitch_deg:=0.7 -p roll_deg:=0.0 -p height_m:=0.08' ROUTE=outer_u2
export SPD='real_fwd_gain:=12.0 real_fwd_offset:=0.060 rpm_model_fwd_gain:=9.0 rpm_model_fwd_offset:=0.060'
export EXTRA='ff_gain:=0.0833 ff_offset:=0.060 rpm_model_kind:=esc rpm_model_esc_gain:=12.0 match_along_min_gain:=0.0005 obs_spin_max_s:=0.0 obs_min_ratio_nowheel:=0.0 lap_length_m:=38.693'
NEED=10 STAGES=3 TAG=qz3b bash $D/q10r.sh
echo FINAL3DONE >> $D/qz3b.log
