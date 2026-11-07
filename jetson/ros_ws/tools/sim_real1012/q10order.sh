#!/bin/bash
# 11/7 夜: 最終構成で v3 → v2 → v1 の順に 10 本連続 (v1 は 7 本連続のあとの残り 3 本)
D=/home/jetson/ros_ws/scratchpad/sim_real1012
export RUN=run_f.sh FARGS='-p enable:=true -p pitch_deg:=0.7 -p roll_deg:=0.0 -p height_m:=0.08'
export EXTRA='ff_gain:=0.0833 ff_offset:=0.045 rpm_model_kind:=esc rpm_model_esc_gain:=12.0 match_along_min_gain:=0.0005 obs_spin_max_s:=0.0 obs_min_ratio_nowheel:=0.0'
NEED=10 STAGES='3' TAG=q10f3 bash $D/q10.sh
NEED=10 STAGES='2' TAG=q10f2 bash $D/q10.sh
NEED=3 STAGES='1' TAG=q10f1b bash $D/q10.sh
echo ORDERDONE >> $D/q10f1b.log
