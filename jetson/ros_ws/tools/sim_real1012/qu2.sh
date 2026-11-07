#!/bin/bash
# 11/7 夜: 北東の角の真因 (outer_u は車の舵の上限を超える) → outer_u2 (北東を R≈1 m の半円・くさびから 0.30 m) を段 2・3 で 3 本ずつ
D=/home/jetson/ros_ws/scratchpad/sim_real1012
export RUN=run_f.sh FARGS='-p enable:=true -p pitch_deg:=0.7 -p roll_deg:=0.0 -p height_m:=0.08' ROUTE=outer_u2
export EXTRA='ff_gain:=0.0833 ff_offset:=0.045 rpm_model_kind:=esc rpm_model_esc_gain:=12.0 match_along_min_gain:=0.0005 obs_spin_max_s:=0.0 obs_min_ratio_nowheel:=0.0 lap_length_m:=38.693'
NEED=3 STAGES='2' TAG=qu2b bash $D/q10r.sh
NEED=3 STAGES='3' TAG=qu2c bash $D/q10r.sh
echo U2DONE >> $D/qu2c.log
