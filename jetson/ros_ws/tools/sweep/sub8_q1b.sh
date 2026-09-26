#!/bin/bash
# Phase 1b: 縦の応答遅れの補償 (speed_lead_s)・FF ゲイン・プレビュー長 (今の車両、各 nocam 3 本)
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P1b
T1="control:cmd_arbiter.max_throttle=1.0"
dec() { echo "planning:local_planner.decel=$1 planning:mppi_controller.decel=$1"; }
$R P1b_dec4_lead035 qualify_nocam 3 $T1 $(dec 4.0) planning:mppi_controller.speed_lead_s=0.35
$R P1b_dec6_lead035 qualify_nocam 3 $T1 $(dec 6.0) planning:mppi_controller.speed_lead_s=0.35
$R P1b_dec6_lead050 qualify_nocam 3 $T1 $(dec 6.0) planning:mppi_controller.speed_lead_s=0.50
$R P1b_dec6_lead035_ff033 qualify_nocam 3 $T1 $(dec 6.0) planning:mppi_controller.speed_lead_s=0.35 control:cmd_arbiter.throttle_ff_gain=0.3333
$R P1b_dec6_lead035_pv35 qualify_nocam 3 $T1 $(dec 6.0) planning:mppi_controller.speed_lead_s=0.35 planning:route_guide.preview_m=3.5
$R P1b_dec4_ff033 qualify_nocam 3 $T1 $(dec 4.0) control:cmd_arbiter.throttle_ff_gain=0.3333
echo PHASE1B_DONE
