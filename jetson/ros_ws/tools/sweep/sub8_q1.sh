#!/bin/bash
# Phase 1: 今の車両のまま、制御側の保守分を詰める (各 nocam 3 本)
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P1
T1="control:cmd_arbiter.max_throttle=1.0"
D4="planning:local_planner.decel=4.0 planning:mppi_controller.decel=4.0"
Z1="planning:mppi_controller.f_narrow=1.0 planning:mppi_controller.f_slope=1.0 planning:mppi_controller.f_light=1.0 planning:mppi_controller.f_rough=0.85"
$R P1_thr100 qualify_nocam 3 $T1
$R P1_thr100_dec4 qualify_nocam 3 $T1 $D4
$R P1_thr100_dec4_zone qualify_nocam 3 $T1 $D4 $Z1
$R P1_thr100_dec4_zone_ay78 qualify_nocam 3 $T1 $D4 $Z1 planning:mppi_controller.ay_limit=7.8 planning:local_planner.ay_limit=7.8
$R P1_thr100_dec6 qualify_nocam 3 $T1 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0
echo PHASE1_DONE
