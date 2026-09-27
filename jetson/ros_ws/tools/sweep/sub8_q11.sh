#!/bin/bash
# Phase 11: 確認 — 今の車両の最良構成 B の崩れる頻度 (本数を増やす) と、基準との比較
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P11
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
B="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10 $BSU"
$R P11_B qualify_full 5 $B
$R P11_B qualify_nocam 5 $B
$R P11_B qualify_tof 3 $B
$R P11_B qualify_stuck 3 $B
$R P11_B_kpb20 qualify_full 3 $B control:cmd_arbiter.speed_kp_brake=2.0
$R P11_base qualify_full 3 $BSU
echo PHASE11_DONE
