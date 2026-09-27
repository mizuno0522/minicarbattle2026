#!/bin/bash
# Phase 9: 減速側の P ゲイン (cmd_arbiter.speed_kp_brake) — 今の車両の最良構成 B で、崩れが出たカメラあり (full) も
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P9
B="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10 sim:vehicle_sim.brake_slip_underspeed=true"
$R P9_B_kpb10 qualify_nocam 3 $B control:cmd_arbiter.speed_kp_brake=1.0
$R P9_B_kpb10 qualify_full 3 $B control:cmd_arbiter.speed_kp_brake=1.0
$R P9_B_kpb20 qualify_nocam 3 $B control:cmd_arbiter.speed_kp_brake=2.0
$R P9_B_kpb20 qualify_full 3 $B control:cmd_arbiter.speed_kp_brake=2.0
$R P9_B_kpb20_lead020 qualify_nocam 3 $B control:cmd_arbiter.speed_kp_brake=2.0 planning:mppi_controller.speed_lead_s=0.20
$R P9_B qualify_full 3 $B
echo PHASE9_DONE
