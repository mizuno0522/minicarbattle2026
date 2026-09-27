#!/bin/bash
# Phase 16: 耐久 30 周 — 安定版 C = B + 巻き上がり対策 + 不感帯つき減速側 P (nocam ×2, full ×2) と基準 (nocam ×1)
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P16 SUB8_LAPS=30
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
C="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10 $BSU control:cmd_arbiter.speed_i_reset_on_brake=true control:cmd_arbiter.speed_kp_brake=2.0 control:cmd_arbiter.speed_brake_deadband=0.3"
$R P16_C_30 qualify_nocam 2 $C
$R P16_C_30 qualify_full 2 $C
$R P16_base_30 qualify_nocam 1 $BSU
echo PHASE16_DONE
