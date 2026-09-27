#!/bin/bash
# Phase 13: 最良構成 B の崩れ (④の北西の出口 → 北の壁 / ⑤の先端) を再現して捕まえる + 対策案
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P13
B="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10 sim:vehicle_sim.brake_slip_underspeed=true"
$R P13_B qualify_full 8 $B
$R P13_B_fhm08 qualify_full 5 $B planning:mppi_controller.f_high_mu=0.8
$R P13_B_ay68 qualify_full 5 $B planning:mppi_controller.ay_limit=6.8 planning:local_planner.ay_limit=6.8
echo PHASE13_DONE
