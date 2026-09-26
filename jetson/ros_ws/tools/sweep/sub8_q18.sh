#!/bin/bash
# Phase 18: 安定版 C を速くする (崩れ 0 のまま B の 10.7 s に近づける)。カメラあり ×4 + nocam ×2
cd /home/jetson/ros_ws; source install/setup.bash
# (9/27 01:45) 先に P21 を回す
tools/sweep/sub8_q21.sh > scratchpad/sweep/sub8_q21.log 2>&1
tools/sweep/sub8_q22.sh > scratchpad/sweep/sub8_q22.log 2>&1
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P18
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
B="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10 $BSU control:cmd_arbiter.speed_i_reset_on_brake=true"
for v in "kpb15_db03:control:cmd_arbiter.speed_kp_brake=1.5 control:cmd_arbiter.speed_brake_deadband=0.3" \
         "kpb20_db05:control:cmd_arbiter.speed_kp_brake=2.0 control:cmd_arbiter.speed_brake_deadband=0.5" \
         "kpb20_db03_lead025:control:cmd_arbiter.speed_kp_brake=2.0 control:cmd_arbiter.speed_brake_deadband=0.3 planning:mppi_controller.speed_lead_s=0.25" \
         "kpb30_db05:control:cmd_arbiter.speed_kp_brake=3.0 control:cmd_arbiter.speed_brake_deadband=0.5"; do
  lab=${v%%:*}; ovr=${v#*:}
  $R P18_C_$lab qualify_full 4 $B $ovr
  $R P18_C_$lab qualify_nocam 2 $B $ovr
done
echo PHASE18_DONE
