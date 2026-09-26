#!/bin/bash
# Phase 22: 今の車両 B / C × 局所だけ引き直した線 (最初のヘアピン〜坂道の手前、曲率を車の限界内へ)
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P22
SP=/home/jetson/ros_ws/scratchpad/sub8
LOC=$SP/route_loc_hp1.yaml
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
B="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10 $BSU"
C="$B control:cmd_arbiter.speed_i_reset_on_brake=true control:cmd_arbiter.speed_kp_brake=2.0 control:cmd_arbiter.speed_brake_deadband=0.3"
$R P22_B_loc qualify_full 5 $B route:file=$LOC
$R P22_B_loc qualify_nocam 3 $B route:file=$LOC
$R P22_C_loc qualify_full 5 $C route:file=$LOC
$R P22_C_loc qualify_nocam 3 $C route:file=$LOC
echo PHASE22_DONE
