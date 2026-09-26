#!/bin/bash
# Phase 30: 構成 D + 巻き上がり対策だけ (speed_i_reset_on_brake、減速側 P は足さない) — D の 1 周目の崩れ対策
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P30
SP=/home/jetson/ros_ws/scratchpad/sub8
LOC=$SP/route_loc_hp1.yaml
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
D="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10 $BSU route:file=$LOC planning:mppi_controller.use_route_speed_cap=true planning:route_guide.speed_zones='9.0,4.4,10.0,5.5,1.7'"
IR="control:cmd_arbiter.speed_i_reset_on_brake=true"
$R P30_Dir qualify_stuck 4 $D $IR
$R P30_Dir qualify_full 4 $D $IR
$R P30_Dir qualify_nocam 3 $D $IR
echo PHASE30_DONE
