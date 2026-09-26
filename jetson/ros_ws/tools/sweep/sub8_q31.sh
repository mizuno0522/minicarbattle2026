#!/bin/bash
# Phase 31: 推奨 D′ の耐久 30 周 (カメラあり ×2)
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P31 SUB8_LAPS=30
SP=/home/jetson/ros_ws/scratchpad/sub8
LOC=$SP/route_loc_hp1.yaml
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
D="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10 $BSU route:file=$LOC planning:mppi_controller.use_route_speed_cap=true planning:route_guide.speed_zones='9.0,4.4,10.0,5.5,1.7' control:cmd_arbiter.speed_i_reset_on_brake=true"
$R P31_Dp_30 qualify_full 2 $D
echo PHASE31_DONE
