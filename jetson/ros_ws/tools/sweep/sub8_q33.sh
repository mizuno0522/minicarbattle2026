#!/bin/bash
# Phase 33: D‴ = D″ + 坂道のヘアピン入口 (6.9〜7.8, 2.2〜3.0) を 2.3 m/s
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P33
SP=/home/jetson/ros_ws/scratchpad/sub8
LOC=$SP/route_loc_hp1.yaml
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
BASE="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10 $BSU route:file=$LOC planning:mppi_controller.use_route_speed_cap=true control:cmd_arbiter.speed_i_reset_on_brake=true"
Z25="planning:route_guide.speed_zones='9.0,4.4,10.0,5.5,1.7;5.0,5.2,7.0,6.1,2.5;6.9,2.2,7.8,3.0,2.3'"
$R P33_Dpp25 qualify_full 5 $BASE $Z25
$R P33_Dpp25 qualify_nocam 3 $BASE $Z25
SUB8_LAPS=30 $R P33_Dpp25_30 qualify_full 3 $BASE $Z25
SUB8_LAPS=30 $R P33_Dpp25_30 qualify_nocam 1 $BASE $Z25
echo PHASE33_DONE
