#!/bin/bash
# Phase 32: D″ = D′ + ⑤の手前 (5.0〜7.0, 5.2〜6.1) の速度上限。④を抜けたずれを⑤の先端の手前で急に直して北の壁へ当たる崩れの対策
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P32
SP=/home/jetson/ros_ws/scratchpad/sub8
LOC=$SP/route_loc_hp1.yaml
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
BASE="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10 $BSU route:file=$LOC planning:mppi_controller.use_route_speed_cap=true control:cmd_arbiter.speed_i_reset_on_brake=true"
Z25="planning:route_guide.speed_zones='9.0,4.4,10.0,5.5,1.7;5.0,5.2,7.0,6.1,2.5'"
Z27="planning:route_guide.speed_zones='9.0,4.4,10.0,5.5,1.7;5.0,5.2,7.0,6.1,2.7'"
$R P32_Dpp25 qualify_full 5 $BASE $Z25
$R P32_Dpp25 qualify_nocam 3 $BASE $Z25
$R P32_Dpp27 qualify_full 3 $BASE $Z27
SUB8_LAPS=30 $R P32_Dpp25_30 qualify_full 3 $BASE $Z25
SUB8_LAPS=30 $R P32_Dpp25_30 qualify_nocam 1 $BASE $Z25
echo PHASE32_DONE
