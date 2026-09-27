#!/bin/bash
# Phase 24: 地図の速度上限 (④の北西の角) で、④出口の南へのふくらみ → ⑤先端/北の壁 の崩れを消せるか
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P24
SP=/home/jetson/ros_ws/scratchpad/sub8
LOC=$SP/route_loc_hp1.yaml
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
B="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10 $BSU"
C="$B control:cmd_arbiter.speed_i_reset_on_brake=true control:cmd_arbiter.speed_kp_brake=2.0 control:cmd_arbiter.speed_brake_deadband=0.3"
Z17="planning:mppi_controller.use_route_speed_cap=true planning:route_guide.speed_zones='9.0,4.4,10.0,5.5,1.7'"
Z19="planning:mppi_controller.use_route_speed_cap=true planning:route_guide.speed_zones='9.0,4.4,10.0,5.5,1.9'"
$R P24_C_loc_z17 qualify_full 5 $C route:file=$LOC $Z17
$R P24_C_loc_z17 qualify_nocam 3 $C route:file=$LOC $Z17
$R P24_B_loc_z17 qualify_full 5 $B route:file=$LOC $Z17
$R P24_B_loc_z19 qualify_full 5 $B route:file=$LOC $Z19
$R P24_B_loc_z17 qualify_nocam 3 $B route:file=$LOC $Z17
echo PHASE24_DONE
