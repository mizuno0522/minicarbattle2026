#!/bin/bash
# Phase 26: 耐久 30 周 — 本命候補 D = B + 局所の線 + ④の角 1.7 m/s (full ×2, nocam ×1)、C 版 (full ×1)
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P26 SUB8_LAPS=30
SP=/home/jetson/ros_ws/scratchpad/sub8
LOC=$SP/route_loc_hp1.yaml
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
B="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10 $BSU"
Z17="planning:mppi_controller.use_route_speed_cap=true planning:route_guide.speed_zones='9.0,4.4,10.0,5.5,1.7'"
C="$B control:cmd_arbiter.speed_i_reset_on_brake=true control:cmd_arbiter.speed_kp_brake=2.0 control:cmd_arbiter.speed_brake_deadband=0.3"
$R P26_D_30 qualify_full 2 $B route:file=$LOC $Z17
$R P26_D_30 qualify_nocam 1 $B route:file=$LOC $Z17
$R P26_Cz_30 qualify_full 1 $C route:file=$LOC $Z17
echo PHASE26_DONE
