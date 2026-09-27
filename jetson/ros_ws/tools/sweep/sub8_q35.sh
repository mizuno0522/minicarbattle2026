#!/bin/bash
# Phase 35: D′ と D′ + 二段の刻み (profile:=attack、e5 の Q-attack) の交互 A/B と、D′+attack+⑤手前上限の 30 周
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P35
SP=/home/jetson/ros_ws/scratchpad/sub8
LOC=$SP/route_loc_hp1.yaml
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
DP="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10 $BSU route:file=$LOC planning:mppi_controller.use_route_speed_cap=true planning:route_guide.speed_zones='9.0,4.4,10.0,5.5,1.7' control:cmd_arbiter.speed_i_reset_on_brake=true"
for i in 0 1 2 3 4 5; do
  SUB8_I0=$i $R P35_Dp qualify_nocam 1 $DP
  SUB8_I0=$i $R P35_Dp_atk qualify_nocam_atk 1 $DP
done
for i in 0 1 2; do
  SUB8_I0=$i $R P35_Dp qualify_full 1 $DP
  SUB8_I0=$i $R P35_Dp_atk qualify_full_atk 1 $DP
done
Z2="planning:route_guide.speed_zones='9.0,4.4,10.0,5.5,1.7;5.0,5.2,7.0,6.1,2.5'"
SUB8_LAPS=30 $R P35_Dp_atk_z5_30 qualify_full_atk 3 $DP $Z2
echo PHASE35_DONE
