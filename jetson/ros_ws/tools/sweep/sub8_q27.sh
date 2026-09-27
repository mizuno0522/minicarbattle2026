#!/bin/bash
# Phase 27: 最終 A/B — 基準 (今の yaml) と本命候補 D を交互に (nocam / full / tof、各 4 本)
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P27
SP=/home/jetson/ros_ws/scratchpad/sub8
LOC=$SP/route_loc_hp1.yaml
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
D="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10 $BSU route:file=$LOC planning:mppi_controller.use_route_speed_cap=true planning:route_guide.speed_zones='9.0,4.4,10.0,5.5,1.7'"
for i in 0 1 2 3; do
  for scen in qualify_nocam qualify_full qualify_tof; do
    SUB8_I0=$i $R P27_base $scen 1 $BSU
    SUB8_I0=$i $R P27_D $scen 1 $D
  done
done
echo PHASE27_DONE
