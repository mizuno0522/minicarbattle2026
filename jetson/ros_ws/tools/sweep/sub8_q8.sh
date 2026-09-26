#!/bin/bash
# Phase 8: 速い車両 (6 m/s) の安定化 — MPPI の先読み長・減速度・遅れ補償
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P8
SP=/home/jetson/ros_ws/scratchpad/sub8
A="sim:vehicle_sim.brake_slip_underspeed=true fusion:sensor_fusion.health_age_grace_s=0.10 perception:surface_estimator.slip_latch_max_throttle=0.8"
ctl() {
  local v=$1; local ff; ff=$(python3 -c "print(round(0.45*3.0/$v,4))")
  echo "sim:vehicle_sim.max_speed_mps=$v sim:vehicle_sim.motor_force_n=12.5 control:cmd_arbiter.max_speed_mps=$v control:cmd_arbiter.max_throttle=1.0 control:cmd_arbiter.throttle_ff_gain=$ff planning:local_planner.v_max=$v planning:local_planner.v_max_straight=$v planning:mppi_controller.v_max=$v planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 planning:route_guide.preview_m=5.0 fusion:sensor_fusion.grid_x_max=5.0 $A"
}
$R P8_v60_N20 qualify_nocam 2 $(ctl 6.0) planning:mppi_controller.n_steps=20
$R P8_v60_a015 qualify_nocam 2 $(ctl 6.0) planning:mppi_controller.arc_step_m=0.15
$R P8_v60_N20a015 qualify_nocam 2 $(ctl 6.0) planning:mppi_controller.n_steps=20 planning:mppi_controller.arc_step_m=0.15
$R P8_v60_dec5 qualify_nocam 2 $(ctl 6.0) planning:local_planner.decel=5.0 planning:mppi_controller.decel=5.0
$R P8_v60_lead05 qualify_nocam 2 $(ctl 6.0) planning:mppi_controller.speed_lead_s=0.50
$R P8_v45 qualify_nocam 2 $(ctl 4.5)
echo PHASE8_DONE
