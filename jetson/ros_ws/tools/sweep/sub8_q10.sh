#!/bin/bash
# Phase 10: 速い車両 (6 m/s) — 減速側 P ゲイン + 先読み 2.25 m + 加速側の摩擦円 (accel_plan_mps2)
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P10
SP=/home/jetson/ros_ws/scratchpad/sub8
A="sim:vehicle_sim.brake_slip_underspeed=true fusion:sensor_fusion.health_age_grace_s=0.10 perception:surface_estimator.slip_latch_max_throttle=0.8 planning:mppi_controller.arc_step_m=0.15 control:cmd_arbiter.speed_kp_brake=2.0"
ctl() {
  local v=$1; local ff; ff=$(python3 -c "print(round(0.45*3.0/$v,4))")
  echo "sim:vehicle_sim.max_speed_mps=$v sim:vehicle_sim.motor_force_n=12.5 control:cmd_arbiter.max_speed_mps=$v control:cmd_arbiter.max_throttle=1.0 control:cmd_arbiter.throttle_ff_gain=$ff planning:local_planner.v_max=$v planning:local_planner.v_max_straight=$v planning:mppi_controller.v_max=$v planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 planning:route_guide.preview_m=5.0 fusion:sensor_fusion.grid_x_max=5.0 $A"
}
$R P10_v60_kpb qualify_nocam 3 $(ctl 6.0)
$R P10_v60_kpb_acc4 qualify_nocam 3 $(ctl 6.0) planning:mppi_controller.accel_plan_mps2=4.0
$R P10_v60_kpb_acc3 qualify_nocam 3 $(ctl 6.0) planning:mppi_controller.accel_plan_mps2=3.0
$R P10_v60_kpb_acc4_nlp45 qualify_nocam 3 $(ctl 6.0) planning:mppi_controller.accel_plan_mps2=4.0 route:file=$SP/route_nlp_m0.45_w3_ww200.yaml
echo PHASE10_DONE
