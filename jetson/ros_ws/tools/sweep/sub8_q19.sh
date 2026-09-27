#!/bin/bash
# Phase 19: 構成 G (6 m/s + グリップ μ1.0 + 新しい線 + f_narrow 1.0: 8.99 s・3/3 安定) を 8 秒へ詰める
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P19
SP=/home/jetson/ros_ws/scratchpad/sub8
RL=$SP/route_nlp_m0.40_w3_ww200.yaml
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
A="$BSU fusion:sensor_fusion.health_age_grace_s=0.10 perception:surface_estimator.slip_latch_max_throttle=0.8 planning:mppi_controller.arc_step_m=0.15"
MU="sim:vehicle_sim.mu_carpet=1.0 sim:vehicle_sim.mu_turf=1.24 sim:vehicle_sim.mu_slip_plate=0.30 sim:vehicle_sim.mu_rough=0.65 sim:vehicle_sim.mu_slope=0.83"
ctl() {
  local v=$1; local ff; ff=$(python3 -c "print(round(0.45*3.0/$v,4))")
  echo "sim:vehicle_sim.max_speed_mps=$v sim:vehicle_sim.motor_force_n=12.5 control:cmd_arbiter.max_speed_mps=$v control:cmd_arbiter.max_throttle=1.0 control:cmd_arbiter.throttle_ff_gain=$ff planning:local_planner.v_max=$v planning:local_planner.v_max_straight=$v planning:mppi_controller.v_max=$v planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.50 planning:route_guide.preview_m=5.0 fusion:sensor_fusion.grid_x_max=5.0 $A"
}
G="$(ctl 6.0) $MU planning:mppi_controller.ay_limit=8.5 planning:local_planner.ay_limit=8.5 planning:mppi_controller.f_narrow=1.0 route:file=$RL"
ZN="planning:mppi_controller.f_slope=1.0 planning:mppi_controller.f_high_mu=1.0 planning:mppi_controller.f_light=1.0 planning:mppi_controller.f_rough=0.85"
$R P19_G qualify_nocam 3 $G
$R P19_G_ay90 qualify_nocam 3 $G planning:mppi_controller.ay_limit=9.0 planning:local_planner.ay_limit=9.0
$R P19_G_zone qualify_nocam 3 $G $ZN
$R P19_G_dec7 qualify_nocam 3 $G planning:local_planner.decel=7.0 planning:mppi_controller.decel=7.0
$R P19_G_lead040 qualify_nocam 3 $G planning:mppi_controller.speed_lead_s=0.40
$R P19_G_f15 qualify_nocam 3 $G sim:vehicle_sim.motor_force_n=15.0
$R P19_G_v70 qualify_nocam 3 $(ctl 7.0) $MU planning:mppi_controller.ay_limit=8.5 planning:local_planner.ay_limit=8.5 planning:mppi_controller.f_narrow=1.0 route:file=$RL
$R P19_G qualify_full 3 $G
echo PHASE19_DONE
