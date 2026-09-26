#!/bin/bash
# Phase 28: 速い車両 (6 m/s + μ1.0 + 曲率最小線) を崩れなくする — 実現できる減速度 + 安定化一式 + 最初のヘアピン入口の上限
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P28
SP=/home/jetson/ros_ws/scratchpad/sub8
RL=$SP/route_nlp_m0.40_w3_ww200.yaml
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
LT="perception:surface_estimator.slip_latch_max_throttle=0.8"
A="$BSU fusion:sensor_fusion.health_age_grace_s=0.10 $LT planning:mppi_controller.arc_step_m=0.15"
MU="sim:vehicle_sim.mu_carpet=1.0 sim:vehicle_sim.mu_turf=1.24 sim:vehicle_sim.mu_slip_plate=0.30 sim:vehicle_sim.mu_rough=0.65 sim:vehicle_sim.mu_slope=0.83"
ctl() {
  local v=$1; local ff; ff=$(python3 -c "print(round(0.45*3.0/$v,4))")
  echo "sim:vehicle_sim.max_speed_mps=$v sim:vehicle_sim.motor_force_n=12.5 control:cmd_arbiter.max_speed_mps=$v control:cmd_arbiter.max_throttle=1.0 control:cmd_arbiter.throttle_ff_gain=$ff planning:local_planner.v_max=$v planning:local_planner.v_max_straight=$v planning:mppi_controller.v_max=$v planning:mppi_controller.speed_lead_s=0.50 planning:route_guide.preview_m=5.0 fusion:sensor_fusion.grid_x_max=5.0 $A"
}
G="$(ctl 6.0) $MU planning:mppi_controller.ay_limit=8.5 planning:local_planner.ay_limit=8.5 planning:mppi_controller.f_narrow=1.0 route:file=$RL"
ST="control:cmd_arbiter.speed_i_reset_on_brake=true control:cmd_arbiter.speed_kp_brake=2.0 control:cmd_arbiter.speed_brake_deadband=0.3 planning:mppi_controller.brake_friction_circle=true"
DEC5="planning:local_planner.decel=5.0 planning:mppi_controller.decel=5.0"
Z1="planning:mppi_controller.use_route_speed_cap=true planning:route_guide.speed_zones='8.4,0.8,9.6,2.2,2.8;6.8,3.8,7.6,4.6,1.8'"
$R P28_G_st_dec5 qualify_nocam 5 $G $ST $DEC5
$R P28_G_st_dec5 qualify_full 5 $G $ST $DEC5
$R P28_G_st_dec5_z1 qualify_nocam 5 $G $ST $DEC5 $Z1
$R P28_G_st_dec5_z1 qualify_full 5 $G $ST $DEC5 $Z1
echo PHASE28_DONE
