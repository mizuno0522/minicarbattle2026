#!/bin/bash
# Phase 20: 制動パスの摩擦円 (brake_friction_circle) + 制動中の空転を低μ判定から外す (slip_latch_max_throttle 0.8)
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P20
SP=/home/jetson/ros_ws/scratchpad/sub8
RL=$SP/route_nlp_m0.40_w3_ww200.yaml
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
C="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10 $BSU control:cmd_arbiter.speed_i_reset_on_brake=true control:cmd_arbiter.speed_kp_brake=2.0 control:cmd_arbiter.speed_brake_deadband=0.3"
FC="planning:mppi_controller.brake_friction_circle=true"
LT="perception:surface_estimator.slip_latch_max_throttle=0.8"
A="$BSU fusion:sensor_fusion.health_age_grace_s=0.10 $LT planning:mppi_controller.arc_step_m=0.15"
MU="sim:vehicle_sim.mu_carpet=1.0 sim:vehicle_sim.mu_turf=1.24 sim:vehicle_sim.mu_slip_plate=0.30 sim:vehicle_sim.mu_rough=0.65 sim:vehicle_sim.mu_slope=0.83"
ctl() {
  local v=$1; local ff; ff=$(python3 -c "print(round(0.45*3.0/$v,4))")
  echo "sim:vehicle_sim.max_speed_mps=$v sim:vehicle_sim.motor_force_n=12.5 control:cmd_arbiter.max_speed_mps=$v control:cmd_arbiter.max_throttle=1.0 control:cmd_arbiter.throttle_ff_gain=$ff planning:local_planner.v_max=$v planning:local_planner.v_max_straight=$v planning:mppi_controller.v_max=$v planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.50 planning:route_guide.preview_m=5.0 fusion:sensor_fusion.grid_x_max=5.0 $A"
}
G="$(ctl 6.0) $MU planning:mppi_controller.ay_limit=8.5 planning:local_planner.ay_limit=8.5 planning:mppi_controller.f_narrow=1.0 route:file=$RL"
$R P20_C_fc_lt qualify_full 5 $C $FC $LT
$R P20_C_fc_lt qualify_nocam 3 $C $FC $LT
$R P20_C_lt qualify_full 4 $C $LT
$R P20_G_fc qualify_nocam 3 $G $FC
SUB8_LAPS=30 $R P20_C_fc_lt_30 qualify_full 2 $C $FC $LT
echo PHASE20_DONE
