#!/bin/bash
# Phase 14: グリップを上げた車両 (タイヤ: 各路面の μ を ×1.18、カーペット 0.85 → 1.0) で ay_limit 8.5
#   今の車両 (3 m/s) + グリップ と、速い車両 (6 m/s) + グリップ
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P14
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
MU="sim:vehicle_sim.mu_carpet=1.0 sim:vehicle_sim.mu_turf=1.24 sim:vehicle_sim.mu_slip_plate=0.30 sim:vehicle_sim.mu_rough=0.65 sim:vehicle_sim.mu_slope=0.83"
AY="planning:mppi_controller.ay_limit=8.5 planning:local_planner.ay_limit=8.5"
B="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10 $BSU"
A="$BSU fusion:sensor_fusion.health_age_grace_s=0.10 perception:surface_estimator.slip_latch_max_throttle=0.8 planning:mppi_controller.arc_step_m=0.15"
ctl() {
  local v=$1; local ff; ff=$(python3 -c "print(round(0.45*3.0/$v,4))")
  echo "sim:vehicle_sim.max_speed_mps=$v sim:vehicle_sim.motor_force_n=12.5 control:cmd_arbiter.max_speed_mps=$v control:cmd_arbiter.max_throttle=1.0 control:cmd_arbiter.throttle_ff_gain=$ff planning:local_planner.v_max=$v planning:local_planner.v_max_straight=$v planning:mppi_controller.v_max=$v planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.50 planning:route_guide.preview_m=5.0 fusion:sensor_fusion.grid_x_max=5.0 $A"
}
$R P14_B_mu qualify_nocam 3 $B $MU
$R P14_B_mu_ay85 qualify_nocam 3 $B $MU $AY
$R P14_F_mu_ay85 qualify_nocam 3 $(ctl 6.0) $MU $AY
$R P14_F_mu_ay85_kpb10 qualify_nocam 3 $(ctl 6.0) $MU $AY control:cmd_arbiter.speed_kp_brake=1.0
$R P14_B_mu_ay85 qualify_full 3 $B $MU $AY
echo PHASE14_DONE
