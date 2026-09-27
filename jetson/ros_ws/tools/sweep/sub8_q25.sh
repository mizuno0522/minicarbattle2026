#!/bin/bash
# Phase 25: 崩れの多い場所に地図の速度上限 — 速い構成 G7 と今の車両 C (局所の線)
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P25
SP=/home/jetson/ros_ws/scratchpad/sub8
RL=$SP/route_nlp_m0.40_w3_ww200.yaml
LOC=$SP/route_loc_hp1.yaml
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
LT="perception:surface_estimator.slip_latch_max_throttle=0.8"
A="$BSU fusion:sensor_fusion.health_age_grace_s=0.10 $LT planning:mppi_controller.arc_step_m=0.15"
MU="sim:vehicle_sim.mu_carpet=1.0 sim:vehicle_sim.mu_turf=1.24 sim:vehicle_sim.mu_slip_plate=0.30 sim:vehicle_sim.mu_rough=0.65 sim:vehicle_sim.mu_slope=0.83"
ctl() {
  local v=$1; local ff; ff=$(python3 -c "print(round(0.45*3.0/$v,4))")
  echo "sim:vehicle_sim.max_speed_mps=$v sim:vehicle_sim.motor_force_n=12.5 control:cmd_arbiter.max_speed_mps=$v control:cmd_arbiter.max_throttle=1.0 control:cmd_arbiter.throttle_ff_gain=$ff planning:local_planner.v_max=$v planning:local_planner.v_max_straight=$v planning:mppi_controller.v_max=$v planning:mppi_controller.speed_lead_s=0.50 planning:route_guide.preview_m=5.0 fusion:sensor_fusion.grid_x_max=5.0 $A"
}
G7="$(ctl 6.0) $MU planning:mppi_controller.ay_limit=8.5 planning:local_planner.ay_limit=8.5 planning:mppi_controller.f_narrow=1.0 route:file=$RL planning:local_planner.decel=7.0 planning:mppi_controller.decel=7.0"
ZG="planning:mppi_controller.use_route_speed_cap=true planning:route_guide.speed_zones='6.8,3.8,7.6,4.6,1.8;9.0,2.2,10.2,3.2,3.8;8.0,2.8,9.0,3.3,2.6'"
B="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10 $BSU"
C="$B control:cmd_arbiter.speed_i_reset_on_brake=true control:cmd_arbiter.speed_kp_brake=2.0 control:cmd_arbiter.speed_brake_deadband=0.3"
ZC="planning:mppi_controller.use_route_speed_cap=true planning:route_guide.speed_zones='9.0,4.4,10.0,5.5,1.7;6.8,3.8,7.6,4.6,1.6'"
$R P25_G7_zg qualify_nocam 5 $G7 $ZG
$R P25_G7_zg qualify_full 3 $G7 $ZG
$R P25_C_loc_zc qualify_full 5 $C route:file=$LOC $ZC
$R P25_C_loc_zc qualify_nocam 3 $C route:file=$LOC $ZC
echo PHASE25_DONE
