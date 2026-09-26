#!/bin/bash
# Phase 15: 新しい線 (27.58 m) × {速い車両 F, 今の車両 B + 坂道での減速}
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P15
SP=/home/jetson/ros_ws/scratchpad/sub8
RL=$SP/route_nlp_m0.40_w3_ww200.yaml
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
B="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10 $BSU"
A="$BSU fusion:sensor_fusion.health_age_grace_s=0.10 perception:surface_estimator.slip_latch_max_throttle=0.8 planning:mppi_controller.arc_step_m=0.15"
ctl() {
  local v=$1; local ff; ff=$(python3 -c "print(round(0.45*3.0/$v,4))")
  echo "sim:vehicle_sim.max_speed_mps=$v sim:vehicle_sim.motor_force_n=12.5 control:cmd_arbiter.max_speed_mps=$v control:cmd_arbiter.max_throttle=1.0 control:cmd_arbiter.throttle_ff_gain=$ff planning:local_planner.v_max=$v planning:local_planner.v_max_straight=$v planning:mppi_controller.v_max=$v planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.50 planning:route_guide.preview_m=5.0 fusion:sensor_fusion.grid_x_max=5.0 $A"
}
$R P15_F_rl qualify_nocam 3 $(ctl 6.0) route:file=$RL
$R P15_F_kpb10_rl qualify_nocam 3 $(ctl 6.0) control:cmd_arbiter.speed_kp_brake=1.0 route:file=$RL
$R P15_B_rl_fs08 qualify_nocam 3 $B planning:mppi_controller.f_slope=0.8 route:file=$RL
$R P15_B_rl_kpb10 qualify_nocam 3 $B control:cmd_arbiter.speed_kp_brake=1.0 route:file=$RL
MU="sim:vehicle_sim.mu_carpet=1.0 sim:vehicle_sim.mu_turf=1.24 sim:vehicle_sim.mu_slip_plate=0.30 sim:vehicle_sim.mu_rough=0.65 sim:vehicle_sim.mu_slope=0.83"
AY="planning:mppi_controller.ay_limit=8.5 planning:local_planner.ay_limit=8.5"
$R P15_Fmu_rl qualify_nocam 3 $(ctl 6.0) $MU $AY route:file=$RL
$R P15_Fmu_fn10 qualify_nocam 3 $(ctl 6.0) $MU $AY planning:mppi_controller.f_narrow=1.0
$R P15_Fmu_rl_fn10 qualify_nocam 3 $(ctl 6.0) $MU $AY planning:mppi_controller.f_narrow=1.0 route:file=$RL
echo PHASE15_DONE
