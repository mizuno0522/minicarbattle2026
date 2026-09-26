#!/bin/bash
# Phase 17: 速度ループの巻き上がり対策 (speed_i_reset_on_brake) と不感帯つき減速側 P ゲイン
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P17
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
B="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10 $BSU"
IR="control:cmd_arbiter.speed_i_reset_on_brake=true"
KDB="control:cmd_arbiter.speed_kp_brake=2.0 control:cmd_arbiter.speed_brake_deadband=0.3"
A="$BSU fusion:sensor_fusion.health_age_grace_s=0.10 perception:surface_estimator.slip_latch_max_throttle=0.8 planning:mppi_controller.arc_step_m=0.15"
ctl() {
  local v=$1; local ff; ff=$(python3 -c "print(round(0.45*3.0/$v,4))")
  echo "sim:vehicle_sim.max_speed_mps=$v sim:vehicle_sim.motor_force_n=12.5 control:cmd_arbiter.max_speed_mps=$v control:cmd_arbiter.max_throttle=1.0 control:cmd_arbiter.throttle_ff_gain=$ff planning:local_planner.v_max=$v planning:local_planner.v_max_straight=$v planning:mppi_controller.v_max=$v planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.50 planning:route_guide.preview_m=5.0 fusion:sensor_fusion.grid_x_max=5.0 $A"
}
$R P17_B_ir qualify_full 5 $B $IR
$R P17_B_ir qualify_nocam 3 $B $IR
$R P17_B_ir_kdb qualify_full 5 $B $IR $KDB
$R P17_B_ir_kdb qualify_nocam 3 $B $IR $KDB
$R P17_F_ir_kdb qualify_nocam 3 $(ctl 6.0) $IR $KDB
$R P17_F_ir qualify_nocam 3 $(ctl 6.0) $IR
echo PHASE17_DONE
