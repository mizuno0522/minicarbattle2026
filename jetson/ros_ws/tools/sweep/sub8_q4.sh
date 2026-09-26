#!/bin/bash
# Phase 4: 鮮度の猶予 (health_age_grace_s) と、速い車両のトラクション制御
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P4
CUR="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35"
SLIP="perception:surface_estimator.slip_threshold=0.35 perception:surface_estimator.slip_release=0.20"
GR="fusion:sensor_fusion.health_age_grace_s=0.10"
ctl() {
  local v=$1; local ff; ff=$(python3 -c "print(round(0.45*3.0/$v,4))")
  echo "sim:vehicle_sim.max_speed_mps=$v control:cmd_arbiter.max_speed_mps=$v control:cmd_arbiter.max_throttle=1.0 control:cmd_arbiter.throttle_ff_gain=$ff planning:local_planner.v_max=$v planning:local_planner.v_max_straight=$v planning:mppi_controller.v_max=$v planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 planning:route_guide.preview_m=5.0 fusion:sensor_fusion.grid_x_max=5.0"
}
$R P4_cur_grace qualify_nocam 3 $CUR $GR
$R P4_cur_grace_slip35 qualify_nocam 3 $CUR $GR $SLIP
$R P4_v60_s35_gr qualify_nocam 2 $(ctl 6.0) sim:vehicle_sim.motor_force_n=12.5 $SLIP $GR
$R P4_v60_s35_gr_tcsoft qualify_nocam 2 $(ctl 6.0) sim:vehicle_sim.motor_force_n=12.5 $SLIP $GR control:cmd_arbiter.tc_min_factor=0.7 control:cmd_arbiter.tc_gain=0.6
$R P4_v60_s35_gr_tcoff qualify_nocam 2 $(ctl 6.0) sim:vehicle_sim.motor_force_n=12.5 $SLIP $GR control:cmd_arbiter.traction_control=false
echo PHASE4_DONE
