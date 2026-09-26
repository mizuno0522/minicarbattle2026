#!/bin/bash
# Phase 3: 速度係数 f の誤判定 (加速時の空転→低μ) の切り分け
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P3
CUR="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35"
ctl() {
  local v=$1; local ff; ff=$(python3 -c "print(round(0.45*3.0/$v,4))")
  echo "sim:vehicle_sim.max_speed_mps=$v control:cmd_arbiter.max_speed_mps=$v control:cmd_arbiter.max_throttle=1.0 control:cmd_arbiter.throttle_ff_gain=$ff planning:local_planner.v_max=$v planning:local_planner.v_max_straight=$v planning:mppi_controller.v_max=$v planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 planning:route_guide.preview_m=5.0 fusion:sensor_fusion.grid_x_max=5.0"
}
SLIP="perception:surface_estimator.slip_threshold=0.35 perception:surface_estimator.slip_release=0.20"
$R P3_cur_diag qualify_nocam 1 $CUR
$R P3_v60_slip35 qualify_nocam 2 $(ctl 6.0) sim:vehicle_sim.motor_force_n=12.5 $SLIP
$R P3_v60_f10 qualify_nocam 2 $(ctl 6.0) sim:vehicle_sim.motor_force_n=10.0
$R P3_v60_f10_slip35 qualify_nocam 2 $(ctl 6.0) sim:vehicle_sim.motor_force_n=10.0 $SLIP
echo PHASE3_DONE
