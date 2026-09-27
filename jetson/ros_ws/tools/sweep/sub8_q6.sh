#!/bin/bash
# Phase 6: 制動時の車輪速を物理どおりに (sim) + 全開時の空転を低μ判定から外す + 鮮度の猶予
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P6
SP=/home/jetson/ros_ws/scratchpad/sub8
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
GR="fusion:sensor_fusion.health_age_grace_s=0.10"
LT="perception:surface_estimator.slip_latch_max_throttle=0.8"
BEST="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 $GR"
ctl() {
  local v=$1; local ff; ff=$(python3 -c "print(round(0.45*3.0/$v,4))")
  echo "sim:vehicle_sim.max_speed_mps=$v sim:vehicle_sim.motor_force_n=12.5 control:cmd_arbiter.max_speed_mps=$v control:cmd_arbiter.max_throttle=1.0 control:cmd_arbiter.throttle_ff_gain=$ff planning:local_planner.v_max=$v planning:local_planner.v_max_straight=$v planning:mppi_controller.v_max=$v planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 planning:route_guide.preview_m=5.0 fusion:sensor_fusion.grid_x_max=5.0 $GR"
}
$R P6_cur_best_bsu qualify_nocam 3 $BEST $BSU
$R P6_cur_best_bsu_lt qualify_nocam 3 $BEST $BSU $LT
$R P6_v60_A qualify_nocam 2 $(ctl 6.0) $BSU $LT
$R P6_v60_A_lead02 qualify_nocam 2 $(ctl 6.0) $BSU $LT planning:mppi_controller.speed_lead_s=0.20
$R P6_v60_A_nlw3 qualify_nocam 2 $(ctl 6.0) $BSU $LT route:file=$SP/route_nl_b14_w3.yaml
echo PHASE6_DONE
