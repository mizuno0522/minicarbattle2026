#!/bin/bash
# Phase 2b: 速い車両で、占有格子の前方 2.5 m (free_ahead の天井 → 止まれる速度の上限) を広げる
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P2b
RL=/home/jetson/ros_ws/scratchpad/sub8/route_rl_r1e-3.yaml
ctl() {  # $1 = 車両の最高速, $2 = プレビュー長, $3 = 格子の前方
  local v=$1; local ff; ff=$(python3 -c "print(round(0.45*3.0/$v,4))")
  echo "sim:vehicle_sim.max_speed_mps=$v sim:vehicle_sim.motor_force_n=12.5 control:cmd_arbiter.max_speed_mps=$v control:cmd_arbiter.max_throttle=1.0 control:cmd_arbiter.throttle_ff_gain=$ff planning:local_planner.v_max=$v planning:local_planner.v_max_straight=$v planning:mppi_controller.v_max=$v planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 planning:route_guide.preview_m=$2 fusion:sensor_fusion.grid_x_max=$3"
}
$R P2b_v60_g50 qualify_nocam 2 $(ctl 6.0 5.0 5.0)
$R P2b_v45_g40 qualify_nocam 2 $(ctl 4.5 4.0 4.0)
$R P2b_v60_g50_rl qualify_nocam 2 $(ctl 6.0 5.0 5.0) route:file=$RL
echo PHASE2B_DONE
