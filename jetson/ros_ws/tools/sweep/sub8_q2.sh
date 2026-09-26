#!/bin/bash
# Phase 2: 仮想の速い車両 (最高速 4.5 / 6.0 m/s、モーター力 12.5 N = 5 m/s² @2.5 kg、μ はそのまま)。
# 制御側は車両に合わせて v_max・スロットル換算・FF (今と同じ比 0.45×3/v) を揃え、decel 6 + 遅れ補償 0.35 s。
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P2
RL=/home/jetson/ros_ws/scratchpad/sub8/route_rl_r1e-3.yaml
ctl() {  # $1 = 車両の最高速, $2 = プレビュー長
  local v=$1; local ff; ff=$(python3 -c "print(round(0.45*3.0/$v,4))")
  echo "sim:vehicle_sim.max_speed_mps=$v sim:vehicle_sim.motor_force_n=12.5 control:cmd_arbiter.max_speed_mps=$v control:cmd_arbiter.max_throttle=1.0 control:cmd_arbiter.throttle_ff_gain=$ff planning:local_planner.v_max=$v planning:local_planner.v_max_straight=$v planning:mppi_controller.v_max=$v planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 planning:route_guide.preview_m=$2"
}
$R P2_v30_f125 qualify_nocam 2 $(ctl 3.0 3.5)
$R P2_v45 qualify_nocam 2 $(ctl 4.5 4.0)
$R P2_v60 qualify_nocam 2 $(ctl 6.0 5.0)
$R P2_v60_arc02 qualify_nocam 2 $(ctl 6.0 5.0) planning:mppi_controller.arc_step_m=0.20
$R P2_v60_rl qualify_nocam 2 $(ctl 6.0 5.0) route:file=$RL
echo PHASE2_DONE
