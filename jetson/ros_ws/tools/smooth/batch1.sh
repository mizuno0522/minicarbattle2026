#!/bin/bash
# なめらかな速度の比較 (2026-10-15)。実機の最初の 1 本の設定 (outer_u・esc・補償 0.10・ay 4.5) を土台に 4 構成 × 3 本
R=/home/jetson/ros_ws/scratchpad/sim_real1012
BASE="mppi_controller.delay_comp_s=0.10 mppi_controller.ay_limit=4.5 local_planner.ay_limit=4.5"
SM="mppi_controller.v_out_steps=4 mppi_controller.v_cmd_rate_up=2.5 mppi_controller.v_cmd_rate_down=3.5"
BR="cmd_arbiter.coast_brake=0.3 cmd_arbiter.max_brake_throttle=0.6"
for i in 1 2 3; do
  for c in A B C D; do
    case $c in A) T="$BASE";; B) T="$BASE $SM";; C) T="$BASE $BR";; D) T="$BASE $SM $BR";; esac
    TUNE="$T" bash $R/run.sh sm_${c}_$i 3 200 rpm_model_kind:=esc > /dev/null 2>&1
    echo "$c $i $(grep -o '"total_time_s": [0-9.]*\|"body_contacts": [0-9]*\|"rescues": [0-9]*' $R/res_sm_${c}_$i.json | tr '\n' ' ')"
  done
done
