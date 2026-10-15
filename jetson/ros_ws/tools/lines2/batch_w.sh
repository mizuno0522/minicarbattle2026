#!/bin/bash
# 西の外周の線の比較 (2026-10-15)。実機の最初の 1 本の設定 (esc・補償 0.10・ay 4.5、v 3.0) で 5 本の線 × 3 本
R=/home/jetson/ros_ws/scratchpad/sim_real1012
BASE="mppi_controller.delay_comp_s=0.10 mppi_controller.ay_limit=4.5 local_planner.ay_limit=4.5"
for i in 1 2 3; do
  for rn in outer_uw outer_w_oio outer_w_oio2 outer_w_hug outer_w_hoio; do
    TUNE="$BASE" bash $R/run.sh ln_${rn}_$i 3 200 rpm_model_kind:=esc route_name:=$rn > /dev/null 2>&1
    echo "$rn $i $(grep -o '"total_time_s": [0-9.]*\|"body_contacts": [0-9]*\|"rescues": [0-9]*\|"body_clear_min_m": [0-9.]*\|"on_rough": [0-9.]*\|"lap_times": \[[^]]*\]' $R/res_ln_${rn}_$i.json | tr '\n' ' ')"
  done
done
