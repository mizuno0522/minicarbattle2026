#!/bin/bash
# C' = ブレーキを浅く + 計画の減速度 1.8 (実機の中くらいのブレーキの効き 1.6 に寄せる)
R=/home/jetson/ros_ws/scratchpad/sim_real1012
BASE="mppi_controller.delay_comp_s=0.10 mppi_controller.ay_limit=4.5 local_planner.ay_limit=4.5"
BR="cmd_arbiter.coast_brake=0.3 cmd_arbiter.max_brake_throttle=0.6"
DC="mppi_controller.decel=1.8 mppi_controller.rollout_a_decel=1.8 local_planner.decel=1.8"
for i in 1 2 3; do
  TUNE="$BASE $BR $DC" bash $R/run.sh sm_E_$i 3 200 rpm_model_kind:=esc > /dev/null 2>&1
  echo "E $i $(grep -o '"total_time_s": [0-9.]*\|"body_contacts": [0-9]*\|"rescues": [0-9]*\|"body_clear_min_m": [0-9.]*' $R/res_sm_E_$i.json | tr '\n' ' ')"
done
