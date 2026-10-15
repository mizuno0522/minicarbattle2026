#!/bin/bash
# 外周の線で MPPI の舵の実現率を車に合わせる (steer_realization) 効き目を、10/15 のライン比較と同じ sim (環境変数なし) で (2026-10-15)
R=/home/jetson/ros_ws/scratchpad/sim_real1012
B0="mppi_controller.delay_comp_s=0.10 mppi_controller.ay_limit=4.5 local_planner.ay_limit=4.5"
until grep -q ALLDONE7 /home/jetson/ros_ws/scratchpad/rival/batch7.log; do sleep 10; done
unset MINICAR_SLOPE_GAP MINICAR_EXTRA_WALLS
run() { tag=$1; tune=$2; shift 2; TUNE="$tune" bash $R/run.sh $tag 3 220 rpm_model_kind:=esc "$@" > /dev/null 2>&1
  echo "$tag $(grep -o '"total_time_s": [0-9.]*\|"body_contacts": [0-9]*\|"rescues": [0-9]*\|"body_clear_min_m": [0-9.-]*\|"body_min_xy": \[[^]]*\]\|"lap_times": \[[^]]*\]' $R/res_$tag.json | tr '\n' ' ')"; }
for i in 1 2 3; do
  run rv8_hoio_sr80_$i "$B0 mppi_controller.steer_realization=0.8" route_name:=outer_w_hoio
  run rv8_uw_sr80_$i "$B0 mppi_controller.steer_realization=0.8" route_name:=outer_uw
done
for i in 1 2; do run rv8_hoio_sr70_$i "$B0 mppi_controller.steer_realization=0.7" route_name:=outer_w_hoio; done
echo ALLDONE8
