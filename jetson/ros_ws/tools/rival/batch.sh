#!/bin/bash
# Team2 比較 (2026-10-15): 近道 (shortcut) と 速さの上限を上げたときの sim 見積もり。実機 1 本目と同じ esc・補償 0.10・ay 4.5
R=/home/jetson/ros_ws/scratchpad/sim_real1012
BASE="mppi_controller.delay_comp_s=0.10 mppi_controller.ay_limit=4.5 local_planner.ay_limit=4.5"
SC="route_name:=shortcut use_shortcut:=true lap_length_m:=29.95"
# 速さの上限 4.0 (スロットル上限 0.48 の外挿・実機未測定)
FAST="v_max:=4.0 real_v_max:=4.8 rpm_model_v_max:=4.1 rpm_model_max_throttle:=0.48"
run() { tag=$1; shift; TUNE="$BASE" bash $R/run.sh $tag 3 220 rpm_model_kind:=esc "$@" > /dev/null 2>&1
  echo "$tag $(grep -o '"total_time_s": [0-9.]*\|"body_contacts": [0-9]*\|"rescues": [0-9]*\|"body_clear_min_m": [0-9.]*\|"lap_times": \[[^]]*\]' $R/res_$tag.json | tr '\n' ' ')"; }
for i in 1 2 3; do
  run rv_sc_$i $SC
  run rv_scfast_$i $SC $FAST
  run rv_hoiofast_$i route_name:=outer_w_hoio $FAST
done
echo ALLDONE
