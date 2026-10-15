#!/bin/bash
# 近道の作り直し (右の半径 0.9〜1.0、sc.py) を実機 1 本目の設定で 3 本ずつ (2026-10-15)
R=/home/jetson/ros_ws/scratchpad/sim_real1012
BASE="mppi_controller.delay_comp_s=0.10 mppi_controller.ay_limit=4.5 local_planner.ay_limit=4.5"
until grep -q ALLDONE /home/jetson/ros_ws/scratchpad/rival/batch.log; do sleep 10; done
run() { tag=$1; shift; TUNE="$BASE" bash $R/run.sh $tag 3 220 rpm_model_kind:=esc "$@" > /dev/null 2>&1
  echo "$tag $(grep -o '"total_time_s": [0-9.]*\|"body_contacts": [0-9]*\|"rescues": [0-9]*\|"body_clear_min_m": [0-9.]*\|"body_contact_xy": \[[^]]*\]*\|"lap_times": \[[^]]*\]' $R/res_$tag.json | tr '\n' ' ')"; }
for i in 1 2 3; do
  for rn in sc_r090 sc_r095 sc_r100; do
    L=$(python3 -c "import yaml;print(yaml.safe_load(open('/home/jetson/ros_ws/src/minicar_planning/config/route.yaml'))['$rn']['total_length_m'])")
    run rv2_${rn}_$i route_name:=$rn lap_length_m:=$L
  done
done
echo ALLDONE2
