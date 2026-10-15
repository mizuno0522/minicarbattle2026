#!/bin/bash
# 坂の開口を実機の LiDAR で見た位置 (x 6.35〜7.35) にした sim (地図・壁とも MINICAR_SLOPE_GAP) で近道を比べる (2026-10-15)
R=/home/jetson/ros_ws/scratchpad/sim_real1012
BASE="mppi_controller.delay_comp_s=0.10 mppi_controller.ay_limit=4.5 local_planner.ay_limit=4.5"
until grep -q ALLDONE2 /home/jetson/ros_ws/scratchpad/rival/batch2.log; do sleep 10; done
export MINICAR_SLOPE_GAP=6.35,7.35
run() { tag=$1; shift; TUNE="$BASE" bash $R/run.sh $tag 3 220 rpm_model_kind:=esc "$@" > /dev/null 2>&1
  echo "$tag $(grep -o '"total_time_s": [0-9.]*\|"body_contacts": [0-9]*\|"rescues": [0-9]*\|"body_clear_min_m": [0-9.]*\|"body_min_xy": \[[^]]*\]\|"lap_times": \[[^]]*\]' $R/res_$tag.json | tr '\n' ' ')"; }
len() { python3 -c "import yaml;print(yaml.safe_load(open('/home/jetson/ros_ws/src/minicar_planning/config/route.yaml'))['$1']['total_length_m'])"; }
for i in 1 2 3; do
  for rn in scg_r085 scg_r090; do run rv3_${rn}_$i route_name:=$rn lap_length_m:=$(len $rn); done
done
for i in 1 2; do run rv3_sc_r090_$i route_name:=sc_r090 lap_length_m:=$(len sc_r090); done
run rv3_hoio_1 route_name:=outer_w_hoio
echo ALLDONE3
