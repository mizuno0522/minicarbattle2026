#!/bin/bash
# 坂の開口を実物の位置 (6.35〜7.35) にし、図面に無い物 (LiDAR で見つけた 4 か所) を sim の壁に足して近道を比べる (2026-10-15)
R=/home/jetson/ros_ws/scratchpad/sim_real1012
BASE="mppi_controller.delay_comp_s=0.10 mppi_controller.ay_limit=4.5 local_planner.ay_limit=4.5"
until grep -q ALLDONE4 /home/jetson/ros_ws/scratchpad/rival/batch4.log; do sleep 10; done
export MINICAR_SLOPE_GAP=6.35,7.35
export MINICAR_EXTRA_WALLS=7.25,2.08,8.20,2.08,7.35,3.10,8.25,3.10,7.10,4.53,8.15,4.53,3.50,3.45,4.15,3.45
run() { tag=$1; shift; TUNE="$BASE" bash $R/run.sh $tag 3 220 rpm_model_kind:=esc "$@" > /dev/null 2>&1
  echo "$tag $(grep -o '"total_time_s": [0-9.]*\|"body_contacts": [0-9]*\|"rescues": [0-9]*\|"body_min_xy": \[[^]]*\]\|"body_contact_xy": \[[^]]*\]*\|"lap_times": \[[^]]*\]' $R/res_$tag.json | tr '\n' ' ')"; }
len() { python3 -c "import yaml;print(yaml.safe_load(open('/home/jetson/ros_ws/src/minicar_planning/config/route.yaml'))['$1']['total_length_m'])"; }
for i in 1 2 3; do
  for rn in sc2_a sc2_b; do run rv5_${rn}_$i route_name:=$rn lap_length_m:=$(len $rn); done
done
for i in 1 2; do run rv5_scg_r085_$i route_name:=scg_r085 lap_length_m:=$(len scg_r085); run rv5_hoio_$i route_name:=outer_w_hoio; done
echo ALLDONE5
