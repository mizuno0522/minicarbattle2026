#!/bin/bash
# 仮定: ロッドを直して舵 ±0.95 (vehicle:=m05steer、曲がり方は外挿) にしたとき、近道が通るか (2026-10-15)
# sim は開口 6.35〜7.35 + 図面に無い物を壁に足した形
R=/home/jetson/ros_ws/scratchpad/sim_real1012
B0="mppi_controller.delay_comp_s=0.10 mppi_controller.ay_limit=4.5 local_planner.ay_limit=4.5"
until grep -q ALLDONE6 /home/jetson/ros_ws/scratchpad/rival/batch6.log; do sleep 10; done
export MINICAR_SLOPE_GAP=6.35,7.35
export MINICAR_EXTRA_WALLS=7.25,2.08,8.20,2.08,7.35,3.10,8.25,3.10,7.10,4.53,8.15,4.53,3.50,3.45,4.15,3.45
run() { tag=$1; tune=$2; shift 2; TUNE="$tune" bash $R/run.sh $tag 3 220 rpm_model_kind:=esc vehicle:=m05steer "$@" > /dev/null 2>&1
  echo "$tag $(grep -o '"total_time_s": [0-9.]*\|"body_contacts": [0-9]*\|"rescues": [0-9]*\|"body_min_xy": \[[^]]*\]\|"body_contact_xy": \[[^]]*\]*\|"lap_times": \[[^]]*\]' $R/res_$tag.json | tr '\n' ' ')"; }
len() { python3 -c "import yaml;print(yaml.safe_load(open('/home/jetson/ros_ws/src/minicar_planning/config/route.yaml'))['$1']['total_length_m'])"; }
for i in 1 2; do
  run rv7_sc2a_sr75_$i "$B0 mppi_controller.steer_realization=0.75" route_name:=sc2_a lap_length_m:=$(len sc2_a)
  run rv7_scg085_sr75_$i "$B0 mppi_controller.steer_realization=0.75" route_name:=scg_r085 lap_length_m:=$(len scg_r085)
  run rv7_sc2a_sr10_$i "$B0" route_name:=sc2_a lap_length_m:=$(len sc2_a)
  run rv7_hoio_sr75_$i "$B0 mppi_controller.steer_realization=0.75" route_name:=outer_w_hoio
done
echo ALLDONE7
