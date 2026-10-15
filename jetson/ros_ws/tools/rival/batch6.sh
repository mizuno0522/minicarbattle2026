#!/bin/bash
# MPPI の舵の実現率を車に合わせる (steer_realization 0.8: MPPI の見込み R 0.65 → 0.8) と近道・外周がどう変わるか (2026-10-15)
# sim は開口 6.35〜7.35 + 図面に無い物を壁に足した形
R=/home/jetson/ros_ws/scratchpad/sim_real1012
SR="mppi_controller.steer_realization=0.8"
BASE="mppi_controller.delay_comp_s=0.10 mppi_controller.ay_limit=4.5 local_planner.ay_limit=4.5 $SR"
DEC3="mppi_controller.decel=3.0 mppi_controller.rollout_a_decel=3.0 local_planner.decel=3.0"
FAST="v_max:=4.0 real_v_max:=4.8 rpm_model_v_max:=4.1 rpm_model_max_throttle:=0.48"
until grep -q ALLDONE5 /home/jetson/ros_ws/scratchpad/rival/batch5.log; do sleep 10; done
export MINICAR_SLOPE_GAP=6.35,7.35
export MINICAR_EXTRA_WALLS=7.25,2.08,8.20,2.08,7.35,3.10,8.25,3.10,7.10,4.53,8.15,4.53,3.50,3.45,4.15,3.45
run() { tag=$1; tune=$2; shift 2; TUNE="$tune" bash $R/run.sh $tag 3 220 rpm_model_kind:=esc "$@" > /dev/null 2>&1
  echo "$tag $(grep -o '"total_time_s": [0-9.]*\|"body_contacts": [0-9]*\|"rescues": [0-9]*\|"body_min_xy": \[[^]]*\]\|"body_contact_xy": \[[^]]*\]*\|"lap_times": \[[^]]*\]' $R/res_$tag.json | tr '\n' ' ')"; }
len() { python3 -c "import yaml;print(yaml.safe_load(open('/home/jetson/ros_ws/src/minicar_planning/config/route.yaml'))['$1']['total_length_m'])"; }
for i in 1 2 3; do
  run rv6_sc2a_$i "$BASE" route_name:=sc2_a lap_length_m:=$(len sc2_a)
  run rv6_scg085_$i "$BASE" route_name:=scg_r085 lap_length_m:=$(len scg_r085)
done
for i in 1 2; do run rv6_hoio_$i "$BASE" route_name:=outer_w_hoio; done
echo ALLDONE6
