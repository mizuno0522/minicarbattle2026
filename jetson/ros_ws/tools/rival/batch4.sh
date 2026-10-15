#!/bin/bash
# 近道 scg_r085 (開口 6.35〜7.35) で、角の横加速度と直線の速さ・減速度を上げたときの効き目 (2026-10-15)
R=/home/jetson/ros_ws/scratchpad/sim_real1012
until grep -q ALLDONE3 /home/jetson/ros_ws/scratchpad/rival/batch3.log; do sleep 10; done
export MINICAR_SLOPE_GAP=6.35,7.35
B0="mppi_controller.delay_comp_s=0.10"
AY55="mppi_controller.ay_limit=5.5 local_planner.ay_limit=5.5"; AY45="mppi_controller.ay_limit=4.5 local_planner.ay_limit=4.5"
DEC3="mppi_controller.decel=3.0 mppi_controller.rollout_a_decel=3.0 local_planner.decel=3.0"
FAST="v_max:=4.0 real_v_max:=4.8 rpm_model_v_max:=4.1 rpm_model_max_throttle:=0.48"
L=$(python3 -c "import yaml;print(yaml.safe_load(open('/home/jetson/ros_ws/src/minicar_planning/config/route.yaml'))['scg_r085']['total_length_m'])")
run() { tag=$1; tune=$2; shift 2; TUNE="$tune" bash $R/run.sh $tag 3 220 rpm_model_kind:=esc route_name:=scg_r085 lap_length_m:=$L "$@" > /dev/null 2>&1
  echo "$tag $(grep -o '"total_time_s": [0-9.]*\|"body_contacts": [0-9]*\|"rescues": [0-9]*\|"body_clear_min_m": [0-9.]*\|"body_min_xy": \[[^]]*\]\|"lap_times": \[[^]]*\]' $R/res_$tag.json | tr '\n' ' ')"; }
for i in 1 2; do
  run rv4_ay55_$i "$B0 $AY55"
  run rv4_v4d3_$i "$B0 $AY45 $DEC3" $FAST
  run rv4_ay55v4d3_$i "$B0 $AY55 $DEC3" $FAST
done
echo ALLDONE4
