#!/bin/bash
# 仮定: 舵 ±0.95 (m05steer) + 実現率 0.75 + 近道 scg_r085 で、直線の速さ・減速度・横加速度を上げたとき (2026-10-15)
R=/home/jetson/ros_ws/scratchpad/sim_real1012
B0="mppi_controller.delay_comp_s=0.10 mppi_controller.steer_realization=0.75"
AY45="mppi_controller.ay_limit=4.5 local_planner.ay_limit=4.5"; AY55="mppi_controller.ay_limit=5.5 local_planner.ay_limit=5.5"
DEC3="mppi_controller.decel=3.0 mppi_controller.rollout_a_decel=3.0 local_planner.decel=3.0"
FAST="v_max:=4.0 real_v_max:=4.8 rpm_model_v_max:=4.1 rpm_model_max_throttle:=0.48"
until grep -q ALLDONE8 /home/jetson/ros_ws/scratchpad/rival/batch8.log; do sleep 10; done
export MINICAR_SLOPE_GAP=6.35,7.35
export MINICAR_EXTRA_WALLS=7.25,2.08,8.20,2.08,7.35,3.10,8.25,3.10,7.10,4.53,8.15,4.53,3.50,3.45,4.15,3.45
L=$(python3 -c "import yaml;print(yaml.safe_load(open('/home/jetson/ros_ws/src/minicar_planning/config/route.yaml'))['scg_r085']['total_length_m'])")
run() { tag=$1; tune=$2; shift 2; TUNE="$tune" bash $R/run.sh $tag 3 220 rpm_model_kind:=esc vehicle:=m05steer route_name:=scg_r085 lap_length_m:=$L "$@" > /dev/null 2>&1
  echo "$tag $(grep -o '"total_time_s": [0-9.]*\|"body_contacts": [0-9]*\|"rescues": [0-9]*\|"body_clear_min_m": [0-9.-]*\|"body_min_xy": \[[^]]*\]\|"lap_times": \[[^]]*\]' $R/res_$tag.json | tr '\n' ' ')"; }
for i in 1 2; do
  run rv9_v4d3_$i "$B0 $AY45 $DEC3" $FAST
  run rv9_v4d3ay55_$i "$B0 $AY55 $DEC3" $FAST
done
echo ALLDONE9
