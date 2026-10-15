#!/bin/bash
# ダブルカルダン・フルベアリング後の舵の見直し (2026-10-15 夜)。仮定の車 3 通り × 外周 / 近道、3 周
R=/home/jetson/ros_ws/scratchpad/sim_real1012
B0="mppi_controller.delay_comp_s=0.10 mppi_controller.ay_limit=4.5 local_planner.ay_limit=4.5"
export MINICAR_SLOPE_GAP=6.35,7.35
export MINICAR_EXTRA_WALLS=7.25,2.08,8.20,2.08,7.35,3.10,8.25,3.10,7.10,4.53,8.15,4.53,3.50,3.45,4.15,3.45
run() { tag=$1; tune=$2; shift 2; TUNE="$tune" bash $R/run.sh $tag 3 220 rpm_model_kind:=esc "$@" > /dev/null 2>&1
  echo "$tag $(grep -o '"total_time_s": [0-9.]*\|"body_contacts": [0-9]*\|"rescues": [0-9]*\|"body_clear_min_m": [0-9.-]*\|"body_min_xy": \[[^]]*\]\|"lap_times": \[[^]]*\]' $R/res_$tag.json | tr '\n' ' ')"; }
len() { python3 -c "import yaml;print(yaml.safe_load(open('/home/jetson/ros_ws/src/minicar_planning/config/route.yaml'))['$1']['total_length_m'])"; }
SC="route_name:=scg_r085 lap_length_m:=$(len scg_r085)"
HO="route_name:=outer_w_hoio lap_length_m:=$(len outer_w_hoio)"
S80="mppi_controller.steer_realization=0.8"; S75="mppi_controller.steer_realization=0.75"
for i in 1 2 3; do
  run d1_dcj_sc_sr80_$i "$B0 $S80" vehicle:=m05dcj $SC
  run d1_dcj_ho_sr80_$i "$B0 $S80" vehicle:=m05dcj $HO
done
for i in 1 2; do
  run d1_s0_sc_sr75_$i "$B0 $S75" vehicle:=m05dcj_s0 $SC
  run d1_s0_ho_sr75_$i "$B0 $S75" vehicle:=m05dcj_s0 $HO
  run d1_s0_sc_sr80_$i "$B0 $S80" vehicle:=m05dcj_s0 $SC
  run d1_dcj_sc_sr75_$i "$B0 $S75" vehicle:=m05dcj $SC
  run d1_d90_sc_sr80_$i "$B0 $S80" vehicle:=m05dcj90 $SC
  run d1_real_ho_sr80_$i "$B0 $S80" vehicle:=m05real $HO
done
echo ALLDONE1
