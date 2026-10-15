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
# 速さを上げた設定 (rival/batch9 と同じ: 直線 4.0・減速 3.0・横加速度 4.5/5.5、スロットル上限 0.48 は外挿で未実測)
AY45="mppi_controller.ay_limit=4.5 local_planner.ay_limit=4.5"; AY55="mppi_controller.ay_limit=5.5 local_planner.ay_limit=5.5"
DEC3="mppi_controller.decel=3.0 mppi_controller.rollout_a_decel=3.0 local_planner.decel=3.0"
FAST="v_max:=4.0 real_v_max:=4.8 rpm_model_v_max:=4.1 rpm_model_max_throttle:=0.48"
B1="mppi_controller.delay_comp_s=0.10 $S75"
# ⑤〜L4 の北だけ速さの上限 (vehicle:=m05dcj_z20/25/30)、ほかは速さを上げた設定・横加速度 5.5
# 区間の手前の減速を惰行に合わせる (zone_decel 1.0)
# L1 の直線の振れ: MPPI の値を 1 つずつ (⑤上限 3.0・zone_decel 1.0、速さを上げた設定)
V="vehicle:=m05dcj_z30d1"
for i in 1 2; do
  run d6_dc15_$i "$B1 $AY55 $DEC3 mppi_controller.delay_comp_s=0.15" $V $SC $FAST
  run d6_wh20_$i "$B1 $AY55 $DEC3 mppi_controller.w_head=20.0" $V $SC $FAST
  run d6_wd88_$i "$B1 $AY55 $DEC3 mppi_controller.w_dsteer=88.0" $V $SC $FAST
  run d6_tau30_$i "$B1 $AY55 $DEC3 mppi_controller.steer_tau_s=0.30" $V $SC $FAST
done
echo ALLDONE6
