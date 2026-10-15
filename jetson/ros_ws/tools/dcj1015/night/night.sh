#!/bin/bash
# 2026-10-15〜16 夜: ダブルカルダン後の近道の速さ上げを N 増しで詰める。条件を 1 周ずつ順に回す (途中で止めても本数がそろう)。
# 結果: night.log (1 本 1 行)、録画・res は ~/ros_ws/scratchpad/sim_real1012/{bag,res}_n_*。集計は summarize.py
R=/home/jetson/ros_ws/scratchpad/sim_real1012
D=/home/jetson/ros_ws/scratchpad/dcj1015/night
ROUNDS=${ROUNDS:-20}
export MINICAR_SLOPE_GAP=6.35,7.35
export MINICAR_EXTRA_WALLS=7.25,2.08,8.20,2.08,7.35,3.10,8.25,3.10,7.10,4.53,8.15,4.53,3.50,3.45,4.15,3.45
len() { python3 -c "import yaml;print(yaml.safe_load(open('/home/jetson/ros_ws/src/minicar_planning/config/route.yaml'))['$1']['total_length_m'])"; }
SC="route_name:=scg_r085 lap_length_m:=$(len scg_r085)"
HO="route_name:=outer_w_hoio lap_length_m:=$(len outer_w_hoio)"
FAST="v_max:=4.0 real_v_max:=4.8 rpm_model_v_max:=4.1 rpm_model_max_throttle:=0.48"
DEC3="mppi_controller.decel=3.0 mppi_controller.rollout_a_decel=3.0 local_planner.decel=3.0"
AY() { echo "mppi_controller.ay_limit=$1 local_planner.ay_limit=$1"; }
SR() { echo "mppi_controller.steer_realization=$1"; }
CB="mppi_controller.delay_comp_s=0.15 mppi_controller.w_head=20.0"
F55="$CB $(SR 0.75) $(AY 5.5) $DEC3"
MOD="$CB $(SR 0.75) $(AY 4.5)"            # 控えめな速さ (直線 3.0・減速は既定 2.0)
run() { g=$1; tag=$2; tune=$3; shift 3
  if [ -n "$SKIP_TO" ]; then [ "$tag" = "$SKIP_TO" ] && SKIP_TO= || return 0; fi   # 再開: この tag まで飛ばす
  grep -q "^$g $tag " $D/night.log && return 0   # 再開: night.log に済んだ行がある tag は飛ばす
  t0=$(date +%s)
  TUNE="$tune" timeout -k 30 600 bash $R/run.sh $tag 3 220 rpm_model_kind:=esc "$@" > /dev/null 2>&1
  echo "$g $tag $(date +%H:%M) $(( $(date +%s) - t0 ))s $(grep -o '"total_time_s": [0-9.]*\|"body_contacts": [0-9]*\|"rescues": [0-9]*\|"body_clear_min_m": [0-9.-]*\|"lap_times": \[[^]]*\]' $R/res_$tag.json 2>/dev/null | tr '\n' ' ')" >> $D/night.log; }
for r in $(seq ${START:-1} $ROUNDS); do
  run A n_A_${r}a "$F55" vehicle:=m05dcj_z30d1 $SC $FAST
  run B n_B_$r    "$F55" vehicle:=m05dcj_s0_z30d1 $SC $FAST
  run C n_C_$r    "$F55" vehicle:=m05dcj_z25d1 $SC $FAST
  run D n_D_$r    "$F55" vehicle:=m05dcj_s0_z25d1 $SC $FAST
  run E n_E_$r    "$F55" vehicle:=m05dcj90_z30d1 $SC $FAST
  run F n_F_$r    "$F55" vehicle:=m05dcj_weak_z30d1 $SC $FAST
  run A n_A_${r}b "$F55" vehicle:=m05dcj_z30d1 $SC $FAST
  run G n_G_$r    "$CB $(SR 0.75) $(AY 5.0) $DEC3" vehicle:=m05dcj_z30d1 $SC $FAST
  run H n_H_$r    "mppi_controller.delay_comp_s=0.13 mppi_controller.w_head=20.0 $(SR 0.75) $(AY 5.5) $DEC3" vehicle:=m05dcj_z30d1 $SC $FAST
  run I n_I_$r    "$CB $(SR 0.80) $(AY 5.5) $DEC3" vehicle:=m05dcj_z30d1 $SC $FAST
  run J n_J_$r    "$MOD" vehicle:=m05dcj $SC
  run K n_K_$r    "$MOD" vehicle:=m05dcj $HO
  run L n_L_$r    "$MOD" vehicle:=m05dcj $SC v_max:=1.5
done
echo ALLDONE >> $D/night.log
python3 $D/summarize.py > $D/summary.md 2>&1
