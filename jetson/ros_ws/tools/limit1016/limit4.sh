#!/bin/bash
# 10/16 限界の掃引 その 4: 舵のトリムを実機と同じ写像 (中心だけ移す、端は不変) で作り直して回し直す
R=/home/jetson/ros_ws/scratchpad/sim_real1012
D=/home/jetson/ros_ws/scratchpad/limit1016
export MINICAR_SLOPE_GAP=6.35,7.35
export MINICAR_EXTRA_WALLS=7.25,2.08,8.20,2.08,7.35,3.10,8.25,3.10,7.10,4.53,8.15,4.53,3.50,3.45,4.15,3.45
SC="route_name:=scg_r085 lap_length_m:=27.955"
V() { v=$1; echo "v_max:=$v real_v_max:=4.8 rpm_model_v_max:=$(python3 -c "print(round($v+0.05,2))") rpm_model_max_throttle:=$(python3 -c "print(round($v/10+0.08,3))")"; }
T() { echo "mppi_controller.delay_comp_s=0.15 mppi_controller.w_head=20.0 mppi_controller.steer_realization=0.75 mppi_controller.ay_limit=$1 local_planner.ay_limit=$1 mppi_controller.decel=$2 mppi_controller.rollout_a_decel=$2 local_planner.decel=$2"; }
run() { tag=$1; tune=$2; shift 2
  grep -q " $tag " $D/limit.log 2>/dev/null && return 0
  t0=$(date +%s)
  TUNE="$tune" timeout -k 30 600 bash $R/run.sh $tag 3 220 rpm_model_kind:=esc "$@" > /dev/null 2>&1
  echo "$G $tag $(date +%H:%M) $(( $(date +%s) - t0 ))s $(python3 -c "
import json;r=json.load(open('$R/res_$tag.json'));print(r['total_time_s'],r['lap_times'],'救済',r['rescues'],'接触',r['body_contacts'],'すき間',r['body_clear_min_m'],'rt',r['rt_factor'],'p95',r['mppi_solve_p95_ms'],r['body_contact_xy'][:3])" 2>/dev/null)" >> $D/limit.log; }
while pgrep -f '[r]un.sh n_' >/dev/null; do sleep 5; done
for rep in ${REPS:-1 2 3}; do
  G=TA;  run l_TA2_$rep  "$(T 5.5 3.0)" vehicle:=m05dcj_trim_z30d1 $SC $(V 4.0)
  G=TS2; run l_TS2b_$rep "$(T 6.5 3.5)" vehicle:=m05dcj_trim_z30d1 $SC $(V 4.0)
  G=TZ;  run l_TZ_$rep   "$(T 5.5 3.0)" vehicle:=m05dcj_trimz35 $SC $(V 4.0)
done
echo DONE4 >> $D/limit.log
