#!/bin/bash
# 力学モデルのどこが効いているかの切り分け。
# qualify_full の条件で、sim.yaml を書き換えながら 1 本ずつ走らせる。
#   base   : 現行 (摩擦あり・スリップあり)
#   noslip : 車輪スリップをゼロに (オドメトリ誤差なし)
#   nofric : μ を全部 5.0 に (摩擦限界が効かない)
set +u
WS=/home/jetson/ros_ws
YAML=$WS/src/minicar_sim/config/sim.yaml
cp $YAML /tmp/sim_yaml_backup.yaml
source /opt/ros/humble/setup.bash
source $WS/install/setup.bash

run_case () {
  name=$1
  pids=$("$(dirname "$0")/own_stack_pids.sh" 'lib/[m]inicar|bin/ros2 launch [m]inicar')   # このワークスペースのものだけ
  [ -n "$pids" ] && kill -9 $pids
  sleep 3
  ros2 launch minicar_sim sim.launch.py narrow_divider:=true arrow_dir:=center \
      use_lidar:=true use_camera:=true fusion:=true qualify_laps:=99 rviz:=false \
      > /tmp/abl_$name.log 2>&1 &
  sleep 13
  for i in 1 2; do
    ros2 topic pub --times 6 --rate 2 /run std_msgs/Bool "data: true" > /dev/null 2>&1
    sleep 1
  done
  python3 $WS/src/minicar_sim/scripts/bench_eval.py --laps 3 --timeout 200 \
      --out /tmp/abl_$name.json > /dev/null 2>&1
  python3 - "$name" <<'PY'
import json, sys
n = sys.argv[1]
d = json.load(open(f'/tmp/abl_{n}.json'))
print(f"RESULT {n}: 完走={d['completed']} 成績={d['score_s']} "
      f"{d['lap_time_s']}s/周 接触={d['contacts']} 壁={d['min_clearance_m']} "
      f"低μ上={d['on_mu_low']} 跨ぎ={d['straddle']} 平均速度={d['speed_mean']}", flush=True)
PY
  pids=$("$(dirname "$0")/own_stack_pids.sh" 'lib/[m]inicar|bin/ros2 launch [m]inicar')   # このワークスペースのものだけ
  [ -n "$pids" ] && kill -9 $pids
  sleep 2
}

run_case base

sed -i -E 's/^    (slip_elastic|slip_runaway): .*/    \1: 0.0/' $YAML
run_case noslip
cp /tmp/sim_yaml_backup.yaml $YAML

sed -i -E 's/^    (mu_carpet|mu_turf|mu_slip_plate|mu_rough|mu_slope): .*/    \1: 5.0/' $YAML
run_case nofric
cp /tmp/sim_yaml_backup.yaml $YAML

echo "ABLATION DONE"
