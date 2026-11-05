#!/bin/bash
# arc_ab.sh の続き。V=速度 (既定 2.0)
Y=/home/jetson/ros_ws/src/minicar_control/config/vehicle_m05real.yaml
set_arc() { sed -i "s/^    front_arc: .*/    front_arc: $1/" $Y; }
V=${V:-2.0}  # MT=スロットル上限 (既定 0.33)
for t in $*; do
  case $t in A*) set_arc false;; B*) set_arc true;; esac
  bash /home/jetson/ros_ws/scratchpad/sim_real1012/run.sh arc_$t 3 150 route_name:=outer_u v_max:=$V rpm_model_max_throttle:=${MT:-0.33} > /home/jetson/ros_ws/scratchpad/sim_real1012/out_arc_$t.txt 2>&1
  echo "$t $(grep -c '強制ブレーキ' launch_arc_$t.log)" >> aeb_count.txt
done
echo all done
