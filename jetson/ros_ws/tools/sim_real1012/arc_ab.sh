#!/bin/bash
# 前方制限 弧+止まれる速度 (front_arc) の A/B。yaml の cmd_arbiter に front_arc を一時的に足す
Y=/home/jetson/ros_ws/src/minicar_control/config/vehicle_m05real.yaml
set_arc() { sed -i '/^    front_arc: /d' $Y; sed -i "0,/^cmd_arbiter:\n*/{/^  ros__parameters:/{n;}}" $Y; python3 - "$1" <<'PY'
import sys
p="/home/jetson/ros_ws/src/minicar_control/config/vehicle_m05real.yaml"; s=open(p).read()
s=s.replace("cmd_arbiter:\n  ros__parameters:\n","cmd_arbiter:\n  ros__parameters:\n    front_arc: %s\n"%sys.argv[1],1)
open(p,'w').write(s)
PY
}
for t in $*; do
  case $t in A*) set_arc false;; B*) set_arc true;; esac
  bash /home/jetson/ros_ws/scratchpad/sim_real1012/run.sh arc_$t 3 150 route_name:=outer_u v_max:=2.0 rpm_model_max_throttle:=0.33 > /home/jetson/ros_ws/scratchpad/sim_real1012/out_arc_$t.txt 2>&1
done
sed -i '/^    front_arc: /d' $Y
echo all done
