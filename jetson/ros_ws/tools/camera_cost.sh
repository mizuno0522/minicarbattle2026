#!/bin/bash
# カメラ有無で 1 本ずつ走らせて camera_cost.py で計測する。
set +u
WS=/home/jetson/ros_ws
source /opt/ros/humble/setup.bash
source $WS/install/setup.bash

run_case () {
  tag=$1; shift
  pids=$("$(dirname "$0")/own_stack_pids.sh" 'lib/[m]inicar|bin/ros2 launch [m]inicar')   # このワークスペースのものだけ
  [ -n "$pids" ] && kill -9 $pids
  sleep 3
  ros2 launch minicar_sim sim.launch.py narrow_divider:=true arrow_dir:=center \
      fusion:=true qualify_laps:=99 rviz:=false "$@" > /tmp/cc_$tag.log 2>&1 &
  sleep 13
  for i in 1 2; do
    ros2 topic pub --times 6 --rate 2 /run std_msgs/Bool "data: true" > /dev/null 2>&1
    sleep 1
  done
  sleep 5    # 走り出しの過渡を外す
  python3 $WS/scratchpad/camera_cost.py --seconds 75 --tag $tag \
      --simlog /tmp/cc_$tag.log > /tmp/cc_$tag.out 2>&1
  echo "MEASURED $tag"
  pids=$("$(dirname "$0")/own_stack_pids.sh" 'lib/[m]inicar|bin/ros2 launch [m]inicar')   # このワークスペースのものだけ
  [ -n "$pids" ] && kill -9 $pids
  sleep 2
}

run_case nocam use_lidar:=true use_camera:=false
run_case full  use_lidar:=true use_camera:=true
echo "CAMCOST DONE"
