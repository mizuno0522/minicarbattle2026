#!/bin/bash
# 走行を止めてスタックを落とす。パターンの [ ] は pgrep / pkill が自分のシェルに当たらないため
source /opt/ros/humble/setup.bash; source /home/jetson/ros_ws/install/setup.bash; source /home/jetson/ros_ws/scratchpad/realcar_run/car_env.sh
export PYTHONNOUSERSITE=1
timeout 3 ros2 topic pub -1 /run std_msgs/msg/Bool "data: false" >/dev/null 2>&1
sleep 0.5
pkill -TERM -f '[r]un_watch.py'
pkill -INT -f '[r]os2 bag record'
sleep 2
pkill -TERM -f '[r]os2 launch minicar'
sleep 3
pkill -TERM -f 'ros_ws/install/[m]inicar_'
pkill -TERM -f '[u]rg_node_driver'
pkill -TERM -f '[r]plidar_node'
pkill -TERM -f '[s]can_floor_filter.py'
pkill -TERM -f '[s]can_tilt_filter.py'
sleep 3
pkill -KILL -f 'ros_ws/install/[m]inicar_'
pkill -KILL -f '[u]rg_node_driver'
pkill -KILL -f '[r]plidar_node'
echo "残り: $(pgrep -f 'ros_ws/install/[m]inicar_|[u]rg_node_driver|[r]os2 launch minicar|[s]can_floor_filter|[s]can_tilt_filter' | wc -l)"
