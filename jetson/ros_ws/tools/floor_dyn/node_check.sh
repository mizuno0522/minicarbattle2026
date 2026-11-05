#!/bin/bash
# 動的版ノードを録画で動かす (ドメイン 63・localhost 限定。実機のドメイン 52 とは別)
export ROS_DOMAIN_ID=63 ROS_LOCALHOST_ONLY=1 PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash; source /home/jetson/ros_ws/install/setup.bash
R=/home/jetson/ros_ws/scratchpad/realcar_run; O=/home/jetson/ros_ws/scratchpad/floor_dyn/node_out; rm -rf $O
python3 $R/scan_floor_filter.py --ros-args -p enable:=true > node_filter.log 2>&1 & FP=$!
sleep 3
ros2 bag record -o $O /scan /scan_floor_filter/state > rec.log 2>&1 & RP=$!
sleep 2
timeout 70 ros2 bag play $1 --topics /scan_raw /fusion/odom /fusion/loc_doubt --start-offset ${2:-60} > play.log 2>&1
python3 $R/floor_check.py --apply > floor_check.log 2>&1   # 再生後なので /scan_raw は来ない → 「来ない」で終わるはず
ros2 param get /scan_floor_filter enable; ros2 param get /scan_floor_filter a
kill -INT $RP; sleep 2; kill -INT $FP; sleep 1
