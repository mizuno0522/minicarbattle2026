#!/bin/bash
# go_stop.py を傾き入り sim (ドメイン 61) で確かめる。usage: gostop_sim.sh <tag> [go_stop.py の引数]
WS=/home/jetson/ros_ws; D=$WS/scratchpad/sim_real1012; tag=$1; shift
source /opt/ros/humble/setup.bash; source $WS/install/setup.bash
export PYTHONNOUSERSITE=1 ROS_DOMAIN_ID=61 CYCLONEDDS_URI=file://$D/cyclonedds_lo.xml
p=$($WS/tools/own_stack_pids.sh); [ -n "$p" ] && kill -9 $p
TILT="lidar_height_m:=0.08 lidar_pitch_deg:=0.93 lidar_roll_deg:=0.5 lidar_pitch_per_decel_deg:=0.2 lidar_vib_deg:=0.25"
ros2 launch minicar_sim sim.launch.py rviz:=false fusion:=true qualify_laps:=99 $(cat $D/common.txt) $TILT scan_topic:=/scan_raw > $D/gs_launch_$tag.log 2>&1 &
sleep 14
pkill -TERM -f '[c]md_arbiter'; sleep 1
rm -rf $D/gs_bag_$tag; ros2 bag record -o $D/gs_bag_$tag /sim/odom_truth /actuator_cmd /scan_raw /imu/pitch > /dev/null 2>&1 & REC=$!
sleep 2
python3 -u $WS/scratchpad/realcar_run/go_stop.py "$@"
sleep 1; kill -INT $REC; sleep 3
p=$($WS/tools/own_stack_pids.sh); [ -n "$p" ] && kill -9 $p
echo done
