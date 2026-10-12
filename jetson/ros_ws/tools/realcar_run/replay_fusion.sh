#!/bin/bash
# bag のセンサ入力だけを sensor_fusion に再生し、/fusion/odom と /fusion/state を録り直す (机上の再現)。
# usage: replay_fusion.sh <bag> <出力名> <domain> <開始オフセット秒> <再生秒> [sensor_fusion の追加パラメータ -p a:=b ...]
BAG=$1; OUT=$2; DOM=$3; OFF=$4; DUR=$5; shift 5
source /opt/ros/humble/setup.bash; source /home/jetson/ros_ws/install/setup.bash
export PYTHONNOUSERSITE=1 ROS_DOMAIN_ID=$DOM OPENBLAS_NUM_THREADS=1
HERE="$(cd "$(dirname "$0")" && pwd)"; rm -rf $HERE/$OUT
F=/home/jetson/ros_ws/install/minicar_fusion/share/minicar_fusion/config
ros2 run minicar_fusion sensor_fusion.py --ros-args --params-file $F/fusion.yaml --params-file $F/fusion_safe.yaml \
  -p use_sim_time:=true -p use_scan_matching:=true -p stall_flag:=true -p zero_wheel_stop_s:=1.0 -p wheel_speed_window_s:=0.3 \
  "$@" > $HERE/$OUT.log 2>&1 &
FP=$!
ros2 bag record -o $HERE/$OUT /fusion/odom /fusion/state /fusion/reloc_jump /fusion/loc_doubt --use-sim-time > /dev/null 2>&1 &
RP=$!
sleep 4
timeout $DUR ros2 bag play $BAG --clock 200 --start-offset $OFF --topics /scan /imu/yaw_rate /imu/mag /imu/data_raw /imu/is_still \
  /sensors/wheel_distance /odom /odom/reset /surface_state/fast /run /actuator_cmd /active_controller > /dev/null 2>&1
kill -INT $RP; sleep 2; pkill -TERM -P $FP; kill -TERM $FP; sleep 1
grep -E "再位置決め|WARN" $HERE/$OUT.log | cut -c1-160 | head -8
