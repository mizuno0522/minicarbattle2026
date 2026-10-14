#!/bin/bash
# replay_fusion.sh と同じ机上の再現。車輪の距離を録画のまま (rec) か、/actuator_cmd から式で作り直す (lag / esc) かを選べる。
# usage: replay_fusion2.sh <bag> <出力名> <domain> <開始オフセット秒> <再生秒> <rec|lag|esc> [sensor_fusion の追加パラメータ -p a:=b ...]
BAG=$1; OUT=$2; DOM=$3; OFF=$4; DUR=$5; WH=$6; shift 6
source /opt/ros/humble/setup.bash; source /home/jetson/ros_ws/install/setup.bash
# ROS_LOCALHOST_ONLY: 無線 LAN のアドレスが変わると DDS の送信が失敗し続け、再生が終わらなくなる (2026-10-14)
export PYTHONNOUSERSITE=1 ROS_DOMAIN_ID=$DOM OPENBLAS_NUM_THREADS=1 ROS_LOCALHOST_ONLY=1
HERE="$(cd "$(dirname "$0")" && pwd)"; rm -rf $HERE/$OUT
F=/home/jetson/ros_ws/install/minicar_fusion/share/minicar_fusion/config
ros2 run minicar_fusion sensor_fusion.py --ros-args --params-file $F/fusion.yaml --params-file $F/fusion_safe.yaml \
  -p use_sim_time:=true -p use_scan_matching:=true -p stall_flag:=true -p zero_wheel_stop_s:=1.0 -p wheel_speed_window_s:=0.3 \
  -p map_wall_tol_m:=0.30 "$@" > $HERE/$OUT.log 2>&1 &
FP=$!
TOP="/scan /imu/yaw_rate /imu/mag /imu/data_raw /imu/is_still /odom /odom/reset /surface_state/fast /run /actuator_cmd /active_controller"
WP=
if [ "$WH" = rec ]; then TOP="$TOP /sensors/wheel_distance"; else python3 $HERE/wheel_model_node.py $WH ${CAP:-0.38} > $HERE/$OUT.wheel.log 2>&1 & WP=$!; fi
ros2 bag record -o $HERE/$OUT /fusion/odom /fusion/state /fusion/reloc_jump /fusion/loc_doubt --use-sim-time > /dev/null 2>&1 &
RP=$!
sleep 4
timeout -k 5 $DUR ros2 bag play $BAG --clock 200 --start-offset $OFF --topics $TOP > /dev/null 2>&1
kill -INT $RP; sleep 2; pkill -TERM -P $FP; kill -TERM $FP $WP; sleep 1
grep -E "再位置決め|WARN" $HERE/$OUT.log | cut -c1-160 | head -4
