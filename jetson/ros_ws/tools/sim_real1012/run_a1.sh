#!/bin/bash
# 実機 10/12 の構成 (outer_u・v 3.0・vehicle m05real) で sim の予選を 1 本走らせて採点し、bag も残す。
#   (run_a1.sh: RPLIDAR A1M8 の模擬 (A1=1) + scan_deskew.py。A1 が空なら従来の 20 Hz の LiDAR)
#   [TUNE=...] run.sh <tag> <laps> <timeout_s> [launch 引数... (common.txt の後ろに足す・上書き)]
WS=/home/jetson/ros_ws
D=$WS/scratchpad/sim_real1012
tag=$1; laps=$2; tmo=$3; shift 3
source /opt/ros/humble/setup.bash
source $WS/install/setup.bash
export PYTHONNOUSERSITE=1
# DDS_LO=1 (既定): ループバックだけで通信 (cyclonedds_lo.xml)。無線 LAN のアドレスが変わると sim の採点が空になるため
[ "${DDS_LO:-1}" = 1 ] && export CYCLONEDDS_URI=file://$D/cyclonedds_lo.xml
p=$($WS/tools/own_stack_pids.sh); [ -n "$p" ] && kill -9 $p
pkill -INT -f "ros2 bag record -o $D/bag_" ; sleep 2   # 前の回の録画が残っていたら閉じる
ARGS="$(cat $D/common.txt) $*"
SIMSCAN=""; [ -n "$A1" ] && SIMSCAN="scan_deskew:=false scan_topic:=/scan_a1 lidar_rolling:=true lidar_rate_hz:=7.2 lidar_res_deg:=0.333333 lidar_fov_deg:=359.666667 lidar_noise_ratio:=0.005"
rn=outer_u; for x in $ARGS; do case "$x" in route_name:=*) rn=${x#route_name:=};; esac; done
ros2 launch minicar_sim sim.launch.py rviz:=false fusion:=true qualify_laps:=99 $ARGS $SIMSCAN > $D/launch_$tag.log 2>&1 &
# ✎ 11/4: LiDAR は /scan_raw に出し、床除去のフィルタ (実機と同じノード) を挟む。FARGS でフィルタのパラメータ
[ -n "$A1" ] && python3 $WS/src/minicar_fusion/scripts/scan_deskew.py --ros-args $FARGS > $D/filter_$tag.log 2>&1 &
FPID=$!
sleep 14
rm -rf $D/bag_$tag
ros2 bag record -o $D/bag_$tag /sim/odom_truth /fusion/odom /actuator_cmd /last_lap_time /rosout /imu/yaw_rate /arbiter/speed_target /fusion/loc_doubt /sim/time /imu/accel_peak /sim/wall_contact /sim/wall_hits /behavior/recovery_started /arbiter/selected_source > $D/rec_$tag.log 2>&1 &
REC=$!
sleep 2
# TUNE="mppi_controller.ay_limit=4.1 local_planner.ay_limit=4.1 ..." で、発進の前に走行中に変えられる値 (live_params) を入れる
for kv in $TUNE; do nd=${kv%%.*}; r=${kv#*.}; timeout 10 ros2 param set /$nd ${r%%=*} ${r#*=} >> $D/launch_$tag.tune 2>&1; done
for i in 1 2; do timeout 30 ros2 topic pub --times 6 --rate 2 /run std_msgs/Bool 'data: true' >/dev/null 2>&1; sleep 1; done
timeout -k 10 $((tmo + 90)) python3 $WS/src/minicar_sim/scripts/bench_eval.py --laps $laps --timeout $tmo --no-shortcut --route-name $rn --out $D/res_$tag.json > $D/eval_$tag.log 2>&1
kill -INT $REC; sleep 3; kill $FPID 2>/dev/null
p=$($WS/tools/own_stack_pids.sh); [ -n "$p" ] && kill -9 $p
echo "done $tag"; head -c 2500 $D/res_$tag.json 2>/dev/null
