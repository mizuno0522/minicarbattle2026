#!/bin/bash
# 待機起動 (発進はしない)。usage: standby.sh <start_lane 1|2|3> [race.launch.py の追加引数]
# 既定は 2026-10-12 の予選 3 周 55.81 秒の構成 (経路 outer_u・直線 3.0 m/s)。変えるときは ROUTE= / VMAX= を前に付ける
S="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/humble/setup.bash; source /home/jetson/ros_ws/install/setup.bash
export PYTHONNOUSERSITE=1 MINICAR_SCAN_TOPIC=/scan_raw
LANE=${1:-1}; shift
nohup python3 $S/scan_floor_filter.py > $S/filter.log 2>&1 &
nohup ros2 launch minicar_bringup race.launch.py mode:=qualify start_lane:=$LANE route_name:=${ROUTE:-outer_u} v_max:=${VMAX:-3.0} vehicle:=m05real map_wall_tol_m:=0.30 scan_latency_s:=0.11 "$@" > $S/race_run.log 2>&1 &
echo "起動した (lane $LANE)。ログ: $S/race_run.log"
