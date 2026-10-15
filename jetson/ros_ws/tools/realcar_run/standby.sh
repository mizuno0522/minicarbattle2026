#!/bin/bash
# 待機起動 (発進はしない)。usage: standby.sh <start_lane 1|2|3> [race.launch.py の追加引数]
# 既定は 2026-10-12 の予選 3 周 55.81 秒の構成 (経路 outer_u・直線 3.0 m/s)。変えるときは ROUTE= / VMAX= を前に付ける
# ✎ 2026-10-14 (実機は未走行):
#   scan_latency_s 0.11 → 0.015。実機の LiDAR の遅れは 0.01〜0.02 s だった (録画 6 本)。この値は照合の姿勢の戻しにも使うので、
#   0.11 のままだと位置が 0.3 m 先行する。
#   EST=esc で速度の見積もりを実測の式に (既定 lag = 10/12 と同じ)。esc は見積もりが約 15% 下がるぶん実速度が上がる
#   (sim: 同じ 3.0 / 5.5 / 2.0 で 3 周 55.2〜56.9 → 53.4〜54.9 秒、横加速度 99% 点 4.0 → 4.8〜5.2)。最初の 1 本は
#   EST=esc で起動して tune.py ay=4.5 (10/12 に通した 1 つ下の段) から。目標を 2.6 / 4.1 / 1.5 に落とす案は sim で 62 秒と遅すぎた
S="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/humble/setup.bash; source /home/jetson/ros_ws/install/setup.bash; source /home/jetson/ros_ws/scratchpad/realcar_run/car_env.sh
export PYTHONNOUSERSITE=1 MINICAR_SCAN_TOPIC=/scan_raw
LANE=${1:-1}; shift
nohup python3 $S/scan_floor_filter.py > $S/filter.log 2>&1 &
nohup ros2 launch minicar_bringup race.launch.py mode:=qualify start_lane:=$LANE route_name:=${ROUTE:-outer_u} v_max:=${VMAX:-3.0} vehicle:=m05real map_wall_tol_m:=0.30 scan_latency_s:=${SCAN_LAT:-0.015} rpm_model_kind:=${EST:-lag} "$@" > $S/race_run.log 2>&1 &
echo "起動した (lane $LANE)。ログ: $S/race_run.log"
