#!/bin/bash
# 起動後のハードウェア点検 (中身の点検)。check_hw.sh (起動前の接続確認) の次にやる。
#
# 先に別の端末でドライバ・センサを起動しておく:
#   ros2 launch minicar_bringup calibration.launch.py     # --actuators / --motor-test はこちらで
#   (LiDAR も見るなら ros2 launch minicar_hw lidar.launch.py を足す。race.launch.py でも静止点検はできる)
#
# 使い方: ./jetson/scripts/check_live.sh [hw_live_check.py の引数]
#   ./jetson/scripts/check_live.sh                    # 静止点検 15 秒
#   ./jetson/scripts/check_live.sh --duration 60 --heading-deg 0 --mag-turn
#   ./jetson/scripts/check_live.sh --motor-test --actuators   # ★車輪を浮かせて★
# 終了コード: ★NG があれば 1、中断は 2。

HERE="$(cd "$(dirname "$0")" && pwd)"
WS="$(cd "$HERE/../ros_ws" && pwd)"

# build.sh と同じく ~/.local の pip パッケージを ROS に見せない
export PYTHONNOUSERSITE=1
if [ -z "${ROS_DISTRO:-}" ]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
fi
if [ -f "$WS/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$WS/install/setup.bash"
else
  echo "★ $WS/install/setup.bash がありません。先に ./jetson/scripts/build.sh"
  exit 1
fi

exec python3 "$WS/tools/hw_live_check.py" "$@"
