#!/bin/bash
# ワークスペースのビルド
set -e
# ~/.local の pip パッケージ (empy 4.x / numpy 2.x 等) が apt の ROS 依存を
# 上書きするとビルドも実行も壊れる (rosidl の BUFFERED_OPT エラー、cv2 の
# numpy.core.multiarray エラー)。ROS には apt 版だけを見せる。
export PYTHONNOUSERSITE=1
cd "$(dirname "$0")/../ros_ws"
colcon build --symlink-install
echo ""
echo "ビルド完了。以下を実行してください:"
echo "  source install/setup.bash"
