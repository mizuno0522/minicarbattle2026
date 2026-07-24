#!/bin/bash
# ワークスペースのビルド
set -e
cd "$(dirname "$0")/../ros_ws"
colcon build --symlink-install
echo ""
echo "ビルド完了。以下を実行してください:"
echo "  source install/setup.bash"
