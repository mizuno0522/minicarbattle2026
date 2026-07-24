#!/bin/bash
# クリーンビルド (メッセージ定義を変更したときはこちら)
set -e
cd "$(dirname "$0")/../ros_ws"
rm -rf build install log
colcon build --symlink-install
echo ""
echo "クリーンビルド完了。以下を実行してください:"
echo "  source install/setup.bash"
