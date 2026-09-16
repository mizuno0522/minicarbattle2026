#!/bin/bash
# Unity 描画プレイヤーをビルドする (PC 側のみ)。
#   1. course.py / sim.yaml → Assets/StreamingAssets/course.json
#   2. シーン・マテリアル生成 → Build/MinicarSim.x86_64
#
# course.py や sim.yaml のカメラ諸元を変えたら再実行すること。
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
UNITY="${UNITY:-$HOME/Unity/Hub/Editor/6000.0.83f1/Editor/Unity}"
PROJ="$HERE/MinicarSim"
LOG="$PROJ/Logs/build_player.log"

export PYTHONNOUSERSITE=1
python3 "$HERE/../jetson/ros_ws/src/minicar_sim/scripts/export_unity_course.py"

mkdir -p "$PROJ/Logs"
echo "Unity ビルド中 (初回は数分)... ログ: $LOG"
if "$UNITY" -batchmode -nographics -projectPath "$PROJ" \
     -executeMethod Minicar.EditorTools.MinicarBuild.SetupAndBuild \
     -logFile "$LOG"; then
  echo "完了: $PROJ/Build/MinicarSim.x86_64"
else
  echo "★ビルド失敗。エラー:" >&2
  grep -E "error CS|\[MinicarBuild\]|Error building" "$LOG" | head -20 >&2
  exit 1
fi
