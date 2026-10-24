#!/bin/bash
# Unity 描画プレイヤーをビルドする (PC 側のみ)。
#   1. course.py / sim.yaml → Assets/StreamingAssets/course.json
#   2. シーン・マテリアル生成 → Build/MinicarSim.x86_64 (Mac では Build/MinicarSim.app)
#
# course.py や sim.yaml のカメラ諸元を変えたら再実行すること。
# Mac では Editor のパスを UNITY= で渡す (docker/README.md)。
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
PROJ="$HERE/MinicarSim"
LOG="$PROJ/Logs/build_player.log"

export PYTHONNOUSERSITE=1
if [ "$(uname)" = Darwin ]; then
  UNITY="${UNITY:-/Applications/Unity/Hub/Editor/6000.0.83f1/Unity.app/Contents/MacOS/Unity}"
  OUT="$PROJ/Build/MinicarSim.app"
  # Mac の python には yaml が無いので、コースの書き出しは sim のコンテナで行う
  docker compose -f "$HERE/../docker/compose.yaml" run --rm -T sim \
    python3 jetson/ros_ws/src/minicar_sim/scripts/export_unity_course.py
else
  UNITY="${UNITY:-$HOME/Unity/Hub/Editor/6000.0.83f1/Editor/Unity}"
  OUT="$PROJ/Build/MinicarSim.x86_64"
  python3 "$HERE/../jetson/ros_ws/src/minicar_sim/scripts/export_unity_course.py"
fi

mkdir -p "$PROJ/Logs"
echo "Unity ビルド中 (初回は数分)... ログ: $LOG"
if "$UNITY" -batchmode -nographics -projectPath "$PROJ" \
     -executeMethod Minicar.EditorTools.MinicarBuild.SetupAndBuild \
     -logFile "$LOG"; then
  echo "完了: $OUT"
else
  echo "★ビルド失敗。エラー:" >&2
  grep -E "error CS|\[MinicarBuild\]|Error building" "$LOG" | head -20 >&2
  exit 1
fi
