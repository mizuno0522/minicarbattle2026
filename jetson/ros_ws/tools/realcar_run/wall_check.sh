#!/bin/bash
# 練習の録画から、地図の壁 1 枚ごとのずれ [cm] を出す (2026-11-07 夜)。★スタックを止めて録画を閉じてから打つ (録画中に読むと recorder が落ちる)。
#   bash wall_check.sh            いちばん新しい録画
#   bash wall_check.sh <bag>      録画を指定
S="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/humble/setup.bash; source /home/jetson/ros_ws/install/setup.bash; export PYTHONNOUSERSITE=1
B=${1:-$(ls -dt ~/bags/*_qualify | head -1)}
pgrep -f '[r]os2 bag record' >/dev/null && { echo "★ 録画中。bash $S/stop_all.sh で止めてから"; exit 1; }
[ -e "$B/metadata.yaml" ] || echo "（metadata が無い: 録画が閉じていない可能性。読めなければ curv1105/recover.py で取り出す）"
T=$S/truth_$(basename $B).npz
[ -e "$T" ] || { echo "LiDAR を地図に当て直す (1〜3 分)..."; python3 $S/scan_truth.py $B 2>&1 | grep -v -i warn | tail -2; }
python3 $S/wall_offset.py $B $T 2>&1 | grep -v -i warn
echo "→ ★ の壁 (10 cm 以上) は地図を直す候補。直すのは Claude に依頼 (sim で 1 本通してから使う)"
