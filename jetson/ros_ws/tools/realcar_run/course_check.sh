#!/bin/bash
# コースに置いた直後の静止確認 (2026-11-07 作成、11/8 朝の練習 10 分用)。約 30 秒。車は動かさない。
#   arm.sh 済み・スタート位置 (P1 など) に置いた状態で打つ。発進 (start.sh) の前に必ず終える (走行中に打たない)。
# 見るもの:
#   1. 正面 ±6 度に床が写っていないか (LiDAR の前下がり)
#   2. 全方向の床の当てはめ (左前・右前に床が写っていないか)。図は course_check_<時刻>.png
#   3. 地図の壁に乗る点の割合と位置 (mount_chk.py、P1 発進時の過去の値と比べる)
S="$(cd "$(dirname "$0")" && pwd)"; cd "$S"
source /opt/ros/humble/setup.bash; source /home/jetson/ros_ws/install/setup.bash; source "$S/car_env.sh"; export PYTHONNOUSERSITE=1
pgrep -f '[r]os2 launch minicar' >/dev/null || { echo "★ 走行スタックが起動していない → bash $S/arm.sh <1|2|3>"; exit 1; }
T=$(date +%H%M%S)
echo "== 1. 正面の床 =="
timeout 20 python3 "$S/lidar_level.py" --ros --front --once 2>&1 | grep -v -i warn | tail -1
echo "== 2. 全方向の床 (図: $S/course_check_$T.png) =="
timeout 30 python3 "$S/lidar_level.py" --ros --n 40 --once --png "$S/course_check_$T.png" 2>&1 | grep -v -i "warn\|glyph\|savefig\|result =\|r, k" | tail -1
echo "== 3. 地図との合い方 =="
timeout 30 python3 "$S/mount_chk.py" 2>&1 | grep -v -i warn | tail -12
echo "判定の目安: 1 が「壁らしい」で 5 m 以上 / 2 が「床なし」か床が 8 m 以上 / 3 の壁に乗る点が過去の P1 と同程度 → 発進してよい"
