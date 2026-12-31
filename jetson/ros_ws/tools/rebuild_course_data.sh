#!/bin/bash
# コースの壁 (course.py) か参照線 (route.yaml) を直したあと、そこから作るものを順に作り直して食い違いを確かめる。
#   ./jetson/ros_ws/tools/rebuild_course_data.sh
#   1. route.yaml の ⑥矢印の左の分岐 (shortcut_arrow_left) を shortcut から作り直す
#   2. Q-attack の参照線 (route_attack.yaml) を route.yaml から作り直す (make_route_attack.sh)
#   3. 回帰の動く場面を相手の記録から作り直す (make_scenarios.py、unity/scenarios/moving.yaml)
#   4. Unity の course.json を書き直す (export_unity_course.py)
#   5. test_course_consistency.py (壁を横切る線・近すぎる線・書き直し忘れ)
# route.yaml そのもの (shortcut・outer と outer_u などの線) は作り直さない。壁を動かして線が近くなったら、
# make_route_driven.sh か route_from_driven.py margin --names で直してから、これを走らせる。
set -e
WS="$(cd "$(dirname "$0")/.." && pwd)"; REPO="$(cd "$WS/../.." && pwd)"
CFG=$WS/src/minicar_planning/config
export PYTHONNOUSERSITE=1
echo "== 1. shortcut_arrow_left";  python3 "$WS/src/minicar_planning/scripts/make_route.py" --add-arrow-branch "$CFG/route.yaml"
echo "== 2. route_attack.yaml";    "$WS/tools/make_route_attack.sh" | grep -v "^===" || true
echo "== 3. 動く場面";             python3 "$WS/tools/make_scenarios.py" | tail -n +1
echo "== 4. course.json";          python3 "$WS/src/minicar_sim/scripts/export_unity_course.py"
echo "== 5. 食い違いの確認";       python3 "$WS/src/minicar_sim/scripts/test_course_consistency.py"
