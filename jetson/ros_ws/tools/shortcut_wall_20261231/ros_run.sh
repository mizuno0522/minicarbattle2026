#!/bin/bash
# 本物の ROS 2 で、直す前 (base)・線と追従 (a3c)・採用した案 (a3cz2) を交互に 1 本ずつ走らせる。docs/line_sight_eval.md の 1b のコンテナの中で、ビルドしてから使う。
#   ./ros_run.sh [回数=5] [出力先=/tmp/shortcut_wall_ros]
# 設定は vehicle_m05real.yaml を一時的に書き換えて渡し、終わり (途中で止めた時も) に元へ戻す。並べて流さない。
# PC がほかの処理で混んでいる時の結果も使わない (計算が止まって壁に当たる)。採点の solve_ms の max が数十 ms を超えていたら流し直す。
set -eu
N=${1:-5}; OUT=${2:-/tmp/shortcut_wall_ros}
H=$(cd "$(dirname "$0")" && pwd); WS=$(cd "$H/../.." && pwd)
set +u; source /opt/ros/humble/setup.bash; source "$WS/install/setup.bash"; set -u
export PYTHONNOUSERSITE=1
mkdir -p "$OUT"
# 起動ファイルが読むのは install の下。symlink-install なら src と同じファイル
Y=$(ros2 pkg prefix minicar_planning)/share/minicar_planning/config/vehicle_m05real.yaml
cp "$Y" "$OUT/vehicle_m05real.orig.yaml"
trap 'cat "$OUT/vehicle_m05real.orig.yaml" > "$Y"' EXIT
ROUTE=$(SHORTCUT_WALL_OUT="$OUT" PYTHONPATH="$H" python3 -c 'import common; print(common.route_file())')
for i in $(seq "$N"); do for c in base a3c a3cz2; do
  python3 - "$OUT/vehicle_m05real.orig.yaml" "$Y" "$c" <<'P'
import sys
src, dst, c = sys.argv[1:]
s = open(src).read()


def add(s, node, text):
    k = f'{node}:\n  ros__parameters:\n'
    assert s.count(k) == 1, f'{node} の書き方が変わっている'
    return s.replace(k, k + text)


if c != 'base':
    s = add(s, 'mppi_controller', '    w_cte: 52.6\n' + ('    use_route_speed_cap: true\n' if c == 'a3cz2' else ''))
if c == 'a3cz2':
    s = add(s, 'route_guide', "    speed_zones: '6.3,1.0,9.4,3.6,2.0'\n")
open(dst, 'w').write(s)
P
  LINE=near_old; [ "$c" = base ] || LINE=ln_a3
  (cd "$H/../sim_noros" && python3 ros_eval.py --line near --case 2 --log "$OUT/${c}_$i.log" --trace "$OUT/${c}_$i.npy" \
    "route_name:=$LINE" "route_file:=$ROUTE" 2>/dev/null | grep RESULT | sed "s/^/$c $i /" | tee -a "$OUT/res.txt") || echo "$c $i 失敗"
done; done
