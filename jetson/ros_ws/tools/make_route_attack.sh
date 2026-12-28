#!/bin/bash
# Q-attack の参照線 (route_attack.yaml) を、今の route.yaml から作り直す。コースの壁や route.yaml を直したら走らせる。
#   ./jetson/ros_ws/tools/make_route_attack.sh
# 動かすのは最初のヘアピンだけ (下の --keep の箱の外)。それ以外は route.yaml の shortcut のまま、outer は route.yaml のまま。
# 最後に ⑥矢印の左の分岐 (shortcut_arrow_left) を書き足し、test_course_consistency.py で壁との食い違いを確かめる。
# 箱の境目 x 7.76 = ②坂道の進入の円弧の手前 (坂道の切れ目 6.41〜7.46。切れ目を動かしたら同じだけ動かす)
set -e
WS="$(cd "$(dirname "$0")/.." && pwd)"
CFG=$WS/src/minicar_planning/config
export PYTHONNOUSERSITE=1
TMP=$(mktemp -d); trap 'rm -rf "$TMP"' EXIT
python3 "$WS/tools/race_line.py" --src "$CFG/route.yaml" --route shortcut --method nl --band 1.4 --margin 0.40 --w-len 1 \
  --w-wall 200 --w-kcap 20 --keep 0 3.2 10.4 6.2 --keep 0 0 7.76 3.2 --keep 9.6 0 10.4 3.2 --keep 7.76 0 9.6 1.0 --out "$TMP/ra.yaml"
python3 - "$TMP/ra.yaml" "$CFG/route.yaml" "$CFG/route_attack.yaml" <<'PY'
import sys, yaml, numpy as np
ra, route, out = sys.argv[1:4]
n = yaml.safe_load(open(ra)); r = yaml.safe_load(open(route))
sc = n['shortcut']; P = np.array(sc['waypoints'], float)
sc['total_length_m'] = round(float(np.hypot(*np.diff(np.vstack([P, P[:1]]), axis=0).T).sum()), 3)
head = [l for l in open(out) if l.startswith('#')]          # 頭の説明はそのまま残す
with open(out, 'w') as f:
    f.writelines(head); yaml.safe_dump({'shortcut': sc, 'outer': r['outer']}, f, sort_keys=False, default_flow_style=None)
print(f"shortcut: {len(P)} 点、1 周 {sc['total_length_m']:.2f} m")
PY
python3 "$WS/src/minicar_planning/scripts/make_route.py" --add-arrow-branch "$CFG/route_attack.yaml"
python3 "$WS/src/minicar_sim/scripts/test_course_consistency.py" | tail -1
