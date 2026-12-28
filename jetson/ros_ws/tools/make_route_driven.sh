#!/bin/bash
# 参照線 (route.yaml) を再生成する。4 段:
#   1) make_route.py        … コース中心線 + ギミックごとの寄せ (④滑り板・⑦でこぼこ・②坂道) + 壁から 0.30 m の保証
#   2) route_from_driven.py … 車が実際に走った線を取り込む (④滑り板のまわりは 1) の線を守る)
#
# 2) の根拠 (sim 2026-09-19、実ラップ・各 3 本、全て 救済0・接触0):
#   1) だけ            13.0 s/周  cte p95 0.22 m  滑り板またぎ 0 %
#   1) + 2)            13.1 s/周  cte p95 0.18 m  滑り板またぎ 0 %   ← 採用
#   2) を全周 (④も)    13.1 s/周  cte p95 0.14 m  滑り板またぎ 2.3 %  (実走行は滑り板の角を踏んでいる)
#   2) をもう 1 回反復 13.2 s/周  cte p95 0.14 m  車体外周 min 0.21 → 0.19 m  (外へふくらむ走行を追いかけて線が伸びる)
# 走行記録は config/driven_shortcut_20260919.csv。コースや速度設定を大きく変えたら
#   python3 tools/route_from_driven.py record --out <csv> --laps 4
# で取り直す (1) だけの route.yaml で走らせて記録すること)。
set -e
WS="$(cd "$(dirname "$0")/.." && pwd)"   # 前は /home/jetson/ros_ws 固定
CFG=$WS/src/minicar_planning/config
export PYTHONNOUSERSITE=1
python3 $WS/src/minicar_planning/scripts/make_route.py --out $CFG/route.yaml
python3 $WS/tools/route_from_driven.py build --driven $CFG/driven_shortcut_20260919.csv --route $CFG/route.yaml \
    --alpha 1.0 --box 0 0 10.4 6.2 --exclude 8.0 3.6 10.4 6.2 --out $CFG/route.yaml
#   3) ④の北の出口 (滑り板の北東の角〜右上の斜め板) だけ、壁からの余裕を 0.30 → 0.40 m。
#      右上の斜め板の位置は板の枚数からの推定で、0.2 m 内側に在ると 0.30 m では毎周擦った (車体接触 6 回 → 0.40 m で 0 回)。
#      地図どおりでも LiDAR なしの車体外周 min 0.10 → 0.16 m、タイムは同等〜やや速い。代償は滑り板の角をまたぐ 0 → 0.5 %
#      (0.45 m は 1.4 % まで出たので採らない)。sim 2026-09-20、各 3〜5 本、全て 救済0・接触0。
python3 $WS/tools/route_from_driven.py margin --route $CFG/route.yaml --box 8.9 4.4 10.4 6.2 --clear 0.40 --out $CFG/route.yaml
#   4) ④の入口の東側 (L3 から④へ左折する所、くさび状の内壁の前) の壁余裕を 0.37 → 0.50 m (箱の中で取れるのは 0.47 m)。
#      LiDAR なしの 30 周耐久で、車体外周 0.07 m まで寄る周があった場所 (9.77, 3.86)。0.45 m 以上でここは最小値の場所でなくなる。
#      各 3 本の 30 周で全周の最小 0.119 → 0.131 m、nocam のタイムと滑り板またぎは同等。効果は小さい (sim 2026-09-20 夜)。
python3 $WS/tools/route_from_driven.py margin --route $CFG/route.yaml --box 9.3 3.4 10.4 4.5 --clear 0.50 --out $CFG/route.yaml
