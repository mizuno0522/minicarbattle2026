# 他チーム (Team2) との比較と次の一手 (2026-10-15)

- seg4.py: Team2 の 4 区間 (手前直線 / トンネル〜低高μ / 奥の直線 / 左側) で実機の録画 (truth_*.npz) と sim (bag_*) の区間時間を出す
- sc.py: 近道を「外周の真ん中の U ターンを ②坂道の開口へ移した形」で作る (右の半径 R・中心 CX)。`--write NAME R CX` で route.yaml に追記
- plot_lines.py → lines_sc.png: 線の図
- batch.sh / batch2.sh: sim 比較 (実機 1 本目の設定: m05real・esc・補償 0.10・ay 4.5・v 3.0)
- route.yaml の追記前のバックアップ: route.yaml.bak_rival
- sc2.py: 舵で回れる半径 (R 0.8) だけで組む近道 (sc2_a/b)
- gap_rays.py: 坂の開口の実物の位置 (L2 から北への光線が y 3.3 を抜けた x)
- trace_gap.py: sim の軌跡を開口のまわりで描く
- sim の切り替え (course.py): MINICAR_SLOPE_GAP="6.35,7.35"・MINICAR_EXTRA_WALLS="x0,y0,x1,y1,..."、車 vehicle:=m05steer (舵 ±0.95 の仮定)
