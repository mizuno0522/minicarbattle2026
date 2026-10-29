# 舵の指令 ↔ 曲率の較正 (2026-10-30)

台帳 #117。10/28 に舵の機械を変えたあとの実機の舵を、10/29 の録画から較正した。

- `steer_fit.py`: 録画を LiDAR で地図に当て直した真値 (`tools/realcar_run` の scan_truth.py が出す `truth_*.npz`) から、
  曲率 = ジャイロのヨーレート / 速さ を舵の指令ごとに出す。速さは位置を 0.2 s の中央値で均して 0.5 s 窓で微分。
  舵の遅れは相関が最大になるずれ (10/29 は 0.12 s)。
- `make_table2.py`: 中立 1772 us の 4 本 + 1790 us の 3 本 (指令を +0.06 ずらす) から 0.1 刻みの表を作り、
  組ごとに表と比例 (steer_scale) の外れを比べる。採った表は planning / sim の `vehicle_m05real.yaml` の
  `steer_map_*` / `steer_curve_*` (点の少ない 0.6〜0.9 は手でなめらかにした)。
- `st_ab.sh` / `agg_st.py`: sim の A/B (A=比例、B=表、どちらも sim の車は表)。`tools/arc1030/run.sh` を使う。
