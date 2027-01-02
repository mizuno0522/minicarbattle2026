# tools — シミュレータでの検証・計測用スクリプト

ROS2 パッケージ本体ではなく、開発時に使う道具。すべて `~/ros_ws` に
ビルド済みの環境から実行する前提 (パスは絶対指定)。

## 走らせる

| スクリプト | 用途 |
|---|---|
| `run_sim.sh` | 標準構成でシムを起動 (RViz2 つき) |
| `run_sim_fusion.sh` | センサフュージョン + 経路計画つきで起動 |
| `run_sim_lane.sh` | 合成カメラの lane_detector を走行に使う構成 |
| `show_sim.sh` | 起動中のシムの状況を端末に出す |
| `tune/hud.py` | 走行状況 (区間/速度/路面μ/横滑り等) を RViz2 に文字で出す |

## 測る

| スクリプト | 用途 |
|---|---|
| `camera_cost.py` / `.sh` | 区間別・行動別の速度、ノードごとの CPU、トピックの実レートを計測 |
| `ablation.sh` | 摩擦モデル・車輪スリップを個別に無効化して寄与を切り分ける |
| `tracer.py` | 1 周の走行を記録して区間ごとに追う |
| `fusion_check.py` | 融合オドメトリとヨー推定の誤差を真値と比較 |
| `lane_cmp.py` / `lane_sim_test.py` | lane_detector の出力を真値 LaneInfo と比較 |
| `test_arrow.py` | ⑥矢印信号の検出を距離・向きを変えて確認 |
| `render_test.py` / `render_walls_test.py` | 合成カメラの描画をオフラインで確認 |
| `bag_check.py` | 実車の rosbag に解析用のトピックが揃っているかを現地で確認 (docs/rosbag_trial_1010.md) |
| `hw_live_check.py` | 起動後のハードウェア点検 (IMU・地磁気・LiDAR・ToF/超音波・車輪速・カメラ・融合)。`jetson/scripts/check_live.sh` から。判定の単体テストは `test_hw_live_check.py` (docs/calibration.md 0a.) |
| `hw_check.py` | 起動前のハードウェア一括チェック (ROS 不要・アクチュエータは動かさない)。Jetson 本体・ネットワーク・LiDAR 直結・IMU・CSI カメラ・Nano 経由の ToF/超音波/RPM。arduino_bridge などと同時には使えない |
| `sensor_watch.py` | ToF 4 本と超音波 2 本の現在値を 1 秒ごとに表示 (ROS 不要、Nano へは指令しない) |
| `steer_step.py` | サーボを指定のパルス幅へ順に動かして保持する (車体を浮かせて舵の限界を見る) |
| `fwd_lidar.py` | LiDAR で距離を測りながら通路を直進して止まる (負の距離は後退)。車輪速の換算の突き合わせ用。`fwd_log.csv` は 2026-10-07 の実走ログ (hw_params.yaml のタイヤ径の根拠) |

成績そのものの採点は `src/minicar_sim/scripts/bench_eval.py` と
`benchmark.py` (シナリオ一括) を使う。`bench_baseline.json` はその基準値。

`shortcut_wall_20261231/` は、近道の出口で壁に触れる件の分析の道具・試した線・全走行の結果 (中の README を参照)。

## パラメータ探索

`tune/` は Taguchi L12 による因子のふるい分け (`screen_l12.py`) と
(1+1)-ES による絞り込み (`refine.py`)。`tuner.py` が全体の進行役で、
`eval_run.py` が 1 試行の評価、`one_trial.sh` がその起動を担う。
結果は `best_params.json` / `best_refined.json`。

注意: これらは**シミュレータ上での値**で、実機の路面μやタイヤは違う。
試走会で `sim.yaml` の `mu_carpet` 等を実測に合わせてから使い直すこと。
