# 自動運転ミニカーバトル2026 (トヨタ技術会) — 無制限部門

Jetson Orin Nano + Arduino Nano V3 + 魚眼RGBカメラ による自律走行ミニカー。
高度な意思決定は **Behavior Tree (py_trees)** で構成し、経路追従は
**弧長刻み MPPI** 1 本に統一しています (不健全時は Pure Pursuit に縮退)。
設計の根拠は [docs/minicar2026_design_record.html](docs/minicar2026_design_record.html)。

- 予選ラウンド: 2026/11/7(土), 8(日) @トヨタ博物館 — 3周タイムアタック
- 決勝ラウンド: 2026/12/12(土), 13(日) @ミッドランドスクエア — 3分レース + 駐車チャレンジ

---

## 構成

```
minicarbattle2026/
├── arduino/
│   └── minicar_fw_2026/           Arduino Nano V3 ファームウェア (v3.1)
├── jetson/
│   ├── scripts/                   起動・停止・ビルド・点検スクリプト
│   └── ros_ws/src/
│       ├── minicar_msgs/          共通メッセージ定義
│       ├── minicar_hw/            Arduinoブリッジ / IMX219-222 魚眼カメラ
│       ├── minicar_localization/  IMU / オドメトリ / 周回カウンタ
│       ├── minicar_perception/    コリドー検出 / 矢印 / 路面 / 区間 / 駐車枠
│       ├── minicar_fusion/        センサ融合 (姿勢EKF / 占有格子 / 自己位置)
│       ├── minicar_planning/      大域走路の参照 / ローカル経路計画
│       ├── minicar_control/       指令調停 / 各コントローラ
│       ├── minicar_behavior/      BehaviorTree / レース進行管理
│       ├── minicar_teleop/        手動操作 (調整用・本番禁止)
│       ├── minicar_sim/           実車なし検証用シミュレータ
│       └── minicar_bringup/       統合起動
├── 3d_print/                      ベースプレート / LiDAR プレート (M-05)
└── docs/                          設計・配線・較正・運用ドキュメント + 設計記録 (台帳)
```

旧構成 (42 Tokyo 版) はこのリポジトリに含めていない。対応表は
[docs/migration.md](docs/migration.md)。

---

## ハードウェア

| 役割 | 部品 | 接続 |
|---|---|---|
| メインCPU | Jetson Orin Nano | — |
| 低レベル制御 | Arduino Nano V3.0 (FTDI ATmega328P) | USB (`/dev/ttyUSB0`) |
| シャーシ | タミヤ 1/10 **M-05** (前輪駆動) | ホイールベース 210mm |
| 広域測距 | **RPLIDAR A1M8** (無制限部門) | **Jetson USB** (CP2102)。約 7.2 Hz・1 周 1080 点 |
| カメラ | **IMX219-222 Degree** 広角魚眼RGBカメラ | **Jetson CSI 直結** |
| 前後測距 | HC-SR04 超音波 × 2 | Arduino 前 D7/D8・後 A0/D10 |
| 近接測距 | **VL53L1X × 4** (前45°×2 / 横90°×2) | Arduino I2C (0x30〜0x33) |
| 姿勢 | MPU-9250 (地磁気内蔵) | **Jetson I2C 直結** (0x68) |
| 車輪速 | Grove 赤外線センサ (駆動しない後輪の白い帯 6 本を数える) | Arduino D11 |

カメラと IMU は Jetson へ直結、測距と後輪センサは Arduino Nano 経由で
USB シリアル (`/dev/ttyUSB0`) から Jetson へ入る。

> **車両規定**: 全長470mm × 全幅220mm × 全高300mm 以内

配線の詳細は [docs/hardware.md](docs/hardware.md) を参照。

---

## セットアップ

```bash
# 1. 依存パッケージ (Jetson / ROS 2 Humble)
sudo apt install ros-humble-py-trees ros-humble-py-trees-ros \
                 ros-humble-cv-bridge ros-humble-tf2-ros \
                 ros-humble-rplidar-ros \
                 python3-serial python3-smbus2 i2c-tools
```

```bash
# 入っているか確認 (欠けていると起動時に初めて落ちる)
./jetson/scripts/check_hw.sh
```

```bash
# 2. ビルド
./jetson/scripts/build.sh
source ~/minicarbattle2026/jetson/ros_ws/install/setup.bash
```

```bash
# 3. Arduino ファームウェアの書き込み
#    Arduino IDE でライブラリマネージャから "VL53L1X" (Pololu) を導入し、
#    arduino/minicar_fw_2026/minicar_fw_2026.ino を Nano (Old Bootloader) へ書き込む
```

詳細は [docs/setup.md](docs/setup.md)。

---

## 走行

```bash
# 予選ラウンド (3周タイムアタック)
ros2 launch minicar_bringup race.launch.py mode:=qualify
```

```bash
# 決勝ラウンド (3分レース + 駐車チャレンジ)。start_lane は駐車枠 P1/P2/P3 に対応
ros2 launch minicar_bringup race.launch.py mode:=final start_lane:=2
```

主な起動引数:

| 引数 | 既定 | 用途 |
|---|---|---|
| `use_lidar` | `true` | LiDAR を積まない/壊れたときに `false`。ToF×4+超音波×2+カメラで走る |
| `use_fusion` | `true` | `false` で融合・経路計画を止め、反応制御だけの構成に戻す (切り分け用) |
| `route_name` | `shortcut` | `outer` で外周経路 (③ライトかく乱を通る 38.1m) |
| `use_mppi` | (空=yaml) | `false` で Pure Pursuit (`path_follow`) に切替。空なら `behavior.yaml` の値 (既定 true) |
| `v_max` | (空=yaml) | 速度上限 [m/s] の一括上書き (例 `0.6`)。`cmd_arbiter.max_speed_mps` と lane_follow / mppi / local_planner の `v_max` を同じ値にする |
| `record` | `true` | rosbag でデバッグ録画 (設計記録 C5: 予選から録画)。`bag_dir` (既定 `~/bags`) に `<日時>_<mode>/` を作る |

録画は全トピック対象で、生画像 (`/camera/image_raw`、20 MB/s) と知覚の
debug_image だけ除外する。カメラは `/camera/image_raw/compressed` (JPEG 15 Hz、
購読者がいる時だけエンコード) が入るので 1 分あたり約 25 MB。Ctrl-C で
launch を止めれば bag は閉じる (metadata.yaml が書かれる)。

試走会の切替例:

```bash
ros2 launch minicar_bringup race.launch.py use_mppi:=false            # ⑤ 現行構成 (PP)
ros2 launch minicar_bringup race.launch.py use_mppi:=true v_max:=0.6  # ⑧ MPPI 較正前スモーク
```

> ノード構成は `minicar_sim/launch/sim.launch.py` と対応させてある。
> **sim で検証した構成をそのまま実車で動かす**ため、どちらかにノードを
> 足したらもう一方にも足すこと。

```bash
# スタート (1回だけ実行)
./jetson/scripts/start.sh
```

```bash
# 停止
./jetson/scripts/stop.sh
```

> **レギュレーション**: 外部からの制御は不可。スタート以外での遠隔操作は失格。
> `/run` はスタート合図として1回送るだけにしてください。

---

## 実車なしでの検証（RViz2）

```bash
# PC で手動実行するときは先に (~/.local の pip の numpy 2.x / empy 4.x を ROS から隠す)
export PYTHONNOUSERSITE=1
```

```bash
# シミュレータ + RViz2 を起動（コース・自車・センサー光線・占有格子を可視化）
ros2 launch minicar_sim sim.launch.py mode:=qualify use_lidar:=true
```

```bash
# 別ターミナルでスタート (sim では数回送る。1 回だと購読前に当たって動かないことがある)
ros2 topic pub --times 6 --rate 2 /run std_msgs/Bool "data: true"
```

RViz2 には、グレーのカーペット上に壁（赤/白の板）・ギミック路面（①暗幕=黒、④人工芝=緑・滑り板=白、
⑦マット=青）・自車・ToF/超音波の光線・**占有格子**（赤紫=占有 / 薄い水色=空き）・
走行軌跡と速度の凡例バー・行動状態が表示されます。

- **自車**：橙のバンパー＝前 / 暗赤＝後、黄色矢印が進行方向
- **前輪タイヤ**：舵角ぶん傾いてステアリングが見える
- **走行軌跡**：通過時の速度で色分け（青=遅い → 緑 → 赤=速い）。コース左外に凡例バー

```bash
# 表示用レイアウト: 左 = 車載カメラだけ / 右 = 速度バーまで入れたコース全景
ros2 launch minicar_sim sim.launch.py use_lidar:=true use_camera:=true rviz_config:=sim_view.rviz
```

```bash
# 決勝の他車追い越しを検証 (前を走る仮想他車=赤 を1台配置)
ros2 launch minicar_sim sim.launch.py mode:=final spawn_opponent:=true
```

```bash
# スタック自動脱出を検証 (20秒後に3秒スタックさせる)
ros2 launch minicar_sim sim.launch.py inject_stuck_at_s:=20.0
```

```bash
# RViz2 なしで動かす (ヘッドレス環境など)
ros2 launch minicar_sim sim.launch.py rviz:=false
```

```bash
# 分割 sim: PC でシミュレータ、Jetson で車両スタック (Ethernet 直結)。
# Jetson の制御周期を実車に近い負荷で評価する。手順は docs/sim_split.md
source jetson/scripts/sim_link_env.sh                       # 両マシンで
ros2 launch minicar_sim sim_host.launch.py use_lidar:=true  # [PC]
ros2 launch minicar_sim vehicle_stack.launch.py             # [Jetson]
```

```bash
# 合成カメラを Unity で描く / 2 台レース (青 MPPI vs 黄 Pure Pursuit) / 録画。手順は docs/unity_sim.md
ros2 launch minicar_sim sim.launch.py use_lidar:=true use_camera:=true camera_backend:=unity
./unity/race2.sh                            # 予選と同じ 3 周・⑤仕切りあり。画面は自動運転 AI チャレンジ風
                                            # (左右 = P1/P2、上 = 追従視点 / 下 = カメラ映像、ミニマップ、カウントダウン、WINNER の結果表)
                                            # [L] で RViz と同じ表示 (2 台の車載カメラ / 全景・速度色・占有格子) へ切替
RECORD=~/Videos/race.mp4 ./unity/race2.sh   # 録画 (カウントダウンから)
```

```bash
# BehaviorTree のロジックだけをテスト (ROS 不要)
python3 jetson/ros_ws/src/minicar_behavior/scripts/test_tree.py
# コースの壁と、参照線・相手の記録・回帰の場面・Unity の course.json が食い違っていないか (ROS 不要、数秒)。
# course.py の壁を直したら必ず走らせる。attack の参照線は jetson/ros_ws/tools/make_route_attack.sh で作り直す
python3 jetson/ros_ws/src/minicar_sim/scripts/test_course_consistency.py
# 相手の記録 (unity/ghosts) を録り直したら、回帰の動く場面を unity/scenarios/moving.yaml の通りに作り直す
python3 jetson/ros_ws/tools/make_scenarios.py
```

---

## コースギミックへの対応

| # | ギミック | 担当ノード | 動作 |
|---|---|---|---|
| ① | トンネル (漆黒シート) | `zone_estimator` → BT | 輝度低下を検出。測距 (LiDAR/ToF) の占有格子で **MPPI のまま走り**、計画が無効なら ToF 壁沿いに縮退 |
| ② | 坂道ショートカット | `surface_estimator` | IMUピッチで検出、速度係数 0.9 |
| ③ | ライトかく乱ゾーン | `lane_detector` | Lab a*b* 色距離 + CLAHE で照明変化に耐性。破綻時はToFへ退避 |
| ④ | 低μ/高μ路 | `surface_estimator` → `cmd_arbiter` | BEV位相相関の対地速度 vs 車輪速でスリップ率算出 → **トラクション制御** |
| ⑤ | 狭い道 | BT | 経路計画 (MPPI) 優先。無効ならカメラ、さらに無効なら左右 VL53L1X で中心維持 |
| ⑥ | **矢印信号** | `arrow_detector` → BT | 列プロファイルのピーク位置で左右判定 → 指示側へ横オフセット **(+0.5周/回)** |
| ⑦ | でこぼこ道 | `surface_estimator` | 振動RMSで検出、減速+操舵鈍化 |
| ⑧ | **ゴール後駐車** | `parking_controller` | P1緑/P2赤/P3青テープ検出 → 進入 → **ESCディスアーム** **(+2周)** |
| ⑨ | 手動復帰ペナルティ | `recovery_controller` | 0.8秒でスタック検出し自動脱出（救済ラインの3秒より前） |

### 決勝ラウンド（3台同時走行）の他車対応

| 機能 | 担当ノード | 動作 |
|---|---|---|
| **他車検出** | `opponent_detector` | 床色モデルでコリドー内の「床でも壁でもない島」を検出し、超音波/ToFで距離を裏取り |
| **追い越し／追走** | `overtake_gate` → `mppi` (既定) | 幅ゲートが空き幅から横オフセット 1 本を出し、MPPI が他車カプセルを避けながら抜く。余地が無ければ追走 (止まらない)。`overtake_via_mppi: false` で従来の `overtake_controller` (状態機械) |
| **追突回避** | `cmd_arbiter` | 前方が他車なら壁と別扱いで完全停止させず、追走下限速度を残す |

予選（1台走行）では他車枝は素通りされ、従来どおりの走行になります。

---

## デバッグ

```bash
# 現在の行動を見る
ros2 topic echo /behavior/state
```

```bash
# BehaviorTree の状態をツリー表示
ros2 topic echo /behavior/tree_ascii
```

```bash
# 知覚のデバッグ画像付きで起動
ros2 launch minicar_bringup race.launch.py debug_view:=true
# 別ターミナルで
ros2 run rqt_image_view rqt_image_view
```

```bash
# ハードウェア接続確認
./jetson/scripts/check_hw.sh
```

---

## ドキュメント

| ファイル | 内容 |
|---|---|
| [docs/regulation.md](docs/regulation.md) | レギュレーション要点と設計への反映 |
| [docs/minicar2026_design_record.html](docs/minicar2026_design_record.html) | **設計記録（台帳 v2）** — 要求・アーキテクチャ・MPPI 制御モデル・検証の規律・試走会メニュー |
| [docs/night2_2026-09-18_report.md](docs/night2_2026-09-18_report.md) | 予選「⑤狭い道の仕切りあり」の再評価 (244 本・997 周): 基準・耐久 300 周・⑤レーン幅の感度・掃引・狭所での脱出動作 |
| [docs/architecture.md](docs/architecture.md) | ノード構成・トピック一覧・データフロー |
| [docs/behavior_tree.md](docs/behavior_tree.md) | BehaviorTree の構造と拡張方法 |
| [docs/hardware.md](docs/hardware.md) | 配線図・部品表・シリアルプロトコル |
| [docs/realcar_2026-10-12_trajmap.html](docs/realcar_2026-10-12_trajmap.html) | 実機 10/12 の走行軌跡を速度の色でコース図に重ねた図 (予選 3 周 55.81 秒ほか 5 本) |
| `jetson/ros_ws/tools/realcar_run/` | 実機の走行の道具: `arm.sh <1\|2\|3>` (待機起動) → `start.sh q` (別の端末から発進、Ctrl-C でブレーキ停止)、`tune.py` (走行中に段を変える)、録画の分析 (`sector_stat.py` ほか) |
| [docs/calibration.md](docs/calibration.md) | **試走会でやること (必読)** |
| [docs/next_steps_2026-10-12.md](docs/next_steps_2026-10-12.md) | 10/12 の会場走行のあとにやること (録画からの特性の取り出し・sim の合わせ込み・線の引き直し・機械側) と、10/13〜14 の結果 (自己位置の照合の直し・舵のむだ時間の補償・線 outer_uw。実機は未走行) |
| `jetson/ros_ws/tools/sim_real1012/` | 実機 10/12 の構成の sim (`run.sh` / `batch.sh`、`vehicle:=m05real`、DDS はループバックだけ)、`weave.py` (直線の振れ)、`ne_maxx.py` (北東の角の膨らみ) |
| `jetson/ros_ws/tools/lines/` | 参照線を幾何で作る (`splice.py`)。全周の最適化 (`line_opt_outer.py`) は収束せず不採用 |
| `jetson/ros_ws/tools/bag_eval.py` | 実車の rosbag から sim ベンチと同じ指標 (cte p95・壁余裕・救済・周回) を出す。試走会の走行の評価用 |
| `jetson/ros_ws/tools/pin_cores.py` | 起動済みのノードにコア割り当てを当てる (制御 2 ノードを 1 コアに専有)。sim で solve p95 14.8 → 11.1 ms。実車は 10/10 に採否 |
| `jetson/ros_ws/tools/make_route_driven.sh` / `route_from_driven.py` | 参照線 (route.yaml) の再生成。ギミックごとの寄せ + 車が実際に走った線の取り込み (④滑り板のまわりは除く)。cte p95 0.26 → 0.18 m、タイム同等 |
| [docs/setup.md](docs/setup.md) | Jetson / Arduino のセットアップ手順 |
| [docs/sim_split.md](docs/sim_split.md) | 分割 sim (PC = シミュレータ / Jetson = 車両) の構築と起動 |
| [docs/unity_sim.md](docs/unity_sim.md) | 合成カメラを Unity で描く (`camera_backend:=unity`)・2 台ゴースト対戦・録画 |
| [docs/migration.md](docs/migration.md) | 旧42 Tokyo構成からの変更点 |
