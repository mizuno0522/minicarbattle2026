# システム構成

## 階層

```
┌──────────────────────────────────────────────────────────────┐
│ 意思決定層  minicar_behavior                                   │
│   behavior_tree_node  … 何をするかを決める (20Hz)              │
│   race_manager        … 周回・フェーズ・タイマー管理 (10Hz)     │
└──────────────┬───────────────────────────────────────────────┘
               │ /active_controller, /behavior/gate_direction
┌──────────────▼───────────────────────────────────────────────┐
│ 制御層  minicar_control                                        │
│   mppi        … 弧長刻み MPPI。参照線を追従 (追従器は1つ・主役)│
│   path_follow … Pure Pursuit。MPPI 不健全時の縮退先            │
│   lane_follow / wall_follow / recovery / parking / overtake    │
│                                                    (各30Hz)     │
│                        ↓ /drive_cmd                            │
│   cmd_arbiter … 調停・速度PI・トラクション制御・スルー制限 (50Hz)│
└──────────────┬───────────────────────────────────────────────┘
               │ /actuator_cmd
┌──────────────▼───────────────────────────────────────────────┐
│ ハードウェア層  minicar_hw                                      │
│   arduino_bridge (100Hz) ─USB─ Arduino Nano V3 ─PWM─ ESC/サーボ│
│   camera_node (30Hz)     ─CSI─ IMX219-222deg (222度魚眼)        │
│   rplidar_node (7.2Hz)   ─USB─ RPLIDAR A1M8     ← 無制限部門  │
└──────────────┬───────────────────────────────────────────────┘
               │ /camera/image_raw, /sensors/*, /scan
┌──────────────▼───────────────────────────────────────────────┐
│ 知覚層  minicar_perception     自己位置層  minicar_localization │
│   lane_detector      (20Hz)      mpu9250_node     (100Hz)      │
│   arrow_detector     (15Hz)      imu_filter_node  (100Hz)      │
│   surface_estimator  (20Hz)      odometry_node    (50Hz)       │
│   zone_estimator     (20Hz)      lap_counter      (10Hz)       │
│   parking_detector   (15Hz)                                    │
│   opponent_detector  (15Hz)  ← 決勝の3台同時走行用             │
└──────────────┬───────────────────────────────────────────────┘
               │ /lane_info, /surface_state, /zone_state, /odom …
┌──────────────▼───────────────────────────────────────────────┐
│ 融合層  minicar_fusion          計画層  minicar_planning       │
│   sensor_fusion    (15Hz)         route_guide    (20Hz)       │
│     姿勢EKF (RPM+IMU+地磁気)        大域走路の参照ラインを配信  │
│     ローカル占有格子                local_planner  (15Hz)      │
│     地図スキャンマッチング(LiDAR)     格子の上で円弧経路を選ぶ   │
│              → /fusion/local_map, /fusion/state → /plan       │
│                                   overtake_gate  (15Hz)       │
│                                     決勝のみ。幅ゲート→/overtake/offset│
└───────────────────────────────────┬──────────────────────────┘
                                    └→ 制御層 mppi (縮退時 path_follow) へ
```

> 追従器は **1つ** (設計記録 v2)。予選と決勝の差は「設定」と「入力の有無」
> (他車・幅ゲート) だけで表す。`behavior.yaml` の `use_mppi: false`、または
> 起動引数 `use_mppi:=false` (race.launch.py / sim.launch.py 共通) で
> 従来の Pure Pursuit (`path_follow`) に戻せる (A/B 比較用)。
> 速度上限は `v_max:=0.6` のように起動引数で一括して絞れる
> (`cmd_arbiter.max_speed_mps` を後ろ盾に、各追従器の `v_max` も同じ値にする)。

> デバッグ録画 (設計記録 C5: 予選から カメラ + rosbag) は race.launch.py の
> `record` (既定 true) が `ros2 bag record -a` を子プロセスで起動する。生画像は
> 除外し、camera_node が購読者のいる時だけ出す JPEG (`/camera/image_raw/compressed`
> 15 Hz) を入れる。実車の cte p95 (G3(c)) は bag の `/route/status.lateral_offset_m`、
> 壁余裕は `/fusion/local_map` から後解析する。

> 融合層・計画層は `use_fusion:=false` で丸ごと止められる。そのときは
> BT も `path_follow` を選ばなくなり、反応制御 (lane/wall follow) だけの
> 従来構成に戻る。不具合の切り分け用の逃げ道として残してある。

### 設計の考え方

**BTは「何をするか」だけを決め、「どう走るか」は制御層に任せる。**
BTのティックは20Hzで、制御層は30Hz、アービタは50Hzで独立に回る。
BTのティックが1回遅れても車はスムーズに走り続ける。

**アクティブなコントローラは常に1つ。**
BTが `/active_controller` に名前を publish し、
その名前を持つコントローラだけが `/drive_cmd` を出す (`ControllerBase`)。
複数コントローラが同時に指令を出して優先度で競合する構成にすると、
挙動の追跡が難しくなるため避けた。
`DriveCommand.priority` は BT を経由しない安全系の割り込み用に残してある。

**アクチュエータへの経路は必ず `cmd_arbiter` を通る。**
速度PI・トラクション制御・スルーレート制限・前方減速・フェイルセーフを
1箇所に集約することで、どのコントローラを書いても安全性が担保される。

---

## 主要トピック

### ハードウェア層 → 上位

| トピック | 型 | 発行元 | 説明 |
|---|---|---|---|
| `/camera/image_raw` | `sensor_msgs/Image` | camera_node | bgr8, 既定 640×360 @30Hz (BestEffort) |
| `/camera/brightness` | `Float32` | camera_node | 平均輝度 0-255。トンネル判定用 |
| `/camera/exposure_profile` | `String` | zone_estimator | `normal`/`tunnel`/`bright` |
| `/sensors/tof_left` `/tof_right` | `sensor_msgs/Range` | arduino_bridge | VL53L0X 真横90度。無効値は `+inf` |
| `/sensors/tof_fl` `/tof_fr` | `sensor_msgs/Range` | arduino_bridge | VL53L0X 前方45度 (ヘアピンの先読み) |
| `/sensors/sonar_front` | `sensor_msgs/Range` | arduino_bridge | HC-SR04 前方 |
| `/sensors/sonar_rear` | `sensor_msgs/Range` | arduino_bridge | HC-SR04 後方 |
| `/scan_a1` | `sensor_msgs/LaserScan` | rplidar_node | RPLIDAR A1M8 の生のスキャン。全周・1080点・7.2Hz (sim も同じ) |
| `/scan` | `sensor_msgs/LaserScan` | scan_deskew | 1 周のあいだの車の動きによる歪みを直し、±95度に絞ったもの。走行はこちらを使う |
| `/sensors/wheel_distance` | `Float32` | arduino_bridge | 区間走行距離 [m] |
| `/vehicle_status` | `minicar_msgs/VehicleStatus` | arduino_bridge | アーム状態・リンクレート等 |

> **`+inf` を使う理由**: 旧実装は無効値に `max_range` を入れていたが、
> それだと「その距離に壁がある」と誤解釈される。`+inf` なら
> `math.isfinite()` で明示的に弾ける。

### 自己位置層

| トピック | 型 | 説明 |
|---|---|---|
| `/imu/data_raw` | `sensor_msgs/Imu` | バイアス補正済みジャイロ + 加速度 |
| `/imu/data` `/imu/orientation` | `Imu` / `Quaternion` | Madgwick後の姿勢 |
| `/imu/yaw` `/imu/yaw_rate` `/imu/pitch` | `Float32` | 各成分 |
| `/imu/vibration_rms` | `Float32` | z軸加速度の高周波RMS (でこぼこ道検出) |
| `/imu/lateral_accel` | `Float32` | 横加速度 (スリップ判定の補助) |
| `/odom` `/distance` | `Odometry` / `Float64` | デッドレコニング |
| `/fusion/odom` `/fusion/distance` | `Odometry` / `Float64` | ✎ 走行系が読む自己位置・走行距離 (LiDAR スキャンマッチ補正、空転を除いた速度の積分) |
| `/lap_count` `/lap_progress` | `Int32` / `Float32` | 周回 |

### 知覚層

| トピック | 型 | 説明 |
|---|---|---|
| `/lane_info` | `minicar_msgs/LaneInfo` | コリドー中心線・横偏差・曲率・信頼度 |
| `/perception/ground_speed` | `Float32` | BEV位相相関による対地速度 |
| `/arrow_sign` | `minicar_msgs/ArrowSign` | 矢印の左右 + 多数決後の確定値 |
| `/surface_state` | `minicar_msgs/SurfaceState` | 路面分類・スリップ率・振動・ピッチ |
| `/zone_state` | `minicar_msgs/ZoneState` | 現在のギミック区間 |
| `/parking_target` | `minicar_msgs/ParkingTarget` | 駐車枠の相対位置・姿勢 |
| `/opponent_info` | `minicar_msgs/OpponentInfo` | 他車の相対位置・距離・接近速度・左右の空き (決勝) |

### 融合層 / 計画層

| トピック | 型 | 発行元 | 説明 |
|---|---|---|---|
| `/fusion/state` | `minicar_msgs/FusionState` | sensor_fusion | 融合姿勢・速度・前方空き・左右クリアランス・データ鮮度 |
| `/fusion/odom` | `Odometry` | sensor_fusion | 融合自己位置 (スキャンマッチング補正込み) |
| `/fusion/local_map` | `OccupancyGrid` | sensor_fusion | ローカル占有格子 (測距 + カメラ + 仮想の壁) |
| `/route/reference` | `Path` | route_guide | 大域走路のうち前方 `preview_m` 分 |
| `/route/status` | `minicar_msgs/PlanStatus` | route_guide | ルート上の弧長・逸脱・有効性 (型は local_planner と共用) |
| `/plan` | `Path` | local_planner | 選ばれた円弧経路 (車体座標) |
| `/plan/status` | `minicar_msgs/PlanStatus` | local_planner | 目標速度・クリアランス・採否理由 |

### 意思決定 / 制御

| トピック | 型 | 説明 |
|---|---|---|
| `/run` | `Bool` | **スタート合図 (人が1回だけ送る)** |
| `/race_status` | `minicar_msgs/RaceStatus` | モード・フェーズ・周回・残り時間 |
| `/active_controller` | `String` | BT が選んだコントローラ名 |
| `/behavior/gate_direction` | `Int8` | 矢印による横オフセット指示 (+1左 / -1右) |
| `/behavior/state` | `String` | 現在の行動ラベル (`TUNNEL_TOF` 等) |
| `/behavior/tree_ascii` | `String` | BT のツリー表示 (デバッグ用) |
| `/behavior/stuck` | `Bool` | スタック検出 |
| `/drive_cmd` | `minicar_msgs/DriveCommand` | 各コントローラ → アービタ |
| `/actuator_cmd` | `minicar_msgs/DriveCommand` | アービタ → arduino_bridge |
| `/mppi/healthy` | `Bool` | MPPI の自己診断。False または途絶で BT が `path_follow` に縮退 |
| `/mppi/diag` | `Float32MultiArray` | N_eff・solve[ms]・壁/他車/コリドー項の発火数・dt 上限到達数・λ_eff (陽性対照カウンタ) |
| `/mppi/predicted_path` | `Path` | 採用したロールアウト (RViz 用) |
| `/overtake/offset` | `Float32` | 幅ゲートが決めた横オフセット [m] (決勝のみ、MPPI が受ける) |
| `/overtake/gate_state` | `Float32MultiArray` | 幅ゲートの着手/見送り回数 |

---

## データフローの要点

### 追従器の統一 — 弧長刻み MPPI (`mppi_controller`)

設計の根拠と数値は [minicar2026_design_record.html](minicar2026_design_record.html)
(設計記録 v2) にある。ここでは実装の形だけ書く。

- **ソルバ** `mppi_core.py` は ROS 非依存の純関数。単体ハーネス
  (`tools/mppi_isolated.py`) と実車ノードが同じ既定値を共有する。
  弧長刻み `dt = 0.10 m / max(v, 0.30)` で先読み距離を 1.5 m 一定にし、
  低速でも地平が縮まない (低速縮退しきい値 0.39 → 0.09 m/s)。
- **入力** `/route/reference` + `/route/status` (参照線と弧長)、
  `/fusion/local_map` (占有格子 → controller 内で距離変換して SDF)、
  `/fusion/state`、`/surface_state`・`/zone_state` (路面・区間の速度係数)、
  `/opponent_info` (他車カプセル)、`/behavior/gate_direction` と
  `/overtake/offset` (横オフセット)。
- **コスト 9 項** 横追従・向き・速度 (目標未満側は 0.25 倍)・壁 SDF
  (自車 3 ディスク r 0.095)・他車・コリドー逸脱・舵変化・舵の大きさ・終端。
  速度計画は摩擦円と路面係数だけ (`ay_limit` は local_planner と同じ 7.2 = μg の 86%、安定性優先)。
- **λ は固定しない** N_eff が K の 15% になるよう毎周期二分探索
  (`neff_target_frac`)。舵だけウォームスタートし、速度は毎周期振り直す。
- **自己診断 → `/mppi/healthy`** solve p95 > 20 ms、N_eff 異常、入力欠落で
  False。BT の `_plan_leaf` が同じ枝で `path_follow` (Pure Pursuit) に縮退し、
  回復すれば戻る。Jetson 実測は K=96×N=15 で p95 5.1 ms。
- **決勝** `overtake_gate` (判断層) が空き幅から横オフセット 1 本を出すが、MPPI は `avoid_enable` (既定 true、
  MPPI 自身が回り込む) のときはこれを使わない (✎ 2026-09-29。実機では opponent_detector の空き (LiDAR) が駐車枠の
  仕切り板の見え方で揺れ、MPPI の寄せに重なってふらつく。sim は opponent_detector を起動しないので出ていなかった)。
  `overtake_controller` は `overtake_via_mppi: false` のときだけ使う。
- **障害物回避 (予選でも有効、9/27 夜「方針1」、⚠️ Jetson `~/ros_ws` で検証中・main 未取り込み)**
  判断層の横オフセットは使わず MPPI の中で完結させる。`mppi_core.path_obstacles` が
  局所格子の LiDAR 点 (格子値 100。事前情報・超音波・ToF は 99) を 0.15 m 太らせてつなぎ、
  外接 ≤0.7 m・格子の縁に触れない・参照線 0.35 m 以内の塊を拾う。同じ位置に
  3 周期続けば他車カプセルとして認め、条件 (前方 2 m ほぼ直線・空き ≥0.45 m・
  相手 <0.8×目標速度・⑤の外) がそろえば回り込み、そろわなければ後ろにつく
  (カプセル無し・v_obs+√(2·3·(s−0.55)))。切替は 6 周期のヒステリシス、見失っても
  1 s は先読みで保持。`avoid_*` パラメータ、`avoid_enable` 既定 true、
  `MPPI_AVOID_DUMP=<csv>` で毎周期ダンプ。経緯は設計記録 #59。
- **検証道具** `tools/test_mppi_invariants.py` (回転・鏡映・平行移動・継ぎ目・
  縮退の不変量 + 陽性対照)、`tools/mppi_cost_decomp.py` (コスト分解)、
  `tools/bench_mppi.py` ((K,N) 掃引の solve 時間)。

### 速度・スリップ率・自己位置 (✎ 2026-09-28 改訂)

```
/imu/data_raw (前後・横加速度) ─┐
/imu/yaw_rate ──────────────────┤
/sensors/wheel_distance ────────┼→ sensor_fusion の速度観測器 → /fusion/state.speed_mps・slip_ratio
LiDAR スキャンマッチ (壁地図) ──┘        │                          ├→ cmd_arbiter (速度 PI の帰還・TC は surface 経由)
                                          │                          └→ surface_estimator (滑り率 → 低μ路・TC)
                                          └→ /fusion/odom (位置は LiDAR 補正込み)・/fusion/distance
                                               ├→ route_guide・mppi・BT (位置・速度・スタック判定)
                                               └→ lap_counter・zone_estimator (走行距離)
```

- **速度はカメラを使わない。** IMU の前後加速度で予測し、車輪速は予測に近いときだけ採用する
  (空転・滑走中の車輪速は捨てる)。旋回中 (|ヨーレート| > 0.6 rad/s) は 速度 = 横加速度 / ヨーレート で補正し、
  スキャンマッチの進行方向の補正量でも直す。前後加速度は ±8 m/s² で頭打ち (衝突の衝撃を積まない)。
- **滑り率** = 1 − 融合速度 / 車輪速。トラクション制御 (cmd_arbiter) と低μ路の判定 (surface_estimator) の入力。
  全開加速の空転は路面に依らず起きるので、低μ路の判定はスロットル 0.9 以下のときだけ (`slip_latch_max_throttle`)。
- **坂道の判定** (加速度計のピッチ) は、前後の加減速が 0.8 m/s² を超える間は保留する (加速を傾きと取り違える)。
- **自己位置**: `/odom` (odometry_node) は車輪距離＋IMU の推測航法で、空転で多く数える。走行系は
  `/fusion/odom` (LiDAR スキャンマッチで補正、sim で誤差 p95 約 0.25 m) を読む。`/distance` ではなく `/fusion/distance`。
- **見失ったときの再位置決め** (✎ 2026-09-28): 通常のスキャンマッチは今の推定の ±0.45 m しか探さず、
  他車に押されて一気に 1 m 以上ずれると戻れない。自己位置が疑わしいとき (マッチ 3 回連続不採用・
  適合度 0.70 未満・水平加速度 20 m/s² 以上の衝撃から 3 s) だけ、±2 m・±0.35 rad を別スレッドで
  広域探索 (`ScanMatcher.search_wide`) し、適合度 0.75 以上かつ 2 番目の候補より 0.15 以上良いときだけ
  飛ばす (平行な壁の通路のような曖昧な所では飛ばない)。`route_guide` は 0.5 m 以上の飛びで弧長を全域から取り直す。
  ✎ 2026-09-28 (強い衝突の後に向きが 33 度ずれたまま 130 s 戻らなかった): 位置が近くても向きが 8 度以上ずれていれば
  直す。疑わしい間は上の探し方と「向き ±60 度・位置 ±1.0 m・適合度 0.85 以上」を交互に使う (机上で向き 25〜50 度の
  ずれ 52/52・誤り 0、位置 0.5〜2 m のずれでも誤り 0)。
  進入回避領域 (でこぼこ道・滑り板) の仮想の壁は、通常のマッチが 3 回続けて採用され疑いが無いときだけ置く
  (ずれた位置に置くと実際の走路をふさいで引き返す。逆走よりでこぼこ道を通るほうがよい)。
- **周回** (lap_counter、✎ 2026-09-28): `route_guide` の進捗 (`/route/status` の cost。ルート始点 = スタートライン) を
  戻ったぶんは引いて積算し、「スタート位置 + 正味の進捗」がラインを 0.5 m 越えたら 1 周。
  旋回量 (累積ヨー 360°) で数えると、押された後のその場の 1 回転で 1 周を取りこぼし、92 % で数えるので
  ラインの手前で最終周を数えて止まっていた。ルートが一度も使えなかった周だけ旋回量で数える。
- **本線を外れたときの外周への乗り換え** (`route_guide.alt_route_name`、✎ 2026-09-28、**既定は無効**):
  押されてショートカットの入口を外すと、壁の向こうの本線へ参照を出してさまよう。`outer` を指定すると、
  本線から 0.8 m 超・外周の方が 0.3 m 以上近いときに乗り換え、0.35 m で戻る。進捗は本線の弧長に写して出す。
  既定で無効なのは、自己位置が 0.8 m ずれるだけで誤って乗り換えるため。
- ⚠️ **実機の自己位置は sim よりずれる** (9/12 の試走の AMCL 再生: 右の S 字・トンネル・坂道まわりで軌跡が
  仕切りを越え、2 m/s 超で崩れる)。sim の LiDAR は走査中の歪みが無く、sim の誤差 (中央値 1 cm) は楽観的。
  上の再位置決め・周回・仮想の壁・切り返し (BT) は自己位置に頼るので、10/10〜12 の試走の rosbag
  (`/scan`・`/odom`・`/imu`・`/fusion/odom`・`/route/status`) で自己位置のずれを測ってから、実機の設定を決める。
- **カメラの対地速度** (lane_detector の BEV 位相相関) は走行に使わない (`/camera_debug/perception/ground_speed`)。
  トンネル内は画像が取れず、速いと 1 フレームのずれが測れる範囲を超えてほぼ 0 を出す。
- **カメラの役目**: 予選はデバッグ録画だけ (`camera_for_driving:=false`、race.launch が mode:=qualify で設定。
  検出器の出力は `/camera_debug/`)。決勝で走行に入るのは `/arrow_sign` (矢印) と `/camera/brightness` (トンネル) だけ。
  ✎ 2026-10-01: 決勝でも `/lane_info`・`/opponent_info`・`/parking_target` は `/camera_debug/` へ (perception.launch の
  `camera_lane_driving`・`camera_opponent_driving`、既定 false)。sim で他車の検出は 0%、走路の検出は真値との相関 0.06〜0.12 で、
  評価されないまま MPPI・自己位置・BT に入っていた (docs/final3_logic_tree.md)。駐車は地図で行うので枠の検出は記録だけ

以前 (〜9/27) は sim が真値の `/odom`・対地速度・ピッチを車両スタックに渡していたので、上の穴はどれも sim では見えていなかった。
sim は `truth_topics:=false` (既定) で真値を `/sim/odom_truth`・`/sim/distance_truth` (採点・表示専用) にだけ出し、
車両スタック側は実機と同じ imu_filter_node・odometry_node で推定する。

### ⑥矢印・⑤狭い道・⑧駐車 (✎ 2026-09-28)

- **矢印の分岐**: 参照線を狭い道の左右の車線へ分岐させる。`route.yaml` / `route_attack.yaml` の `shortcut` は仕切りの北
  (西へ走るときの右)、`shortcut_arrow_left` は南を通る (`make_route.py --add-arrow-branch`、仕切りの先端の 0.6 m 手前で
  寄せ終える)。`route_guide` が分岐の手前 2.0 m、看板に向かって (西向き) 走る間だけ `/arrow_sign` の 1 フレームごとの向きの
  票を数え、分岐の始まりで決めて抜けるまで固定する (看板に向かっていないときの検出は誤りが多い)。左の分岐の間は 1.8 m/s まで。
  予選では使わない。MPPI の `gate_offset_m` は 0 (分岐と重ねると狭い車線で壁へ寄りすぎる)
- **狭い道の入り直し**: BT が `/route/lane_swap` (+1 左 / −1 本線) を出すと、route_guide は矢印の決定より優先して乗り換える
  (予選でも効く)。前の車が動かないときだけ (behavior_tree.md)
- **駐車**: `parking_controller` が地図と自己位置でバック駐車する (枠の位置は `control.yaml` の `slot_center_x_m`)。
  枠の手前 (L1 を東へ、停止点の 1.2〜3.5 m 手前) で `/behavior/parking_ready` を出して BT から引き継ぎ、停止点まで前進 →
  後退の S 字 (半径 0.55 m) で枠の長手に沿って横向きに入れる (終点の後軸 y 0.26・枠の中心から x −0.23、車体の掃く範囲から
  決めた。全長 0.40〜0.47 m で途中の壁まで 0.13 m 以上)。カメラの `parking_detector` は使わない
  後退は最高 0.5 m/s、終点までの残りの弧長で 0.18 m/s まで落とす (✎ 2026-09-29、一定 0.30 m/s → 後退 5.7 s → 3.5 s)。
  前進中は前の超音波が 1.1 m 未満なら止まって待つ (`front_stop_m`。バンパーの間 0.8 m が前の車の S 字に要る空きで、
  sim の超音波は後軸から測るぶん 0.3 m 足した)、後退は後ろの超音波の距離で遅くする (後ろ 0.4 m で 0.2 m/s)。
  ✎ 2026-09-30 (夜間の 3 台戦で 2 台とも駐車タイムアウトが 66 本中 13 本): 停止点を行き過ぎたら、そのぶん止める位置を東へ
  ずらして S 字を今の位置から始める (`max_end_shift_m` 0.5、枠 1.24 m・車 0.40 m)。前の車に近すぎる (1.1 − 0.25 m 未満) まま
  1 s 止まっていたら、まっすぐ 0.2 m/s で最大 0.6 m 下がって空ける (前の車は後ろが近いと後退できず、互いに待っていた)。
- **自己位置が疑わしい間は速さを抑える** (✎ 2026-09-30、N4): sensor_fusion は再位置決めを回している間 (適合度 0.70 未満・
  マッチの不採用が 3 回続く・衝撃 20 m/s² から 3 s) のうち、本当に疑わしいとき (不採用が続く・衝撃の直後・適合度 0.55 未満
  `loc_doubt_fit`。0.55〜0.70 は近くに止まった車が壁を隠すだけで出て、⑤で 35 回も速さを抑えた) `/fusion/loc_doubt` を
  True で出し、MPPI はその間と解けてから 0.5 s は
  1.2 m/s まで (`loc_doubt_speed_mps`)。向き・位置をずらす試験で判定は 0.1〜0.2 s で立ち、再位置決めは 0.25 s で直した。
  単独走行では一度も立たない。夜間の 3 台戦で見た「似た通路 (⑤の北の車線と L3) に誤って吸着して疑わしくならない」ずれには効かない (未対策)
  タイムアウトは `/behavior/parking_state` に `TIMEOUT` を出し、race_manager は「駐車失敗」と記録する。
  後退を始める前に、後ろから車が近づいている (後ろの超音波 1.2 m 未満で 0.5 s に 0.1 m 以上縮む) 間は待つ (S 字の前半は
  車の前が L1 の車線側へ振れ、横を通る車と当たった)。後退は S 字の前半 0.5 m/s・後半 (変曲点から後) 0.30 m/s
  (後半を 0.5 m/s にすると切り返しで舵が追いつかず枠の奥の壁まで下がりすぎた)。前進は減速の応答の遅れ 0.35 s ぶん
  早くブレーキを掛ける (`lane_brake_lag_s`、2.5 m/s 前後で引き継ぐと停止点を 0.22〜0.39 m 行き過ぎていた)
- **回り込みの区域** (✎ 2026-09-29、`mppi_controller` の `avoid_*`): 回り込まない区域 (`avoid_no_pass_boxes` = ⑤狭い道・
  ②坂道) は自車の位置だけでなく参照線の先まで見る (始めるときは 2.5 m 先、回り込み中は 1.5 m 先に入ったらやめる)。
  寄せ先は 0.35 m まで (`avoid_pass_offset_max_m`。L1 の南はピットへ開いていて空きが大きく見え、車線の外へ寄せて揺れていた)。
  ⑦でこぼこ道の区間 (`avoid_wide_pass_boxes`、左の縦の区間〜下の左の角) は広く回り込んでよい区域: 寄せ先 0.6 m、
  「前方がまっすぐ」を問わず、曲がり始めても回り込みを続けて L1 の直線で抜き切る。ただし曲がり始めたらカーブの内側からだけ
  (外側から回り込んでいたらやめて後ろにつく)。
  回り込みを始めるのは、前方がまっすぐで、車間が直近 0.8 s で 0.3 m/s 以上縮まっているか、後ろについて自車が目標の
  0.8 倍より遅く抑えられているときだけ (`avoid_pass_min_closing_mps`。同じ速さの車を推定のずれで「遅い」と見て回り込み、
  並べずに戻る蛇行を防ぐ)。回り込みの途中は寄せ先を保ち、空きが狭く見えたときだけ 1 周期 0.02 m まで戻す
  (L1 の南は駐車枠の前だけ壁がなく、枠の仕切りの見え方で空きの読みが 0.5〜0.9 m で揺れる)
  **止まった車は避けて抜ける** (✎ 2026-09-30): 前の車の見積もり (速く追う方・ゆっくり追う方とも) が 0.3 m/s 未満で 6 周期以上
  見えていたら止まった車とみなし (1.5 s 保つ)、上の「走っている車のための」条件を外して空きの足りる側から避ける (1.8 m/s まで)。
  仕切りのある狭い車線 (x 2.5〜5.0) と坂道は横へ抜けられないので止まる。⑤の手前 (仕切りの先端より東) では抜ける側の車線へ
  参照線を乗り換える (`/route/lane_swap` を MPPI からも出す)。**⑤とその手前では走っている前の車と等速**: 後ろにつく速さ ≤
  前の車 + 0.8 × 車間の余り (`narrow_follow_gain`)fusion の仮想の壁 (keepout) は
  滑り板だけ (でこぼこ道は走行に影響しないので外した)

### CPU (rclpy の手間) (✎ 2026-09-28)

py-spy で測ると、全ノードの CPU の 78% が rclpy の待ち・取り出し (起こされるたびに購読・タイマー・QoS イベントを
並べ直す) で、自前の処理は 14% だった。起こされる回数と持ち物を減らす:
- 全ノードで `import minicar_common.rclpy_lean` (新パッケージ `minicar_common`): 既定の QoS イベントを作らない
- `controller_base`: 使われていない制御器はタイマーを止め、`create_input` の入力は選ばれている間だけ購読する
  (選ばれたら `required_inputs` がそろうまで最長 0.3 s ブレーキで待つ)。駐車の制御器は駐車のフェーズの間だけ
- `/zone_state`・`/surface_state` は変わったときと 0.2 s ごと。滑り率を毎周期使う cmd_arbiter・odometry_node・
  sensor_fusion は `/surface_state/fast` (20 Hz)
- BT は 50 Hz の `/imu/data_raw`・`/actuator_cmd` を購読しない。`/imu/accel_peak` (imu_filter_node が水平加速度
  10 m/s² を超えたサンプルだけ) と `/arbiter/throttle_sign` (cmd_arbiter が符号の変わったときだけ)
1 台構成の sim で ROS ノードの CPU 414% → 約 310%、3 台の sim でロードアベレージ 50 → 17。Jetson では
`minicar_common` の colcon build が 1 回要る。

### 区間推定 (zone_estimator)

```
/camera/brightness ──→ 暗い          → ①トンネル
                  └──→ 時間ばらつき大 → ③ライトかく乱
/surface_state ──────→ 振動大         → ⑦でこぼこ道
               ├─────→ ピッチ変化     → ②坂道
               └─────→ スリップ/抵抗  → ④低μ/高μ
/lane_info, /sensors/tof_* → 幅が狭い → ⑤狭い道
/arrow_sign ─────────→ 標識が近い     → ⑥矢印ゲート
/race_status ────────→ PARKINGフェーズ → ⑧駐車
```

各判定はヒステリシス + 最短滞在距離 (`min_zone_distance_m`) 付き。
区間が高速で往復すると BT の分岐がバタつき、走行が不安定になるため。

### 他車の検出と追い越し (決勝の3台同時走行)

```
camera → opponent_detector ┐  「床でも壁でもない島」= 他車候補
sensors (超音波/左右ToF) ──┤  測距で距離を裏取り (一致時のみ detected)
odom (自車速) ─────────────┘  距離の時間変化から接近速度を推定
                            ↓ /opponent_info
                  ┌─────────┴──────────┬───────────────────┐
                  ↓                    ↓                   ↓
        BT (IsOpponentAhead)   overtake_controller    cmd_arbiter
        決勝のみ他車枝を有効化   FOLLOW/COMMIT/PASSING   他車は壁と別扱いで
                                /RETURN の状態機械      完全停止させない
```

> **既定 (`use_mppi: true` かつ `overtake_via_mppi: true`) では上図の
> `overtake_controller` は使わない。** `/opponent_info` は `overtake_gate`
> (判断層) と `mppi_controller` の両方に入り、幅ゲートが「抜く/見送る」と
> 横オフセット 1 本 (`/overtake/offset`) を決め、MPPI が他車カプセルを
> コストで避けながらそれを追う。以下の状態機械は `overtake_via_mppi: false`
> のときの構成として残してある。

**検出**: `lane_detector` と同じ床色モデルで走行可能領域を求め、
コリドー (走行路の帯) の内側に現れた「床でも壁でもない島」を他車候補とする。
壁は色で、コース外は BEV 変換外領域で既に除外されるので、
コリドーの真ん中に穴を空ける塊 = 前を走る車、という素直な理屈になる。
追加センサは不要。カメラの塊と前方超音波/左右ToFが一致したときだけ
`detected=true` にして、ギミックの影や照明の誤検出を防ぐ。

**追い越し** (`overtake_controller`, 状態機械):

| 状態 | 動作 |
|---|---|
| FOLLOW | 抜く余地なし → 車間を保って追走 (完全停止しない) |
| COMMIT | 他車の左右に車幅+マージンの空き → 広い側へオフセットして加速 |
| PASSING | 併走中。オフセット維持、ステア過敏を抑制 |
| RETURN | 他車が後方へ → 中心へ復帰して枝を抜ける |

横オフセットはスルーレート制限付きで動かし、急な横移動でのスピンを防ぐ。
接触は避けるが軽微接触は許容する方針 (レギュレーションは車両接触を禁じていない)。

**アービタ側の対応**: 前方が他車と分かっている場合は壁のように完全停止させず、
追走できる下限速度を残す。止まると救済扱いになるうえ、
追い越しに必要な前進も止まってしまうため。
BTのスタック検出も、他車追走中は発火を `opponent_stuck_grace_s` だけ遅らせる
(前車が一時的に詰まっただけで毎回脱出に入ると順位を落とすため。
それでも長く動けなければ最終的に脱出＝後退して回り込む、に委ねる)。

**優先順位**: BTの `RaceDrive` セレクタで、他車枝はトンネルの次・
他のギミック枝より上。他車回避を最優先の走行行動として扱う。
ただしトンネル(視界喪失)・スタック脱出・駐車は他車枝より上位のまま。
予選 (1台走行) では `IsOpponentAhead` が常に FALSE になり素通りされる。

---

## 拡張点: 機械学習コントローラの追加

現在は全区間がルールベースだが、通常路だけを模倣学習/強化学習に
差し替えられるようにしてある。

1. `minicar_control` に `ml_controller.py` を追加する
   (`ControllerBase` を継承し `controller_name = 'ml_drive'`)
2. `minicar_behavior/scripts/controller_names.py` に `CTRL_ML_DRIVE` を追加
3. `race_tree.py` の `NormalDrive` 枝の `ActivateController` を差し替える

BTの他の枝 (トンネル・矢印・駐車・脱出) はルールベースのまま残るので、
学習が不安定でもギミック対応と安全性は損なわれない。

旧構成の BC/PPO 実装は `legacy_42tokyo/jetson/ros_ws/src/rein_learn/` に
残してある。ただし入力が Arducam の深度画像前提なので、
魚眼RGB向けにデータ収集からやり直す必要がある。
