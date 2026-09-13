# 旧構成 (42 Tokyo版) からの変更点

旧コード (42 Tokyo 版、`legacy_42tokyo/`) はこのリポジトリには含めていません
(以下のパスは旧構成内の位置を示す参照用)。参照用に残してあるだけで、
新構成からは一切依存していません。

---

## パッケージ対応表

| 旧 (42 Tokyo) | 新 (トヨタ技術会2026) | 扱い |
|---|---|---|
| `usb_node` | `minicar_hw/arduino_bridge.py` | 全面書き直し (プロトコルv2.1) |
| `tof_node` | **廃止** → `minicar_hw/camera_node.py` | Arducam深度カメラ → IMX219魚眼RGB |
| `imu_node` | `minicar_localization/mpu9250_node.py` + `imu_filter_node.py` | 書き直し |
| `odometry` | `minicar_localization/odometry_node.py` | 書き直し |
| `path_node` | **廃止** → `minicar_behavior` + `minicar_control` | FSM → BehaviorTree |
| `ctrl_node` | **退避** | BC推論。魚眼RGB向けに再学習が必要 |
| `rein_learn` | **退避** | PPO/BC。同上 |
| `map_srv` | **廃止** | 事前地図は使わない設計に変更 |
| `rc_mode` | `minicar_teleop/joystick_teleop.py` | 書き直し |
| — | `minicar_perception` | **新規** (コリドー/矢印/路面/区間/駐車) |
| — | `minicar_msgs` | **新規** |
| — | `minicar_sim` | **新規** |
| — | `minicar_bringup` | **新規** |

---

## センサ構成の変更

| 項目 | 旧 | 新 |
|---|---|---|
| メインセンサ | Arducam ToF 深度カメラ (CSI) | **IMX219-120° 魚眼RGB** (CSI) |
| 測距 | VL53L0X × 5 (Arduino) | **VL53L1X × 2** (左右) + **HC-SR04** (前方) |
| IMU | MPU-9250 (Jetson I2C) | 同じ |
| 車輪速 | RPMセンサ (Arduino D11) | 同じ |

VL53L0X → VL53L1X の変更で、Short モードなら外光に強く
最大約1.3mまで測れるようになった (VL53L0Xは外光下で不安定)。

---

## 旧実装で見つかった不具合

新構成では修正済みですが、旧コードを参照する際の注意点として記録します。

### 1. Madgwick フィルタ: 単位の二重変換

`legacy_42tokyo/.../imu_node/scripts/madgwick.py`

```python
def update_imu(self, gx, gy, gz, ax, ay, az):
    ...
    # ジャイロをラジアンに変換
    gx = math.radians(gx)      # ← 呼び出し側は既に rad/s を渡している
```

`imu_node.py` は `msg.angular_velocity.x` (rad/s) を渡しているのに、
フィルタ内でさらに `math.radians()` している。
結果、ヨーレートが **1/57.3** に縮小され、姿勢がほとんど動かない。

### 2. Madgwick フィルタ: 補正ステップの未実装

同ファイル。

```python
# Gradient descent algorithm corrective step（省略可）
```

加速度による勾配降下補正が丸ごと抜けており、
実質的に純粋なジャイロ積分になっていた。ロール/ピッチが補正されず、
`beta` パラメータも意味を持っていなかった。

→ 新実装 `minicar_localization/scripts/madgwick.py` で正しく実装。

### 3. ドライブトレイン: 内部減速比の欠落

`legacy_42tokyo/.../usb_node/scripts/usb_node.py`

```python
self.gear_ratio = 70.0 / 22.0     # = 3.18
```

TT-02 のギヤ比はスパー/ピニオンの比 (70/22) だけでなく、
**ギヤボックス内部の 2.6:1** も掛かる。総減速比は約 8.27。
このままだと走行距離が約 2.6 倍に出る。

→ 新実装は `gear_ratio_total: 8.27` を既定にし、
  さらに [calibration.md](calibration.md) の実測手順で確定させる方式にした。

### 4. Range メッセージの無効値

同ファイル。

```python
msg.range = 4.0 if distance_mm == 0xFFFF else distance_mm / 1000.0
```

センサ無効時に `max_range` (4.0m) を入れている。
これだと下流が「4m先に壁がある」と解釈してしまい、
「測れていない」と区別できない。

→ 新実装は `float('inf')` を入れ、下流は `math.isfinite()` で明示的に弾く。

### 5. I2C の逐次読み出し

`legacy_42tokyo/.../imu_node/scripts/mpu9250.py`

`read_word()` を軸ごとに呼んでおり、1周期で 14 回の I2C トランザクションが発生。
帯域を無駄にするうえ、軸間で読み取り時刻がずれる。

→ 新実装は `read_i2c_block_data(0x3B, 14)` で一括読み出し。

### 6. `path_node` の停止動作

`legacy_42tokyo/.../path_node/scripts/path_node.py`

`STATE_STOPPED` で 0.5 秒完全停止してから後退に移る。

トヨタ技術会2026のレギュレーションでは
**3秒以上の停止/スタックが救済(ペナルティ)対象**なので、
停止を挟む設計は不利。

→ 新実装 `recovery_controller.py` は停止せず、
  0.8秒でスタックを検出して即座に後退へ移り、
  1サイクル1.65秒で脱出を試みる。

### 7. `imu_sim.lacunch.py` のtypo

`legacy_42tokyo/.../imu_node/launch/imu_sim.lacunch.py`
(`launch` → `lacunch`)。このファイルは launch から発見されない。

---

## 設計方針の変更

| 項目 | 旧 | 新 | 理由 |
|---|---|---|---|
| 意思決定 | `path_node` の5状態FSM | **BehaviorTree (py_trees)** | 8種のギミック × 例外処理をFSMで書くと状態爆発する |
| 走行制御 | BC/PPO 推論が主軸 | ルールベース + ML拡張点 | 挙動が説明可能でチューニングしやすい。試走会までの立ち上がりが速い |
| 自己位置 | 事前地図 + `map_srv` | デッドレコニングのみ | 位置特定通信が禁止。地図マッチングの分だけ複雑度が増して割に合わない |
| 主センサ | 深度画像 | 魚眼RGB | ライトかく乱・矢印信号・駐車枠テープは色情報が必須 |
| 指令経路 | 各ノードが `/cmd_vel` に直接publish | **`cmd_arbiter` に集約** | 速度PI・トラクション制御・フェイルセーフを1箇所に |
| コントローラ選択 | 優先度による競合 | **BTが1つだけ選ぶ** | 挙動が追跡可能 |

---

## 旧 ML 資産を再利用する場合

`legacy_42tokyo/jetson/ros_ws/src/rein_learn/` に
BC (`bc_train.py`) と PPO (`train_ppo.py`) の実装が残っています。

再利用するには最低限以下が必要です。

1. **入力の作り直し**
   旧 `SensorFusionBCPolicy` は `mono16` 深度画像 32×32 + ソナー5ch + IMU + 速度。
   新構成では `bgr8` 魚眼RGB / ToF 2ch + 超音波1ch になるので、
   ネットワークの入力層とデータ収集スクリプトを書き直す。

2. **データ収集**
   `minicar_teleop` で走らせながら `/camera/image_raw` と
   `/actuator_cmd` を `ros2 bag` で記録する。

3. **BTへの組み込み**
   [architecture.md](architecture.md) の「拡張点: 機械学習コントローラの追加」を参照。
   `NormalDrive` の枝だけを差し替えれば、
   ギミック対応と安全機構はルールベースのまま残る。
