# 較正手順 — 試走会でやること

**このドキュメントの項目を全部通すまで、まともに走りません。**
コード内の `★` 印のパラメータが全部ここに対応しています。

想定所要時間: 初回 3〜4時間 / 2回目以降 1時間

---

## チェックリスト

- [ ] 0. 接続確認
- [ ] 0b. **センサ取付位置の実測 (LiDAR / ToF / 超音波)** ← 実走前に必須
- [ ] 1. PWM 較正 (ステアリング / スロットル)
- [ ] 2. 車輪速較正 (ドライブトレイン定数)
- [ ] 3. IMU バイアス確認
- [ ] 4. カメラ内部パラメータ (魚眼)
- [ ] 5. BEV ホモグラフィ
- [ ] 6. 床色・壁色の閾値
- [ ] 7. 区間検出の閾値 (トンネル / でこぼこ / 狭い道)
- [ ] 8. 矢印信号の検出
- [ ] 9. 1周の距離
- [ ] 10. 速度の追い込み
- [ ] 11. 駐車枠の色閾値 (決勝前)

---

## 0. 接続確認

```bash
./jetson/scripts/check_hw.sh
```

期待される結果:
- `/dev/ttyUSB0` が存在する
- `i2cdetect -y -r 1` で `68` が見える (MPU-9250)
- `gst-launch-1.0 nvarguscamerasrc` がエラーなく終了する

```bash
# ROS を起動して Arduino のリンクを確認
ros2 launch minicar_bringup calibration.launch.py
```

```bash
ros2 topic echo /vehicle_status
```

`tof_left_ok`, `tof_right_ok`, `sonar_ok`, `rpm_ok` がすべて `true` で、
`link_hz` が 60 前後であること。FW v3.1 では前方 45 度 ToF (bit7/8) と
後方超音波 (bit11) も見ること。**bit9/bit10 は欠番**なので常に 0。

---

## 0b. センサ取付位置の実測 ★初回の実走前に必須★

**測らないと、走行できても全部ずれる。** 占有格子・地図照合・後退判定の
すべてが「センサが車体のどこに付いているか」を前提にしている。

### LiDAR (北陽 UST-20LX)

`minicar_fusion/config/fusion.yaml`:

| パラメータ | 測り方 |
|---|---|
| `lidar_mount_x_m` | 車体中心 (base_link) から LiDAR 回転中心までの**前後距離** [m]。前が正 |
| `lidar_mount_y_m` | 同じく**左右距離**。左が正。車体中心線上に載せたなら 0 |
| `lidar_mount_yaw_rad` | 車体前方に対するセンサの向きのずれ。真っ直ぐ付けたなら 0 |

**base_link は車体中心** (前後輪の中間、車幅の中心) であることに注意。
前バンパー基準ではない。

> **初期値は 0.0 が入っている = 「車体中心にある」という意味**であって、
> 「未設定」ではない。前方に載せたまま 0.0 で走らせると、壁を実際より
> **取付距離ぶん遠くに** 認識する (危険側の誤り)。
>
> **sim (`minicar_sim/config/sim.yaml` の `lidar_mount_x_m`) にも同じ値を
> 入れること。** 食い違うと sim で検証した挙動と実車が一致しなくなる。

確認方法: 車体を壁から既知の距離 (例 1.00m) に正対して置き、

```bash
ros2 topic echo /fusion/state --once   # free_ahead_m を見る
```

`free_ahead_m` が実測距離とほぼ一致すること。ずれた量がそのまま
`lidar_mount_x_m` の誤差になる。

### ToF / 超音波

`minicar_hw/config/hw_params.yaml` の `tof_side_offset_m`,
`sonar_forward_offset_m`, `sonar_rear_offset_m`。
後方45度 ToF を廃止したので、**後退時に見えるのは後方超音波 1 本だけ**。
「ぶつかる前に止まれるか」がこの 1 本に懸かっているので特に実測すること。
併せて `control.yaml` の `rear_corner_margin_m` (既定 0.05) を、
舵を切ったまま下がったときに車体の角が真後ろより何 cm 先へ出るかで決める。

---

## 1. PWM 較正

**車体をジャッキアップして車輪を浮かせてから行うこと。**

```bash
# ステアリングを直接動かして値を探る
ros2 topic pub -r 10 /actuator_cmd minicar_msgs/DriveCommand \
  "{source: 'calib', use_raw_throttle: true, throttle_norm: 0.0, steer_norm: 0.0}"
```

`steer_norm` を `-1.0` / `0.0` / `+1.0` と変えながら、
`minicar_hw/config/hw_params.yaml` の
`steer_right_us` / `steer_center_us` / `steer_left_us` を調整する。

| 確認事項 |
|---|
| `steer_norm = 0` で車輪が真っ直ぐを向く |
| `steer_norm = +1` で**左**いっぱい (メカに当たる手前で止める) |
| `steer_norm = -1` で**右**いっぱい |

次にスロットル。`throttle_norm` を 0.1 ずつ上げて、
車輪が回り始める値を `min_throttle_to_move` に設定する。

また `max_steer_rad` (実舵角の上限 [rad]) を分度器等で実測し、
`minicar_control/config/control.yaml` の
`lane_follow_controller.max_steer_rad` と
`steer_norm_per_rad = 1.0 / max_steer_rad` を更新する。

---

## 2. 車輪速較正 ★最重要★

オドメトリ・周回判定・スリップ検出のすべてがここに依存します。

### 手順

1. 床に **5.00 m** の直線をメジャーで引く
2. 車を始点に置く

```bash
ros2 topic pub -1 /odom/reset std_msgs/Bool "data: true"
```

3. 手で押して (またはテレオペで) ゆっくり終点まで走らせる

```bash
ros2 topic echo /distance --once
```

4. 表示された距離が実際の 5.00 m とずれていたら補正する

```
新しい tire_diameter_m = 現在値 × (5.00 / 表示された距離)
```

`gear_ratio_total` と `pulses_per_motor_rev` を個別に求める必要はなく、
`tire_diameter_m` で吸収してよい (3つは積でしか効かないため)。

> **旧構成では TT-02 の内部減速比 2.6 が抜けていたため、
> 距離が約2.6倍に出ていました。** 必ずこの手順で実測してください。

### 速度ゲインの較正

```bash
# 直線で throttle_norm を固定して定常速度を測る
ros2 topic pub -r 20 /actuator_cmd minicar_msgs/DriveCommand \
  "{source: 'calib', use_raw_throttle: true, throttle_norm: 0.4, steer_norm: 0.0}"
```

```bash
ros2 topic echo /vehicle_status --field wheel_speed_mps
```

`throttle_norm` を 0.2 / 0.4 / 0.6 と変えて速度を記録し、
`throttle_ff_gain = throttle_norm / speed` の平均を
`cmd_arbiter.throttle_ff_gain` に設定する。

同時に `surface_estimator.expected_speed_per_throttle = speed / throttle_norm`
も更新する (人工芝の検出に使う)。

---

## 3. IMU バイアス確認

MPU-9250 は起動時に自動でジャイロバイアスを推定する。
**起動後 5 秒間は車体を完全に静止させること。**

```
[mpu9250_node]: ジャイロバイアス確定: [0.0012 -0.0034 0.0021] rad/s
```

このログが出るまで動かさない。

```bash
# 静止状態でヨーがドリフトしないか確認 (1分放置して 0.05 rad 以内なら良好)
ros2 topic echo /imu/yaw
```

ドリフトが大きい場合:

```bash
ros2 topic pub -1 /imu/recalibrate std_msgs/Bool "data: true"
```

---

## 4. カメラ内部パラメータ (魚眼)

チェッカーボード (9×6, 25mm) を印刷して用意する。

```bash
ros2 run minicar_hw calibrate_fisheye.py capture --out ~/calib_images
```

画面の四隅・中央・傾けた姿勢など、**20枚以上**撮る (SPACE で保存)。
魚眼は周辺の歪みが大きいので、**画面の端にボードが来る構図を必ず含めること**。

```bash
ros2 run minicar_hw calibrate_fisheye.py solve \
  --images ~/calib_images \
  --out ~/minicarbattle2026/jetson/ros_ws/src/minicar_hw/config/imx219_222deg.yaml
```

RMS が **1.0 未満**なら合格。超える場合は撮り直す。

求まった `fx` を `minicar_perception/config/perception.yaml` の
`arrow_detector.focal_px` にも反映する (矢印標識までの距離推定に使う)。
**較正は 1280 幅・配信は 640 幅**なので、`focal_px` には fx の半分を入れること。

222 度の魚眼では周辺ほど像が圧縮されるので、幅から距離を出す近似が効くのは
画面中心付近だけ。矢印標識は正面で見る前提でよいが、
斜めに写った標識の距離は近めに出る。

---

## 5. BEV ホモグラフィ ★重要★

コリドー検出も駐車枠検出もこの変換の上で動きます。

1. 床に **40cm × 40cm** の正方形をテープで作る
2. 車両の真正面に置く (手前の辺が車体から 15cm 前方)
3. 1枚撮影して PC に持ってくる

```bash
ros2 run minicar_hw calibrate_fisheye.py bev \
  --image ground.png --rect-width-m 0.40 --rect-height-m 0.40 \
  --out ~/minicarbattle2026/jetson/ros_ws/src/minicar_perception/config/bev_homography.yaml
```

4隅を **左手前 → 右手前 → 右奥 → 左奥** の順にクリックする。
変換結果が表示されるので、正方形が正方形に見えることを確認する。

最後に `bev_near_x_m` (BEV画像下端が base_link から何 m 前方か) を
`perception.yaml` の `lane_detector` と `parking_detector` の両方に設定する。
上の手順どおりなら **0.15**。

> 未較正でも `bev.py` の暫定ホモグラフィで動きますが、
> 距離が全くあてにならないので必ず作成してください。

---

## 6. 床色・壁色の閾値

```bash
ros2 launch minicar_bringup calibration.launch.py
```

```bash
ros2 run rqt_image_view rqt_image_view
# /lane/debug_image を選択
```

### 見るべきこと

緑のオーバーレイが**走行可能な床だけ**を覆っていること。

| 症状 | 対処 (`perception.yaml` の `lane_detector`) |
|---|---|
| 壁まで緑になる | `floor_ab_threshold` を下げる (14 → 10) |
| 床が緑にならない | `floor_ab_threshold` を上げる (14 → 18) |
| 影の部分が緑にならない | `floor_l_threshold` を上げる (55 → 70) |
| 赤ウォールが残る | `red_sat_min` を下げる (70 → 55) |
| 白ウォールが残る | `white_val_min` を下げる (165 → 145) |

**ライトかく乱ゾーン(③)の中でも同じ確認をすること。**
7パターンすべてで緑が保たれるまで `floor_l_threshold` を広げる。
どうしても破綻するパターンがある場合は、
BT が ToF にフォールバックするので致命的ではない
(`/behavior/state` が `LIGHT_TOF` になる)。

---

## 7. 区間検出の閾値

### ① トンネル

```bash
ros2 topic echo /camera/brightness
```

トンネルの外と中で値を記録する。

```yaml
zone_estimator:
  tunnel_enter_brightness: <トンネル内の値 + 10>
  tunnel_exit_brightness:  <トンネル外の値 - 20>
```

`lane_detector.dark_brightness_threshold` も
`tunnel_enter_brightness` と同程度に合わせる。

### ⑦ でこぼこ道

```bash
ros2 topic echo /imu/vibration_rms
```

通常路とでこぼこ道で走らせて値を記録し、その中間を
`surface_estimator.rough_vibration_th` に設定する。
解除用の `rough_release_th` はその 6 割程度。

### ② 坂道

```bash
ros2 topic echo /imu/pitch
```

スロープ上での値の 6 割を `slope_pitch_th` に設定する。

### ⑤ 狭い道

```bash
ros2 topic echo /lane_info --field corridor_width_m
```

狭い道と通常路の値を記録し、
`zone_estimator.narrow_enter_width_m` を狭い道の値 + 0.05 に、
`narrow_exit_width_m` を通常路の値 - 0.05 に設定する。

### ④ 低μ路

PTFE シート上で加速させ、

```bash
ros2 topic echo /surface_state --field slip_ratio
```

スリップ時の値の 6 割を `slip_threshold` に設定する。

---

## 8. 矢印信号

```bash
ros2 run rqt_image_view rqt_image_view
# /arrow/debug_image を選択
```

標識が**黄色い枠**で囲まれ、左上に `arrow=LEFT` または `arrow=RIGHT` が出ること。

| 症状 | 対処 (`arrow_detector`) |
|---|---|
| 検出されない | `bright_offset` を下げる (28 → 18) |
| 標識以外を誤検出 | `bright_offset` を上げる / `min_aspect` を上げる |
| 左右が逆に出る | カメラの取付が上下逆。`camera_node.flip_method` を 2 に |
| 左右が安定しない | `vote_window` を増やす (9 → 15) |

> 「最も薄い色で表示」される仕様なので、`bright_offset` の調整が肝です。
> 予選では進行方向のみ表示されるので、決勝前の試走会で
> **左右両方のパターン**を必ず確認してください。

---

## 9. 1周の距離

```bash
ros2 topic pub -1 /odom/reset std_msgs/Bool "data: true"
```

1周走らせて (テレオペ可):

```bash
ros2 topic echo /distance --once
```

`minicar_localization/config/localization.yaml` の
`lap_counter.lap_length_m` に設定する。

同時にコースの回転方向を確認して `course_direction` を設定する
(反時計回りなら `1`、時計回りなら `-1`)。

```bash
# 確認: 1周ごとにログが出ること
ros2 topic pub -1 /lap_counter/enable std_msgs/Bool "data: true"
```

---

## 10. 速度の追い込み

**最初は必ず低速から。** `control.yaml`:

```yaml
lane_follow_controller:
  v_max: 1.2          # 初回はここから
  lateral_accel_limit: 3.0
```

1周ずつ完走を確認しながら `v_max` を 0.2 ずつ上げる。
コーナーで膨らむようになったら `lateral_accel_limit` を下げる。
逆にコーナーで遅すぎるなら上げる (カーペットのグリップ次第、目安 3.5〜5.0)。

`v_max` を上げると相対的に効いてくるもの:

| 症状 | 対処 |
|---|---|
| 直線でふらつく | `stanley_k` を下げる (1.6 → 1.2) |
| コーナーで内側を舐める | `stanley_k` を上げる |
| 蛇行する | `heading_gain` を下げる (0.9 → 0.7) |
| 壁に当たる | `cmd_arbiter.front_slow_distance_m` を上げる |

---

## 11. 駐車枠の色閾値 (決勝前)

```bash
ros2 run rqt_image_view rqt_image_view
# /parking/debug_image を選択
```

```bash
# 目標枠を切り替えて確認
ros2 topic pub -1 /parking/target_slot std_msgs/UInt8 "data: 1"   # P1 緑
ros2 topic pub -1 /parking/target_slot std_msgs/UInt8 "data: 2"   # P2 赤
ros2 topic pub -1 /parking/target_slot std_msgs/UInt8 "data: 3"   # P3 青
```

テープが黄色で表示され、枠中心に赤い丸と向きの線が出ること。

色が拾えない場合は `parking_detector.py` の `COLOR_RANGES` を調整する
(HSV: H 0-179, S 0-255, V 0-255)。

### 進入テスト

```bash
ros2 launch minicar_bringup race.launch.py mode:=final start_lane:=1
```

3分待つのが面倒な場合は `final_duration_s` を一時的に 10.0 にする。

確認事項:
- 枠内に収まる (枠幅50cm - 車幅22cm = 片側14cm の余裕)
- 停止後に **車を持ち上げてもモーターが回らない** (ディスアーム確認)
- `/behavior/state` が `PARKED` になる

---

## 較正値の保存

較正が終わったら、変更した yaml を必ずバックアップしてください。

```bash
cd ~/minicarbattle2026
tar czf calib_$(date +%Y%m%d).tar.gz \
  jetson/ros_ws/src/*/config/*.yaml
```
