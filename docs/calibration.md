# 較正手順 — 試走会でやること

**このドキュメントの項目を全部通すまで、まともに走りません。**
コード内の `★` 印のパラメータが全部ここに対応しています。

想定所要時間: 初回 3〜4時間 / 2回目以降 1時間

---

## チェックリスト

- [ ] 0. 接続確認
- [ ] 0b. **センサ取付位置の実測 (LiDAR / ToF / 超音波)。ビームの高さが壁の帯 30〜119 mm に入っているかも** ← 実走前に必須
- [ ] 1. PWM 較正 (ステアリング / スロットル)
- [ ] 2. 車輪速較正 (ドライブトレイン定数)
- [ ] 3. IMU バイアス確認
- [ ] 4. カメラ内部パラメータ (魚眼)
- [ ] 5. BEV ホモグラフィ
- [ ] 6. 床色・壁色の閾値
- [ ] 7. 区間検出の閾値 (トンネル / でこぼこ / 狭い道)。**⑤の内法幅と、⑤内の左右 ToF の和**も測る
- [ ] 8. 矢印信号の検出
- [ ] 9. 1周の距離
- [ ] 10. 速度の追い込み
- [ ] 11. 駐車枠の色閾値 (決勝前)
- [ ] 12. **MPPI の車両モデル較正 (舵の実現率 / τ / タイヤ径 / μ)** ← 試走会① 10/10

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

> **★自車の映り込みも同時に見る (2026-10-01)。** L字マウントの縦板が
> LiDAR の約 4cm 後ろにあり、スキャン端 (±121〜135度付近) に 0.05〜0.15m の点が出る。
> 固定したら、左右の端で点が切れる角度がそろっているか (= 板の中心に載っているか)、
> ケーブルがスキャン面を横切っていないかを確認し、その実測値で融合側の
> 自車除外の範囲を決める (`docs/hardware.md` の LiDAR の節)。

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

### ビームの高さ ★壁は床から 30 mm 浮いている★

規約 p.34: コースの壁板 (SPF 1x4、89 mm) は**床から 30 mm 浮かせて**立ててあり、上端は約 120 mm。
板の帯は **30〜119 mm**。測距センサのビームがこの帯の外にあると、壁の下 (上) を抜けて壁が見えない。

1. 車を床に置き、ToF (左右・斜め前)、前後の超音波、LiDAR のスキャン面の**床からの高さ**を定規で測る。
2. `minicar_sim/config/sim.yaml` の `tof_height_m` / `sonar_height_m` / `lidar_height_m` に入れる
   (帯の外だと vehicle_sim が起動時にエラーを出し、そのセンサは最大距離を返す = 実車で起きることの再現)。
3. 帯の端から 10 mm 以内なら、サスの沈み・ピッチで外れ得るので取付を見直す。
   ToF (VL53 系) は約 25° の円錐で見るので中心が帯の外でも返ることがあるが、当てにしない。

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

## 4. カメラ内部パラメータ (魚眼) ★ChArUco を使うこと★

**素のチェッカーボードは使わないこと。** 盤面が全部写っていないと 1 点も
取れないので、いちばん較正したい画面周辺でことごとく検出に失敗する。
ChArUco は各マスに ID が入っていて、半分しか写っていなくても写っている
コーナーだけを使える。

```bash
# 0) 印刷用ボードを生成 → 余白なし・倍率100% で印刷
ros2 run minicar_hw calibrate_fisheye.py board --out ~/charuco.png
```

**印刷したらマス目を定規で実測すること。** プリンタの倍率で必ずずれる。
実測値を以降の `--square-size` に入れる (ここがずれると距離が全部ずれる)。

```bash
# 1) 撮影 (SPACE で保存 / q で終了)
ros2 run minicar_hw calibrate_fisheye.py capture --charuco \
  --square-size 0.025 --out ~/calib_images
```

**20枚以上**撮る。画面に出るオレンジの枠 (内側60%) の**外**に盤面を出した
構図を**半分以上**入れること。終了時に「周辺に写した画像が足りない」と
警告が出たら撮り足す。魚眼の歪み係数は周辺のデータでしか決まらない。

```bash
# 2) 解く
ros2 run minicar_hw calibrate_fisheye.py solve --charuco \
  --images ~/calib_images --square-size 0.025 \
  --out ~/minicarbattle2026/jetson/ros_ws/src/minicar_hw/config/imx219_222deg.yaml
```

合格の目安:

| 出力 | 合格ライン |
|---|---|
| `RMS` | **1.0 未満** |
| `データが乗っている最大半径 … 画角 N 度相当` | **N が 150 度以上** |

被覆画角は精度に直結する。合成データでの実測では、92 度しか被覆できて
いないと fx が真値から 2% ずれ、166 度まで被覆すると **0.08%** に縮んだ。
RMS だけ見て被覆を見ないと「よく合っているが間違っている」解を掴む。

> **222 度は全部は較正できない。** OpenCV の `cv2.fisheye` は
> `projectPoints` が x/z を使うので光軸から 90 度を超える点を表現できず、
> 原理的に 180 度までのモデル。外周リングは外挿になる。BEV も矢印も
> 中心寄りしか使わないので通常は問題ない。全画角を厳密に扱いたい場合は
> `cv2.omnidir` (opencv_contrib。この Jetson で利用可) が要る。

求まった `fx` を `minicar_perception/config/perception.yaml` の
`arrow_detector.focal_px` にも反映する (矢印標識までの距離推定に使う)。
**較正は 1280 幅・配信は 640 幅**なので、`focal_px` には fx の半分を入れること。

222 度の魚眼では周辺ほど像が圧縮されるので、幅から距離を出す近似が効くのは
画面中心付近だけ。矢印標識は正面で見る前提でよいが、
斜めに写った標識の距離は近めに出る。

### 4b. 自車の写り込みマスク ★取付確定後★

画面下部には自車のシャーシ・基板・配線が写り込む。動かないものを毎フレーム
処理する無駄であるうえ、床色モデルや他車検出の誤検出源になるので塗り潰す。

```bash
ros2 run minicar_hw calibrate_fisheye.py mask \
  --crop-top 0.10 \
  --out ~/minicarbattle2026/jetson/ros_ws/src/minicar_hw/config/camera_mask.yaml
```

左クリックで頂点、`n` で多角形を確定して次へ、`u` で1つ戻す、`s` で保存。
確定した多角形はその場で黒く塗られて表示されるので、仕上がりを見ながら詰める。

> クリックするので**画面が要る**。Jetson 本体のモニタなら `DISPLAY=:0` を
> 付ける。SSH だけで作業したいときは次の `--auto` を使う。

#### 自動提案 (`--auto`) — クリック不要

自車の写り込みは車が動いても**画面上で動かない**。逆に背景は動く。
この差 (画素ごとの時間標準偏差) から自車の領域を見つける。

```bash
# 車体を手で押して転がしたり向きを変えたりしながら 90 フレーム撮る
ros2 run minicar_hw calibrate_fisheye.py mask --auto \
  --crop-top 0.10 \
  --out ~/minicarbattle2026/jetson/ros_ws/src/minicar_hw/config/camera_mask.yaml \
  --preview-out ~/mask_preview.png
```

**必ず `--preview-out` の PNG を見てから採用すること** (左=提案した輪郭 /
中=動きの大きさ / 右=適用後)。画面が無くても作れるが、確認は目視でやる。

保存済みの画像列からも実行できる (`--from-dir DIR`)。撮るのと確認を
別の場所でやりたいときはこちら。

安全弁: 背景がほとんど動いていない (`--min-motion`)、下端に接する静止領域が
無い、提案が広すぎる (`--max-area`、既定 45%) のいずれかで**中止**する。
静止した場面で撮ると自車と背景を区別できないので、必ず動かしながら撮ること。

合成データでの検証では、静止した台形 (面積 17.5%) を **6 頂点・17.5%** で
復元し、動きの無い場面ではガードが働いて中止した。

- `--crop-top` は `hw_params.yaml` の `crop_top_frac` と**同じ値**にすること。
  座標の基準がクロップ後の画像なので、食い違うとマスクが上下にずれる
  (食い違ったまま起動すると camera_node が ERROR を出す)。
- **塗りすぎに注意**: BEV が使う手前の路面まで消さないこと。目安として
  `bev_near_x_m` = 0.15m の路面は画面の上から約 72% の行に写る。

### 4c. 上部クロップの量

`hw_params.yaml` の `crop_top_frac` (既定 0.10) が、コース外の見物人や
会場の構造物を配信前に切り落とす量。**0.19 以上にしないこと。**
掲示板の下端は床から 65cm、カメラは 12cm なので、距離 d[m] の標識の仰角は
atan(0.53/d)。d=1.0m で 28 度 = 元画像の上から約 19% の位置に写るため、
そこまで切ると 1m 手前の標識が見えなくなる。

変えた場合に連動して直すもの:

| 対象 | 内容 |
|---|---|
| `perception.yaml` の `roi_top`/`roi_bottom` | `(roi_old - crop_top) / (1 - crop_top - crop_bottom)`。クロップ前の基準値は 0.10 / 0.42 |
| `sim.yaml` の `cam_crop_top_frac` | 実機と同じ値にする。ずらすと sim の検証が実機と一致しない |
| `bev_sim.yaml` | `make_bev_sim.py` を再実行して作り直す |
| `camera_mask.yaml` | `mask` を作り直す |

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

**コースの x 方向の実測 (2026-09-19 追加)** — sim のコースは y を記載寸法 (レーン 140cm・⑤ 70/70cm)、x を
板の枚数 (180cm 板 = 支柱芯々 186cm) から組み直してある (`docs/regulation.md` 9 章 #7)。メジャーで次の 3 つを測って確かめる:
左壁から L1/L2 仕切りの先端までの距離 (sim 8.10 m)、①トンネルのヘアピンの開口 = 仕切り先端〜右壁 (sim 2.20 m)、
右下の斜め板の形 (sim は下辺の東端 9.45 m から右壁の y 1.42 m まで。ここだけ板の長さで閉じないので成り行きのはず)。
もう 1 つ、**④の北の出口**: 滑り板の北東の角から右上の斜め板までの幅 (sim 0.49 m)。sim でいちばん余裕が薄い場所で、
斜め板の位置は板の枚数からの推定。0.2 m 以上ずれていたら `course.py` の `_TIP` / `_RW_Y0` を直して
`tools/make_route_driven.sh` を回し直す (走行記録も取り直す)。

**⑤の内法幅と、脱出の狭所切替 (2026-09-19 追加)**

- メジャーで⑤の**内法幅** (板の内面〜仕切りの内面、支柱の張り出しも) を上下 2 レーンとも測る。
  規約 p.24 の記載は 70 / 70 cm (壁芯)。内法は 0.66〜0.68 m の見込みで、sim は 0.70 m で置いてある
  (`course.py` の `fix_y`)。0.66 m を割っていたら `MINICAR_NARROW_LANE_M=<実測>` で sim を回し直す。
- ⑤の中に車を置いて、左右 ToF の和を読む:
  ```bash
  ros2 topic echo /sensors/tof_left --field range
  ros2 topic echo /sensors/tof_right --field range
  ```
  和が `recovery_controller.narrow_width_m` (既定 1.0) を確実に下回り、主通路 (幅 1.40 m) では
  上回ることを確認する。これで⑤内のスタックだけ、舵と回頭量を絞った脱出になる
  (sim: 車体が仕切りに触れた本 21 本中 8 → 0。`docs/night2_2026-09-18_report.md`)。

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

### 10a. 経路計画 / MPPI 構成 (既定) — 効くのは `ay_limit` だけ

既定構成 (`use_planner: true`・`use_mppi: true`) では速度は `planning.yaml`
で決まり、下の `lane_follow_controller` の値は反応制御に落ちたときだけ効く。

```yaml
local_planner:
  v_max: 3.00        # 車体最高速。上限は掛けない (下げると逆に遅い)
  ay_limit: 7.2      # μg の 86% (安定性優先。98% の 8.20 と 3周 +0.2 s で余裕が増える)。ここだけを動かす
mppi_controller:
  ay_limit: 7.2      # local_planner と必ず同じ値
  v_max: 3.0
```

- コーナー速度は `ay_limit` と曲率で既に律速しており、`v_max` を最小半径に
  合わせて下げると遅くなる (sim 実測)。**動かすのは `ay_limit` だけ**。
- μ を 12. で実測したら `ay_limit = 0.86〜0.98 × μg` の範囲で 3 周タイムと
  救済回数を掃引する。98% を超えると悪化する (sim 実測)。2026-09-13 の
  A/B では 86% (7.2) と 98% (8.20) のタイム差は 0.2 s で帰無ペアの散らばり
  以内、壁余裕 min は 0.37 → 0.39 m。**安定性優先で 86% を既定にした**。
  同夜の掃引 (14 構成 × 10 本) では 7.6 がスタック注入で接触 1 回、6.8 は 7.2 と
  差なし。耐久 300 周 (30 周 × 10 本) は救済・接触ゼロ。**コスト重み (w_wall /
  w_cte) は壁余裕と参照線追従の交換にしかならず、両方を増やせたのは参照線の
  引き直しだけ** — 余裕が要るときは make_route.py 側を直す。
  (docs/overnight_2026-09-13_report.md)
- ★**初走行は `ay_limit: 4.0` から始める (2026-09-20 追加)。** μ は未実測で、sim では「μ が想定より 20 % 低い」時に
  7.2 のままだと車体外周の余裕が 0.21 → 0.03 m まで減り (cte p95 0.49 m。①トンネルのヘアピンの出口で外へ滑る)、
  μg の 86 % (5.74) に下げても戻らなかった。**4.0 で完全に戻る** (0.21 m・cte p95 0.17 m)。通常の μ での代償は
  3 周 +1.3 s (5.0 なら +0.5〜0.9 s で、cte p95 はむしろ 0.18 → 0.13 m に良くなる)。
  走るたびに `python3 tools/bag_eval.py <bag>` で cte p95 と壁余裕を見て、悪化しない範囲で 4.0 → 4.5 → 5.0 → … → 7.2 と上げる。
  「μg の 86 %」は μ 0.85 の上で決めた値で、低μ でそのまま当てはまる比率ではない。
- 同じ検証で、**舵の実現率が 0.8 だった (切れ角が足りない) 場合は 3 周 +5.5 s・余裕 0.02 m** まで悪化し、
  `mppi_controller.steer_realization: 0.8` を入れると完全に戻った。⇒ 12. の舵の実現率は、速度を上げる前に測って入れる。
  速度スケール (タイヤ径・減速比) ±5 %、縦の応答 2 倍、μ +20 %、舵 1.2 は走りには無害だった。
- 2 つのノードの `ay_limit` は必ず揃える (速度計画が 2 か所にあるため)。
- 判定は設計記録 (台帳) の「検証の規律」どおり、**同一設定 2 本 (帰無ペア)
  を必ず含めて** 差がノイズを超えるかで見る。

### 10b. 反応制御 (lane_follow) 構成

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

## 12. MPPI の車両モデル較正 ★試走会① (10/10) で必ず★

MPPI はロールアウトが車両モデルそのものなので、ここがずれると全部ずれる。
当日の順番・所要・合格線は設計記録の **「当日メニュー」タブ**
([minicar2026_design_record.html](minicar2026_design_record.html)) が正。
ここには結果を書き込む先だけ書く。

| 測る量 | やり方 | 合格線 | 書き込む先 (`planning.yaml` → `mppi_controller`) |
|---|---|---|---|
| 舵の実現率 | 静止で δ 指令 −0.42〜+0.42 rad の階段 (9点×3回)、実タイヤ角を分度器/写真で測り線形回帰 | R² > 0.95 | `steer_realization` (設計値 1.0) |
| サーボ時定数 | 直線を一定速で走りながらステップ操舵、IMU ヨーレートの立ち上がりから τ 回帰 | 実ログ 3 本 | `steer_tau_s` (設計値 0.06) |
| タイヤ径・総減速比 | 直線 5.00 m を一定速で走り、車輪速パルス総数と実走距離を突き合わせ。径はノギス (荷重あり/なし) | 距離誤差 < 2% | `hw_params.yaml` の駆動系定数 (2. 車輪速較正と同じ) |
| μ (カーペット) | 5.00 m 全開加速 → 惰行、全開制動。加速度から μ ≒ a/g。3 本ずつ | ばらつき < 10% | `ay_limit` (現行 7.2 = μg 86%、安定性優先) を local_planner と mppi の両方で揃えて再掃引 |

較正前でも **実機スモーク** (`use_mppi: true`・低速 v_max 0.6・2 周) は
やっておく。見るのは `/mppi/diag` (N_eff が K の 5〜40% に入るか、
dt 上限到達数) と `/mppi/healthy` が誤って False にならないこと。タイムは
測らない。yaml は編集せず、起動引数で切り替える (録画は既定で入る):

```bash
ros2 launch minicar_bringup race.launch.py use_mppi:=false             # ⑤ 現行構成 (PP) のベースライン
ros2 launch minicar_bringup race.launch.py use_mppi:=true v_max:=0.6   # ⑧ MPPI スモーク (較正前・低速)
ros2 topic echo /mppi/healthy
ros2 topic hz /mppi/diag          # 30 Hz を割らないこと
ros2 topic echo /mppi/diag        # [N_eff, solve_ms, ...] 陽性対照カウンタ
```

走行前チェック (凍結後の本番構成): デバッグ録画 (カメラ + rosbag) を
有効にした実運用状態で制御周期が 29.5 Hz を割らないこと。録画は
race.launch.py の既定 (`record:=true`) で入るので、その状態のまま測る:

```bash
ros2 topic hz /mppi/diag /drive_cmd /fusion/odom   # いずれも 29.5 Hz 以上 (fusion は 15 Hz 設計)
ls -la ~/bags/                                     # <日時>_<mode>/ が増えていること
python3 tools/bag_check.py ~/bags/$(ls -t ~/bags | head -1)   # 解析用のトピックが揃っているか (docs/rosbag_trial_1010.md)
```

---

## 較正値の保存

較正が終わったら、変更した yaml を必ずバックアップしてください。

```bash
cd ~/minicarbattle2026
tar czf calib_$(date +%Y%m%d).tar.gz \
  jetson/ros_ws/src/*/config/*.yaml
```
