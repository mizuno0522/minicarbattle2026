# 較正手順 — 試走会でやること

**このドキュメントの項目を全部通すまで、まともに走りません。**
コード内の `★` 印のパラメータが全部ここに対応しています。

想定所要時間: 初回 3〜4時間 / 2回目以降 1時間

---

## チェックリスト

- [ ] 0. 接続確認 (起動前 `check_hw.sh`、起動後 `check_live.sh` = 0a.)
- [ ] 0b. **センサ取付位置の実測 (LiDAR / ToF / 超音波)。ビームの高さが壁の帯 30〜119 mm に入っているかも** ← 実走前に必須
- [ ] 1. PWM 較正 (ステアリング / スロットル)
- [ ] 2. 車輪速較正 (ドライブトレイン定数)
- [ ] 3. IMU バイアス確認
- [ ] 3b. **地磁気の較正 (fusion が向きに使う)**。スクリプト: `./jetson/scripts/calibrate.sh`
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
./jetson/scripts/check_hw.sh                       # 依存・デバイスの有無・LiDAR の到達・MAXN
python3 jetson/ros_ws/tools/hw_check.py            # ROS を上げずに装置へ直接つないで一括チェック (✎ 10/8)
```

`hw_check.py` は Jetson 本体 (温度・電源・ディスク)・ネットワーク・LiDAR (SCIP 直結、点数・周期・前方の写り込み)・
IMU (I2C 直読、加速度ノルム・ジャイロ)・CSI カメラ・Nano 経由の ToF 4 本・超音波 2 本・RPM を見る。
arduino_bridge・rplidar_node・camera_node が動いている間は使えない (同じ装置を掴む)。`--reset-nano` で Nano を再起動して
ToF の初期化からやり直す。ToF・超音波の値だけ見続けるなら `tools/sensor_watch.py` (ROS 不要)、
サーボの限界を見るなら `tools/steer_step.py <us>:<秒> ...` (車体を浮かせて)。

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

### 0a. 起動後の点検 (中身) — `check_live.sh`

`check_hw.sh` は「繋がっているか」まで。起動後に**値が正しいか**を一括で見る
(各トピックの周期・遅延、IMU の重力・ジャイロの残り・雑音・ドリフト・凍結、地磁気の大きさ・伏角・
融合のゲート・較正ファイル、LiDAR の点数・有効点・写り込み・TF、ToF/超音波の途切れ・近い誤検出、
車輪速・状態ビット・link_hz・受信エラー、カメラの fps・明るさ、/fusion/state の ok_* と data_health)。
項目ごとに OK / 注意 / ★NG と直し方を出し、★NG があれば終了コード 1。

```bash
ros2 launch minicar_bringup calibration.launch.py      # 別端末。LiDAR も見るなら minicar_hw lidar.launch.py を足す
# 「ジャイロバイアス確定」のログが出てから、車を床に置いて触らずに:
./jetson/scripts/check_live.sh                         # 静止点検 15 秒 (LiDAR 無しなら --no-lidar)
./jetson/scripts/check_live.sh --duration 60           # ヨーのドリフトを 1 分で (3. の確認を兼ねる)
./jetson/scripts/check_live.sh --heading-deg 0         # 車をコースの x 軸の向きに置いて、地磁気の方位と mag_declination_deg を見る
./jetson/scripts/check_live.sh --mag-turn              # 手で左に 90〜180° 回し、地磁気とジャイロの回る向き・量を比べる
./jetson/scripts/check_live.sh --motor-test --actuators   # ★車輪を浮かせて★ モーター電流で地磁気が乱れないか・舵と車輪を目視
```

- `--motor-test` / `--actuators` は `/actuator_cmd` を直接出す。cmd_arbiter (race.launch.py) が動いていると拒否する。
  `yes` と打つまで動かさず、終わり・Ctrl-C で必ずニュートラル + ディスアームを送る。
- 静止中に動いていたら「静止していたか: 注意」になり、静止前提の項目は参考値。測り直す。
- **`--mag-turn` は初回に必ずやる。** 地磁気の方位がジャイロと逆に回ったら ★NG (軸の取り違え)。
  直すまで `fusion.yaml` の `use_magnetometer: false` で走る。

---

## 0b. センサ取付位置の実測 ★初回の実走前に必須★

**測らないと、走行できても全部ずれる。** 占有格子・地図照合・後退判定の
すべてが「センサが車体のどこに付いているか」を前提にしている。

### LiDAR (RPLIDAR A1M8)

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

> **スクリプトでやるなら** (`./jetson/scripts/calibrate.sh` の 10):
> コースの角 (まっすぐな板の横に平行、前にも板) に置いて、メジャーで車体の側面・前端から板までを測り
> `python3 tools/calib/lidar_mount_calib.py --side left --side-dist 0.20 --front-dist 0.60 --write --also-sim`。
> 横の板の線の傾き → `lidar_mount_yaw_rad`、距離の差 → `lidar_mount_y_m` / `lidar_mount_x_m` を出し、
> fusion.yaml (と `--also-sim` で sim.yaml) を書き換える (元は `.bak`)。車体中心からの寸法は
> `--body-half-width` (既定 0.11) / `--front-overhang` (既定 0.20) を実測で渡す。車体が板と平行でないと、その角度がそのまま yaw に入る。

### ToF / 超音波

`minicar_hw/config/hw_params.yaml` の `tof_side_offset_m`,
`sonar_forward_offset_m`, `sonar_rear_offset_m`。
後方45度 ToF を廃止したので、**後退時に見えるのは後方超音波 1 本だけ**。
「ぶつかる前に止まれるか」がこの 1 本に懸かっているので特に実測すること。
併せて `control.yaml` の `rear_corner_margin_m` (既定 0.05) を、
舵を切ったまま下がったときに車体の角が真後ろより何 cm 先へ出るかで決める。

> **スクリプトでやるなら** (`calibrate.sh` の 11 / 12): `python3 tools/calib/range_calib.py measure --open`
> で、各センサの前 0.2 / 0.5 / 1.0 m に板を置いて 5 秒ずつ記録し、ずれ・sd・外れ・途切れ (inf)・何も無いときの誤検出の割合を出す
> (不安定さの数値化)。`range_calib.py live` は全センサを流しっぱなしで表示 (配線を揺すって途切れを探す)。
> 車体中心からの距離で置けば (`--ref base_link --write`) 上の 3 つの取付値も書くが、**今のコード (arduino_bridge・
> sensor_fusion) はこの 3 つを読んでいない** (読みを車体中心からの距離として格子に置く = 取付距離ぶん近くに見る安全側)。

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

> **スクリプトでやるなら** (`calibrate.sh` の 6 / 7):
> - ステア: `python3 tools/calib/steer_calib.py pwm --write` (対話式。a/d で ±10 us、z/c で ±2 us、1/2/3 で
>   中央・左端・右端を決め、w で hw_params.yaml の `steer_center_us` / `steer_left_us` / `steer_right_us` を書く)。
>   arduino_bridge に us を直接送る口は無いので、/actuator_cmd の steer_norm を今の設定から逆算して送る。
>   届くのは bridge の今の [right, left] の中だけ (既定 1100〜1900 = FW のクランプと同じ)。範囲を広げて試すなら
>   bridge を止めて `--serial` (Arduino に直結)。書いたら arduino_bridge を再起動。
> - スロットル: `python3 tools/calib/throttle_calib.py --write` (駆動輪を浮かせる)。5 us 刻みで前進・後退の
>   動き始めを探し、`cmd_arbiter.min_throttle_to_move` (浮かせた値 + 0.02) を書く。デッドバンドの中点が 15 us 以上
>   ずれていれば `throttle_neutral_us` も。**前進指令で車輪が前に回るかは人が見て答える** (RPM センサは向きが分からず、
>   bridge は指令の符号で車輪速に符号を付けるので数値では分からない)。逆なら FW の `THROTTLE_REVERSED`。
>   後退は FW がブレーキ → 中立 → 後退の順に出すので、スクリプトは負の指令を出すだけ。
> - どちらも `--max-throttle` / `--max-time` に上限があり、終了と Ctrl-C でニュートラル・中央を送る。

### 1a. 走った録画から舵の中立・効き・むだ時間を出す (✎ 10/14)

車を浮かせた較正では中立のずれ (走らせると流れる) とむだ時間は出ない。走行の録画 (閉じた bag) から出す:

```bash
cd jetson/ros_ws/tools/realcar_run
python3 scan_truth.py ~/bags/<録画> --out truth_<録画>.npz      # LiDAR を地図に当て直した本当の位置・速度
python3 ident_truth.py truth_*.npz --out ident.json              # 舵の中立・小さい舵の効き・遅れ・加速・ブレーキ
python3 ../sim_real1012/weave.py truth_*.npz                     # 直線ごとの向きの振れ幅と舵指令の標準偏差
```

- **中立**: `ident_truth.py` が「指令 +0.055 で直進」のように出し、`steer_center_us` をいくつ動かせば打ち消せるかも出す
  (10/12 の M-05 で +22 us、未反映)。ステアのロッドを作り直したら測り直す
- **効き**: 中立のずれを除いた小さい舵の効き。10/12 は左右とも設定の 0.95 倍 → `steer_realization` は 1.0 のまま。
  速度に `/fusion/odom` (スロットルからの見積もり) を使うと過大評価で効きが小さく見える (「左 0.72 / 右 0.45」は見かけだった)
- **むだ時間**: 指令と曲率の相関の山 (10/12 は 0.14 s、一次遅れがあると長めに出る)。sim (`vehicle:=m05real`) の
  `steer_delay_s` 0.13 で直線の振れ幅 (実機 L2 28〜35 度・L3 24〜28 度) が再現する。補償は
  `tune.py mppi_controller.delay_comp_s=0.10` (走行中に入れられる。既定 0、実機は未走行)

---

## 2. 車輪速較正 ★最重要★

オドメトリ・周回判定・スリップ検出のすべてがここに依存します。

### 帯の読み取りの確認 (後輪センサ、組み立てた直後に 1 回)

後輪の白い帯 6 本を赤外線センサで数える (Nano の D11)。タイヤを浮かせ、`arduino_bridge` だけを起動して行う。

```bash
ros2 launch minicar_hw hw.launch.py use_camera:=false      # 別の端末
python3 tools/calib/rear_band_check.py turn                # 手で 1 回転 → ちょうど 6 本なら合格
python3 tools/calib/rear_band_check.py still --seconds 30  # 触らずに 30 秒 → 0 本なら合格
python3 tools/calib/rear_band_check.py spin                # 速く回す → 最高の本数/秒 (3 m/s = 約 100 本/秒)
```

- センサとの距離は 1・2・3 cm の順に試し、つまみで「白で点灯・黒で消灯」にする。前後 5 mm 動かしても変わらないこと
- サスペンションを手で押し込んで `turn` をもう一度。センサがタイヤに当たらず、6 本のままであること
- 7 本以上なら溝などを余分に数えている。足りなければ帯を 4 本に減らし `pulses_per_motor_rev: 4.0` に
- `still` で数えたら、帯の境目で止まり、振動を数えている。車輪を少し回してやり直す。消えなければ FW の `RPM_DEBOUNCE_US` を見直す
- 右の後輪に付ける前提で `hw_params.yaml` の `wheel_lateral_offset_m` は負。左に付けたら正にする。左右の後輪の間隔の半分を測って入れる

### 手順 (167 本進めて距離を測る)

1. `python3 tools/calib/wheel_scale_calib.py count --runs 2 --write` を起動する (約 5 m の直線が要る)
2. 車を少しずつ押し、センサの灯が点いた瞬間に止めて床に印を付け、Enter (ここが 0 本。始点の 1 本は数えない)
3. 手でまっすぐ押し、**167 本目**が点いた所で止めて Enter。始点から同じ所までの距離 L をメジャーで測って入れる
4. 2 回以上測り、差が 10 mm 以内なら合格。`tire_diameter_m = L × 6 ÷ (167 × π)` が書かれる。`arduino_bridge` を起動し直す

5 m で本数を数えると 1 本の違いで 0.6 % ずれる。本数を決めて距離を読めば、読みが 5 mm ずれても 0.1 %。

`gear_ratio_total` と `pulses_per_motor_rev` を個別に合わせる必要はなく、
`tire_diameter_m` で吸収してよい (3つは積でしか効かないため)。

> **スクリプトでやるなら** (`calibrate.sh` の 8 / 9):
> - 距離を先に決める従来の方式 (tape): `python3 tools/calib/wheel_scale_calib.py tape --distance 5.0 --runs 2 --write`。始点と終点で Enter、
>   その間の本数 (/sensors/wheel_pulses) から `tire_diameter_m` を書く (手で押す。`--drive` で低速走行)。
> - LiDAR: `python3 tools/calib/wheel_scale_calib.py lidar --runs 2 --write`。平らな壁に正対して 3〜5 m 離して置き、
>   壁までの距離 (点に当てた直線までの垂線) の変化を真の距離にする。メジャー不要。LiDAR の誤差が効くので 3 m 以上動かす。
>   `--drive` なら壁の手前 0.8 m (`--stop-dist`) で自動で止まる。
> - 「今の値」は起動中の arduino_bridge の値 (yaml と違えば警告)。書いたら arduino_bridge を再起動。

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

#### 車輪のセンサなし (`rpm_model:=true`) のとき (✎ 10/11、10/10 夕〜11/8 の車)

`/vehicle_status` の車輪速は見積もりなので上の手順は使えない。正面の壁までの LiDAR の距離の減り方から速度を出す。

```bash
# hw.launch.py を rpm_model:=false で起動 (true だとスロットルが 0.16 で頭打ち)。race.launch.py (cmd_arbiter) は止めておく
python3 tools/calib/throttle_speed_lidar.py --throttle 0.12 --dry   # 走らずに正面の距離と置き方だけ確かめる
python3 tools/calib/throttle_speed_lidar.py --throttle 0.12         # 3 m 走って止まる (--dist で変更)
python3 tools/calib/throttle_speed_lidar.py --throttle 0.16         # 1 段ずつ上げる: 0.12 → 0.16 → 0.20 → 0.25
python3 tools/calib/throttle_speed_lidar.py --fit                   # 記録から v = gain × (thr − offset) を出す
```

- 置き方: 正面に壁が見える長い直線 (L1 のスタート位置から東向き)。要る直線の長さは起動時に表示され、足りなければ走らない
- 止まる条件: 進んだ距離・時間 (`--max-time`)・正面の残り・横の近さ・スキャンの途絶。スロットルは `--max-throttle` (既定 0.30) まで
- 速度が伸び続けている段 (定常に達していない) は式に使わない。`--dist` を長くして取り直す
- 記録は `scratchpad/realcar_run/throttle_speed.csv`。出た式を 2 か所に入れる:
  - `hw_params.yaml` の arduino_bridge: `rpm_model_fwd_gain`・`rpm_model_fwd_offset`・`rpm_model_max_throttle`・`rpm_model_v_max`
    (既定 10.0 / 0.075 / 0.16 / 1.2)
  - 速度制御の見込み: `race.launch.py` に `ff_gain:=<1/gain> ff_offset:=<offset>`
    (恒久にするなら control.yaml の `throttle_ff_gain`・`throttle_ff_offset`)
- ★ 既定の `throttle_ff_gain` 0.45 は sim の線形の車用で、実機の ESC (10/10 の低速の実測で v = 10×(thr−0.075)) には 2〜3 倍強い
  (目標 0.4 m/s に 1.05 m/s ぶんのスロットル)。較正の前でも `ff_gain:=0.10 ff_offset:=0.075` を付ける (実機未確認)
- sim で通した結果: 実際 13.0×(thr−0.070) に対し 12.5×(thr−0.068)。実機では未実施

#### ESC (TBLE-04SR) のハイポイント設定 (✎ 10/12 実施)

説明書は使用前の設定を必須としている。送信機の代わりに Nano から中立・全開・全閉の信号を出す。**車輪は浮かせる。**

```bash
# 走行スタックは止める。ブリッジだけをスロットルの上限なしで起動し、esc_val ファイルの値を出し続ける
python3 install/minicar_hw/lib/minicar_hw/arduino_bridge.py --ros-args --params-file <hw_params.yaml> -p rpm_model_max_throttle:=1.0 &
cd tools/realcar_run && echo 0 > esc_val && python3 esc_hold.py &     # まず中立
```

1. ESC の電源を入れる (SET は押さない。「ピ」1 回で起動)
2. SET を長押しし、LED が赤になったら離す → 赤の点滅
3. `echo 1.0 > esc_val` (前進全開) → SET を 1 回 → 赤 2 回点滅と長めの消灯のくり返し
4. `echo -1.0 > esc_val` (全閉) → 2 秒ほど待って SET を 1 回 → 消灯で完了。`echo 0 > esc_val`、`rm esc_val` で終了

- 設定モード中はモータは回らない。「SET を押しながら電源を入れる」は別メーカーの手順で、緑の点滅にはならない
- 全閉の信号は出し始めて約 1.2 秒後に FW が 0.1 秒だけ中立を挟む (後退への切り替え)。SET はその後に押す
- 10/12 は設定の前後で前進・後退の向きも低速の速度の式も変わらなかった

#### ブレーキの効き (✎ 10/12)

- ESC にニュートラルブレーキの設定は無い。`cmd_arbiter.coast_brake` (前進中にスロットルが 0 以下ならこの強さのブレーキ、
  実機 1.0) で作る。実測 (✎ 10/13 訂正): 減速度 = 0.6 + 0.2v + 1.5 × |スロットル|、全開付近で 1.4〜2.0 m/s²
  (LiDAR を地図に当て直した速度から。10/12 に書いた「0.5 で 1.5〜2.3、1.0 で 2.6〜4.0」は推定速度の変化から出した値で過大)
- 録画から出す: `tools/realcar_run/brake_stat.py <閉じた bag>` (負のスロットルの区間ごとの減速度)。
  **録画中の bag を開かない** (mode=ro でも recorder が database is locked で落ちる)。recorder を SIGINT で閉じてから読む
- RPM なしの車輪速の見積もりはブレーキの強さに比例させる: `hw_params.yaml` の `rpm_model_brake_gain` 3.5 / `rpm_model_brake_max` 4.5
  (減速 = `rpm_model_coast_decel` 0.6 + 3.5 × |スロットル|)。2.0 一定のままだと角の進入のたびに位置の推定が先へ流れる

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

> **スクリプトでやるなら** (`calibrate.sh` の 1 / 2): `python3 tools/calib/imu_calib.py --recalib`
> (水平な床で 30 秒触らない)。ジャイロの残りのバイアス・ノイズ・ヨーのドリフト (度/分)、加速度ノルム
> (9.807 から 0.15 以上ずれたら 6 面較正 `accel_calib.py` を促す)、取付の傾き (roll / pitch)、IMU が上下逆・横倒しでないか、
> `/imu/is_still` が成り立つかを出す。ジャイロのバイアスは mpu9250_node が起動ごとに推定するので書く値は無い
> (静止判定の閾値 `still_gyro_sd` / `still_accel_sd` が実測ノイズに対して狭いときだけ `--write` で広げる)。

## 3b. 地磁気 (AK8963) ★sensor_fusion が向きに使う★

`fusion.yaml` は `use_magnetometer: true` (EKF のヨーを地磁気で補正する) なので、
`mag_calib.yaml` が既定値 (オフセット 0・単位行列) のままだと車体の鉄・配線の分だけ向きがずれる。
`/imu/mag_raw` は mpu9250_node が `mag_axis_remap` (既定 `ak8963`) で imu_link の軸にそろえた後の値 [T]、
`/imu/mag = mag_softiron_matrix @ (raw - mag_offset)`。sensor_fusion は x, y だけを使い、
方位 = `-atan2(y, x) + mag_declination_deg`、`|B水平|` が `mag_nominal_ut` の ±45 % を外れた更新は捨てる。

**スクリプトでやる** (`calibrate.sh` の 3 → 4 → 5、コースで 14):

1. `python3 tools/calib/mag_calib.py fit --write` — 鉄の少ない床で、走るときの構成のまま、最初の 3 秒は静止、
   その後ゆっくり水平に 2 周以上 (できれば持ち上げて 8 の字も)。水平だけなら楕円 (ellipse)、傾けたデータが十分なら
   楕円体 (ellipsoid) で hard-iron / soft-iron を出し `mag_calib.yaml` と `mag_nominal_ut` を書く。
   方位の区画 (12 分割) の埋まり・回転数・補正後の大きさのばらつき (目安 2 % 以下)・**方位とジャイロの食い違い**
   (p95 < 5 度) を出し、足りなければ警告 (警告があると `--force` 無しでは書かない)。
   方位の回る向きがジャイロと逆なら `mag_axis_remap` が実機と合っていない (直して取り直す)。書いたら mpu9250_node と sensor_fusion を再起動。
2. `mag_calib.py check` — 再起動後に回して、方位/ジャイロの傾き (+1) と食い違いを確かめる。
3. `mag_calib.py motor` — 車輪を浮かせてスロットル 0.10 / 0.15 / 0.20 とステア左右いっぱいで地磁気の変化 (uT・方位の度) を測る。
   5 度を超えたら IMU を電源線から離す・線をより合わせる・直るまで `use_magnetometer: false`。浮かせた空転は走行より電流が小さい。
4. コースで `mag_calib.py heading --write` — 地図の x 軸 (スタートの直線の外壁に平行、進行方向) を 0 度として
   0 / 90 / 180 / 270 度に置き、`mag_declination_deg` (= 地図のヨー + atan2(by, bx) の平均) と `mag_nominal_ut` を書く。
   姿勢ごとの食い違いが 10 度を超えたら、その場所で fit をやり直す。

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

> **スクリプトでやるなら**: 舵の実現率は `python3 tools/calib/steer_calib.py radius --steer 0.5,-0.5 --write`
> でも確かめられる (床で一定舵・低速の円。半径 = 車輪速 / ヨーレート → 実舵角 = atan(L/R) → 実現率を
> `mppi_controller.steer_realization` に書く)。車輪速の縮尺 (2.) を先に直しておくこと。タイヤ径は 2. のスクリプト。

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
