# ハードウェア構成・配線・プロトコル

---

## 部品構成

| 役割 | 部品 | 備考 |
|---|---|---|
| メインCPU | Jetson Orin Nano Developer Kit | JetPack 6 (Ubuntu 22.04) / ROS 2 Humble |
| 低レベル制御 | Arduino Nano V3.0 (FTDI, ATmega328P) | 5Vロジック |
| シャーシ | タミヤ 1/10 **M-05** (前輪駆動) | ホイールベース **210mm** / 車体幅 190mm |
| ESC | タミヤ TBLE系 等 | 前進/ブレーキ/後退対応のもの |
| ステアリングサーボ | 標準サーボ | 1100-1900µs |
| メインカメラ | **IMX219-222 Degree** (222度 広角魚眼CSI) | **Jetson CSI-0 に直結** |
| **広域測距** | **北陽 UST-20LX** | **Jetson に Ethernet 直結。無制限部門のみ。★現物未着 (下回りは実装済み)** |
| 前方測距 | HC-SR04 | 5V。Arduino |
| 後方測距 | HC-SR04 | 5V。Arduino。LiDAR の死角 (後方90度) を埋める |
| 近接測距 | **VL53L1X × 4** | 前45度×2 / 真横90度×2 (すべて前方側)。Arduino |
| 姿勢 | MPU-9250 (地磁気センサ内蔵) | **Jetson の I2C に直結** |
| 車輪速 | **HOBBYWING RPMセンサ** (ブラシレス用) | オープンドレイン出力。Arduino |

### 接続の切り分け

| 接続先 | センサ |
|---|---|
| **Jetson に直結** | カメラ (CSI) / IMU MPU-9250 (I2C) / LiDAR (Ethernet, 無制限部門のみ) |
| **Arduino Nano 経由** (USB シリアル) | ToF × 4 / 超音波 × 2 / RPM センサ |

カメラと IMU は帯域とレイテンシが効くので Jetson に直結する。
それ以外 (測距と RPM) は Arduino が読み、USB シリアル (`/dev/ttyUSB0`, 115200)
で Jetson へ 6 バイト固定長フレームとして流す。

> **車両規定**: 全長470 × 全幅220 × 全高300 mm 以内に収めること。

### M-05 (前輪駆動) にした影響

ホイールベースが 257→210mm に縮み、最小回転半径は 0.58→0.47m
(最大曲率 1.7→2.12) になった。ただし**「同じ半径を曲がれる速度」は
変わらない** — 摩擦限界 v²=µgR にホイールベースは出てこないため。

FF で効くのはむしろ悪い方で、**加速中は前輪が駆動に取られて曲がらなくなる**。
実測 (v=2.2m/s・舵いっぱい) では 4m/s² の加速で旋回半径 0.58→0.73m、
5m/s² で 1.12m まで膨らむ。対策は「旋回中に加速しない」走らせ方で、
`local_planner` の横加速度上限 (`ay_limit`) と速度計画がそれを担う。

### センサ配置の考え方

**LiDAR (前方マウント) が広域の主センサ、ToF/超音波が至近の最終安全層。**
ToF 4 本はすべて前方側 (左右45度・左右90度) に向ける。
UST-20LX は 270度しか見えず後方90度が死角になるので、後方を見るのは
**後方超音波 1 本だけ**になる (脱出時の後退判定はこれが頼り)。
LiDAR を積まない構成でも ToF×4 + 超音波×2 + カメラだけで走れる
(`race.launch.py use_lidar:=false`)。

> **後方45度 ToF × 2 は v3.1 で廃止した。** 後退は舵を切ったまま行うので
> 車体後端の**角**が真後ろより先に壁へ届くが、その角を見るセンサが無くなった。
> `recovery_controller` は後方超音波の値から `rear_corner_margin_m` (既定 5cm)
> を引いて安全側に評価している。実機で後退の余裕を詰めるならここを調整する。

### MPU-9250 を Jetson 側に付けている理由

Arduino Nano (ATmega328P) は SRAM 2KB しかなく、
VL53L1X 4個 + HC-SR04 2個 + RPM + サーボ制御で使い切りに近い
(FW v3.1 実測: Flash 39% / SRAM 35%)。
IMU を 100Hz で読んでシリアルに載せると帯域も圧迫する。
Jetson の I2C に直結すれば `smbus2` でバースト読み出しでき、
姿勢推定 (Madgwick) も Jetson 側で完結する。

---

## 配線 — Arduino Nano V3.0

ファームウェア **v3.1** (`arduino/minicar_fw_2026/`) の割り当て:

```
                      ┌─────────────────┐
  ToF 左前45 XSHUT ───┤ D2              ├─── A4 (SDA) ──┬── VL53L1X x4 SDA
  ToF 右前45 XSHUT ───┤ D3              │               │  (全部並列)
  ToF 左90   XSHUT ───┤ D4              ├─── A5 (SCL) ──┴── VL53L1X x4 SCL
  ToF 右90   XSHUT ───┤ D5   Arduino    │
              (空き) ─┤ D6    Nano V3   ├─── A0 ──── HC-SR04後 TRIG
              (空き) ─┤ D9              │
                      │                 ├─── 5V  ──── HC-SR04 VCC
   HC-SR04前 TRIG ────┤ D7              ├─── 3.3V ──── VL53L1X VIN
   HC-SR04前 ECHO ────┤ D8  (PCINT0)    ├─── GND ──── 共通GND
   HC-SR04後 ECHO ────┤ D10 (PCINT2)    │
                      │                 │
  RPMセンサ(HOBBYWING)┤ D11 (PCINT3)    ├─── USB ──── Jetson (/dev/ttyUSB0)
                      │                 │
  ステアリングサーボ ──┤ D12             │
         ESC信号 ─────┤ D13             │
                      └─────────────────┘
```

I2C アドレスは XSHUT の並び順に `0x30`(左前45) `0x31`(右前45) `0x32`(左90)
`0x33`(右90)。**D6 / D9 は v3.0 で後方45度 ToF に使っていた空きピン。**

### 注意点

- **VL53L1X は 4 個とも I2C に並列でぶら下げ、XSHUT で 1 本ずつ起こして
  アドレスを振る。** 全部 LOW で寝かせる → 1 本 HIGH → `0x30+i` に変更 →
  次、を順に繰り返す。既定アドレスは全個体 `0x29` なので、
  この順序を守らないと必ず衝突する。1 本欠けても残りは動く実装。
- **同型 ToF を並べるとクロストークする。** FW は 10ms のラウンドロビンで
  1 本ずつ測距しており (4本 → 各 25Hz)、同時発光させていない。
  6本時代は 8ms x 6 = 48ms (各約20Hz) だったので、**2 本減らしたぶん
  レートが上がっている**。
- **測距周期 (`startContinuous(40)`) とポーリング周期が同じ 40ms** なので、
  位相のずれで「まだ新しい値が無い」順番が出る。その回は無効値を送らず
  黙る (無効値 = 「壁が見えない」と解釈されるため)。200ms 送れなければ
  無効値を送って Jetson 側の値が古いまま残らないようにしている。
- **超音波は前後でクロストークする。** 前後交互に 40ms 間隔で撃つ
  (各12.5Hz)。前後同時にトリガしないこと。
- **HC-SR04 の ECHO は PCINT 割り込みで計測する。**
  `pulseIn()` は最大30ms ブロックし、その間サーボ更新もシリアル受信も止まる。
- **RPM (D11=PB3) / 前ECHO (D8=PB0) / 後ECHO (D10=PB2) は同じ PCINT0
  割り込みベクタ。** ISR 内で `PINB` の前回値と比較して判別している。
- **Servo ライブラリは Timer1 を使う**ので D9/D10 の `analogWrite` は使えない。
  D12/D13 をサーボ出力に使っているので影響しない。
- **RPMセンサはオープンドレイン**なので `INPUT_PULLUP` にする。
- ESC/サーボの電源は受信機用BEC から取り、Jetson の 5V とは分離すること。
  GND は共通にする。

---

## 配線 — Jetson Orin Nano

| 接続先 | インタフェース | 備考 |
|---|---|---|
| IMX219-222deg (222度魚眼) | CSI-0 (22pin FPC) | `sensor-id=0` |
| MPU-9250 (加速度/ジャイロ/地磁気) | 40pin ヘッダ I2C Bus 1 (Pin3=SDA, Pin5=SCL) | アドレス 0x68 (AK8963 は 0x0C) |
| Arduino Nano | USB-A | `/dev/ttyUSB0` |
| UST-20LX (無制限部門のみ) | Ethernet | 既定 192.168.0.10。★現物未着 |

### LiDAR (UST-20LX) — 現物が届く前にできていること

**2026-08-16 時点で現物は未着。** 機種は UST-20LX で確定なので、
ソフトの下回りは先に入れてある。

- `minicar_hw/config/lidar.yaml` … urg_node 設定 (270度/0.25度/1081点/40Hz、
  測距 0.06〜20m、Ethernet 192.168.0.10:10940)
- `minicar_hw/launch/lidar.launch.py` … urg_node の起動と
  **`base_link → laser` の静的 TF**。実機の urg_node は `frame_id='laser'`
  で配信するので、この TF が無いと RViz が `/scan` を描けない。
  取付位置は `minicar_fusion/config/fusion.yaml` の `lidar_mount_*` を
  読んで使う (= 定義元は 1 箇所)。
- `sensor_fusion` … 占有格子への取り込みと既知地図へのスキャンマッチング。
  `LaserScan.range_min` (UST-20LX は 0.06m) を渡して下限未満を捨てる。
  **下限未満の値は「反射が返らなかった」印**なので、残すと機体の直近に
  幻の障害物が並ぶ。
- ドライバは導入済み (`ros-humble-urg-node` 1.1.2)。
  未導入でも `lidar.launch.py` は警告して LiDAR 抜きで続行する。

**届いたら最初にやること**: `docs/calibration.md` の「0b. センサ取付位置の
実測」で `lidar_mount_x_m` を実測して入れる (既定 0.0 = 車体中心のまま)。
前方マウントなので、入れないと占有格子も地図照合も取付距離ぶん前へずれる。

それまでは `use_lidar:=false` で走る。この構成 (ToF x4 + 超音波 x2 +
カメラ) は sim の `qualify_tof` で 38.6s / 救済0 / 接触0 を確認済み。

### 222 度魚眼カメラの注意

- **180 度を超える魚眼はピンホールへ展開できない** (平面投影で無限遠へ飛ぶ)。
  `camera_node` の既定は `undistort:=false` で生の魚眼をそのまま配信し、
  `lane_detector` が BEV ホモグラフィで必要な範囲だけ補正する。
  `undistort:=true` にする場合は `undistort_output_fov_deg` (既定 120度) の
  中心側だけを切り出す。
- 内部パラメータは `minicar_hw/config/imx219_222deg.yaml`。
  **同梱値は概算のプレースホルダ**。`calibrate_fisheye.py` で必ず取り直すこと。
  同梱値は「222度＝対角画角、円が対角に内接」と仮定した f≈379px@1280 だが、
  **この前提は実機で外れていた** (下記)。
- 較正は **ChArUco** で行う (`--charuco`)。素のチェッカーボードは盤面が全部
  写らないと 1 点も取れず、いちばん較正したい周辺で失敗する。
  手順と合格ラインは `docs/calibration.md` の 4 章。

#### 実測 (2026-08-16、Orin Nano + IMX219-222)

`sensor-mode` ごとに撮り比べて分かったこと:

| mode | 解像度 | イメージサークル |
|---|---|---|
| 0 | 3280x2464 | 四隅が黒く、**円が上下端に接して左右に余白** |
| 3 | 1640x1232 | 同上 (2x2 ビニング) |
| **4** | **1280x720** | 左右は円のまま残り、**上下だけが切れる** |

つまり**イメージサークルはセンサの「高さ」に内接**しており、同梱値が仮定した
「対角に内接」ではない。等距離射影 (r=fθ, θmax=111度) で概算すると

- 全画素基準 f ≒ 1232 / 1.937 ≒ **636 px** (3280 幅)
- mode 4 (2x2 ビニング) では **f ≒ 318 px @1280 幅** → 配信 640 幅で **≒159 px**

**mode 4 を使う理由**: 上下が切れて左右が丸ごと残るという特性が、この用途
(コースの壁を左右いっぱいに見たい / 上の見物人は要らない) と一致する。
ビニングも入るので低照度は mode 3 と同等。publish は 30Hz なので 60fps の
余りぶんは使っていないが、フレームは常に新しいものが取れる。

- **上部クロップと下部マスク**: `camera_node` が配信前に、上端
  (`crop_top_frac`、既定 0.10) を切り落とし、下端の自車の写り込みを
  `camera_mask.yaml` の多角形で塗り潰す。CameraInfo の cy はクロップぶん
  補正して配信される。量の決め方は `docs/calibration.md` 4b / 4c。

```bash
# I2C の確認 (0x68 に MPU-9250 が見えること)
sudo i2cdetect -y -r 1
```

```bash
# カメラの確認
gst-launch-1.0 nvarguscamerasrc num-buffers=1 ! fakesink
```

---

## シリアルプロトコル (v3.1)

固定長 6 バイトフレーム。

```
┌─────┬─────┬──────┬─────┬─────┬─────┐
│ STX │ CH  │ HIGH │ LOW │ CHK │ ETX │
│0x02 │     │      │     │     │0x03 │
└─────┴─────┴──────┴─────┴─────┴─────┘

CHK = STX ^ CH ^ HIGH ^ LOW
```

### Jetson → Arduino

| CH | 名称 | 値 |
|---|---|---|
| 0x01 | `CMD_STEER` | PWM µs (1100-1900) |
| 0x02 | `CMD_THROTTLE` | PWM µs (1100-1900) |
| 0x03 | `CMD_ARM` | 0=ディスアーム(中立ロック) / 1=アーム |
| 0x04 | `CMD_HEARTBEAT` | 任意 (10Hz で送信) |
| 0x05 | `CMD_PING` | → FWバージョンを返す |

### Arduino → Jetson

| CH | 名称 | 値 |
|---|---|---|
| 0x11 | `CH_TOF_LEFT` | mm 左90度 (0xFFFF = 無効) |
| 0x12 | `CH_TOF_RIGHT` | mm 右90度 |
| 0x13 | `CH_SONAR` | mm 前方超音波 |
| 0x14 | `CH_RPM` | 直近50msのパルス数 |
| 0x15 | `CH_STATUS` | ビットフィールド (下記) |
| 0x16 | `CH_VERSION` | FWバージョン (**0x0310**) |
| 0x17 | `CH_TOF_FL` | mm 左前45度 |
| 0x18 | `CH_TOF_FR` | mm 右前45度 |
| 0x19 / 0x1A | (欠番) | v3.0 の後方45度 ToF。**再利用しないこと** |
| 0x1B | `CH_SONAR_REAR` | mm 後方超音波 |

> `arduino_bridge.py` は起動時の `CMD_PING` に対する `CH_VERSION` を
> `FW_VERSION_EXPECTED` (0x0310) と突き合わせ、違えば ERROR を出す。
> 未知チャンネルを受けても警告する (= 古い FW が焼かれている)。

**STATUS ビット**

| bit | 意味 |
|---|---|
| 0 | ARMED |
| 1 | FAILSAFE (指令途絶) |
| 2 | TOF_L_OK (左90度) |
| 3 | TOF_R_OK (右90度) |
| 4 | SONAR_OK (前方) |
| 5 | RPM_OK |
| 6 | REVERSING (ESC逆転シーケンス中) |
| 7 | TOF_FL_OK (左前45度) |
| 8 | TOF_FR_OK (右前45度) |
| 9, 10 | (欠番。v3.0 の後方45度 ToF) |
| 11 | SONAR_R_OK (後方) |

> ToF が 1 本死んでも該当ビットが落ちるだけで、残りは動き続ける。
> `sensor_fusion` は生きているセンサだけで占有格子を作り、
> `FusionState.data_health` を通じて速度を自動的に落とす。

---

## ファームウェアの安全機構

### 1. フェイルセーフ

`FAILSAFE_MS = 300` ms 指令が途絶えると、
スロットルを中立・ステアリングをセンターに固定する。

Jetson がハングしても ROS が落ちても、車は必ず止まる。
レギュレーションの「駐車時、駆動モーターは自律停止していること」
にも同じ経路で対応している (`CMD_ARM 0`)。

Jetson 側 (`arduino_bridge`) にも 250ms の二重タイムアウトがある。

### 2. ESC 逆転シーケンサ

ホビーESCは前進中にいきなり逆転パルスを与えると**ブレーキ**として解釈する。
後退させるには一度中立を挟む必要がある。

FWは前進→後退の切替を検出すると `REVERSE_NEUTRAL_MS = 120` ms 中立を出し、
その後に後退指令を通す。

**これがないと駐車チャレンジ(⑧)でバックできない。**
「駐車枠へのアプローチでは逆走不可、バックのみ可」なので、
位置ずれを修正するには後退が必須。

### 3. PWM クランプ

FW側でも `STEER_MIN/MAX_US`、`THROTTLE_MIN/MAX_US` でクランプする。
Jetson 側の較正値がおかしくてもサーボを壊さない。

---

## PWM 較正

`minicar_hw/config/hw_params.yaml` の以下は**個体差があるため必ず実測すること**。

| パラメータ | 求め方 |
|---|---|
| `steer_center_us` | サーボが直進を向く値 |
| `steer_left_us` / `steer_right_us` | 舵角いっぱいの値 (メカ的な当たりの手前) |
| `throttle_neutral_us` | ESCが停止する値 |
| `throttle_max_us` / `throttle_min_us` | 全開 / 全後退 |

手順は [calibration.md](calibration.md) を参照。

---

## ドライブトレイン定数

`arduino_bridge` は RPM パルスから走行距離を計算する。

```
モータ回転 = パルス数 / pulses_per_motor_rev
車輪回転   = モータ回転 / gear_ratio_total
距離       = 車輪回転 × π × tire_diameter_m
```

| パラメータ | 既定 | 根拠 |
|---|---|---|
| `tire_diameter_m` | 0.060 | ★**暫定値**。M シャーシ用。実車のタイヤを実測すること |
| `gear_ratio_total` | 8.27 | ★**TT-02 の値のまま**。M-05 のギヤ構成を数え直すこと |
| `pulses_per_motor_rev` | 2.0 | ★HOBBYWING の RPM センサ。モータの極対数で決まるので要実測 |

> ★ **この 2 つは M-05 への載せ替え後まだ実測できていない。**
> M-05 は内部減速比もスパー/ピニオンの標準構成も TT-02 と違い、
> ホイールも M(225mm)/L(239mm) の版がある。値がずれると
> 走行距離・車輪速・周回カウント・スリップ率が全部ずれる。
>
> 確認方法: 車輪を手で 10 回転させ、`/sensors/wheel_distance` の
> 積算とタイヤ外周の実測値を突き合わせて逆算する。

> **旧実装 (`legacy_42tokyo`) では `gear_ratio = 70/22 = 3.18` のみで、
> TT-02 の内部減速比 2.6 が抜けていた。**
> そのままだと走行距離が約2.6倍に出る。
> 上記の値も推定なので、[calibration.md](calibration.md) の
> 「車輪速較正」で必ず実測してください。
