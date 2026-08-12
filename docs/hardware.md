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
| メインカメラ | IMX219-120 Degree (魚眼CSI) | Jetson CSI-0 |
| **広域測距** | **北陽 UST-20LX-H01** | **Jetson に Ethernet 直結。無制限部門のみ** |
| 前方測距 | HC-SR04 | 5V |
| 後方測距 | HC-SR04 | 5V。LiDAR の死角 (後方90度) を埋める |
| 近接測距 | **VL53L1X × 6** | 前45度×2 / 真横90度×2 / 後45度×2 |
| 姿勢 | MPU-9250 | **Jetson の I2C に直結** |
| 車輪速 | RPMセンサ (Hobbywing等) | オープンドレイン出力 |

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
UST-20LX は 270度しか見えず後方90度が死角になるので、そこは後方の
ToF×2 + 超音波で埋める (脱出時の後退判定に必須)。
LiDAR を積まない構成でも ToF×6 + 超音波×2 + カメラだけで走れる
(`race.launch.py use_lidar:=false`)。

### MPU-9250 を Jetson 側に付けている理由

Arduino Nano (ATmega328P) は SRAM 2KB で、
VL53L1X 6個 + HC-SR04 2個 + RPM + サーボ制御ですでに手一杯。
IMU を 100Hz で読んでシリアルに載せると帯域も圧迫する。
Jetson の I2C に直結すれば `smbus2` でバースト読み出しでき、
姿勢推定 (Madgwick) も Jetson 側で完結する。

---

## 配線 — Arduino Nano V3.0

ファームウェア **v3.0** (`arduino/minicar_fw_2026/`) の割り当て:

```
                      ┌─────────────────┐
  ToF 左前45 XSHUT ───┤ D2              ├─── A4 (SDA) ──┬── VL53L1X x6 SDA
  ToF 右前45 XSHUT ───┤ D3              │               │  (全部並列)
  ToF 左90   XSHUT ───┤ D4              ├─── A5 (SCL) ──┴── VL53L1X x6 SCL
  ToF 右90   XSHUT ───┤ D5   Arduino    │
  ToF 左後45 XSHUT ───┤ D6    Nano V3   ├─── A0 ──── HC-SR04後 TRIG
  ToF 右後45 XSHUT ───┤ D9              │
                      │                 ├─── 5V  ──── HC-SR04 VCC
   HC-SR04前 TRIG ────┤ D7              ├─── 3.3V ──── VL53L1X VIN
   HC-SR04前 ECHO ────┤ D8  (PCINT0)    ├─── GND ──── 共通GND
   HC-SR04後 ECHO ────┤ D10 (PCINT2)    │
                      │                 │
   RPMセンサ ─────────┤ D11 (PCINT3)    ├─── USB ──── Jetson (/dev/ttyUSB0)
                      │                 │
  ステアリングサーボ ──┤ D12             │
         ESC信号 ─────┤ D13             │
                      └─────────────────┘
```

I2C アドレスは XSHUT の並び順に `0x30`(左前45) `0x31`(右前45) `0x32`(左90)
`0x33`(右90) `0x34`(左後45) `0x35`(右後45)。

### 注意点

- **VL53L1X は 6 個とも I2C に並列でぶら下げ、XSHUT で 1 本ずつ起こして
  アドレスを振る。** 全部 LOW で寝かせる → 1 本 HIGH → `0x30+i` に変更 →
  次、を順に繰り返す。既定アドレスは全個体 `0x29` なので、
  この順序を守らないと必ず衝突する。1 本欠けても残りは動く実装。
- **同型 ToF を 6 本並べるとクロストークする。** FW は 8ms のラウンドロビンで
  1 本ずつ測距しており (各約20Hz)、同時発光させていない。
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
| IMX219-120deg | CSI-0 (22pin FPC) | `sensor-id=0` |
| MPU-9250 | 40pin ヘッダ I2C Bus 1 (Pin3=SDA, Pin5=SCL) | アドレス 0x68 |
| Arduino Nano | USB-A | `/dev/ttyUSB0` |

```bash
# I2C の確認 (0x68 に MPU-9250 が見えること)
sudo i2cdetect -y -r 1
```

```bash
# カメラの確認
gst-launch-1.0 nvarguscamerasrc num-buffers=1 ! fakesink
```

---

## シリアルプロトコル (v3.0)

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
| 0x16 | `CH_VERSION` | FWバージョン (**0x0300**) |
| 0x17 | `CH_TOF_FL` | mm 左前45度 |
| 0x18 | `CH_TOF_FR` | mm 右前45度 |
| 0x19 | `CH_TOF_RL` | mm 左後45度 |
| 0x1A | `CH_TOF_RR` | mm 右後45度 |
| 0x1B | `CH_SONAR_REAR` | mm 後方超音波 |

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
| 9 | TOF_RL_OK (左後45度) |
| 10 | TOF_RR_OK (右後45度) |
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
| `pulses_per_motor_rev` | 2.0 | センサ仕様による |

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
