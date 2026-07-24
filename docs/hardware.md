# ハードウェア構成・配線・プロトコル

---

## 部品構成

| 役割 | 部品 | 備考 |
|---|---|---|
| メインCPU | Jetson Orin Nano Developer Kit | JetPack 6 (Ubuntu 22.04) / ROS 2 Humble |
| 低レベル制御 | Arduino Nano V3.0 (FTDI, ATmega328P) | 5Vロジック |
| シャーシ | タミヤ 1/10 TT-02 系 | ホイールベース 257mm |
| ESC | タミヤ TBLE系 等 | 前進/ブレーキ/後退対応のもの |
| ステアリングサーボ | 標準サーボ | 1100-1900µs |
| メインカメラ | IMX219-120 Degree (魚眼CSI) | Jetson CSI-0 |
| 前方測距 | HC-SR04 | 5V |
| 左右測距 | VL53L1X × 2 | 3.3Vモジュール (レベル変換付き基板) |
| 姿勢 | MPU-9250 | **Jetson の I2C に直結** |
| 車輪速 | RPMセンサ (Hobbywing等) | オープンドレイン出力 |

> **車両規定**: 全長470 × 全幅220 × 全高300 mm 以内に収めること。

### MPU-9250 を Jetson 側に付けている理由

Arduino Nano (ATmega328P) は SRAM 2KB で、
VL53L1X 2個 + HC-SR04 + RPM + サーボ制御ですでに手一杯。
IMU を 100Hz で読んでシリアルに載せると帯域も圧迫する。
Jetson の I2C に直結すれば `smbus2` でバースト読み出しでき、
姿勢推定 (Madgwick) も Jetson 側で完結する。

---

## 配線 — Arduino Nano V3.0

```
                    ┌─────────────────┐
       (予備) D2 ───┤                 ├─── A4 (SDA) ──┬── VL53L1X 左 SDA
                    │                 │               └── VL53L1X 右 SDA
  VL53L1X左 XSHUT ──┤ D4              ├─── A5 (SCL) ──┬── VL53L1X 左 SCL
  VL53L1X右 XSHUT ──┤ D5   Arduino    │               └── VL53L1X 右 SCL
                    │       Nano V3   │
   HC-SR04 TRIG ────┤ D7              ├─── 5V  ──── HC-SR04 VCC
   HC-SR04 ECHO ────┤ D8  (PCINT0)    ├─── 3.3V ──── VL53L1X VIN
                    │                 │
   RPMセンサ ───────┤ D11 (PCINT3)    ├─── GND ──── 共通GND
                    │                 │
  ステアリングサーボ ┤ D12             ├─── USB ──── Jetson (/dev/ttyUSB0)
         ESC信号 ───┤ D13             │
                    └─────────────────┘
```

### 注意点

- **VL53L1X は 2 個とも I2C にぶら下げ、XSHUT で個別起動してアドレスを変える。**
  起動時に両方 LOW → 左だけ HIGH → 0x30 に変更 → 右も HIGH → 0x31 に変更。
  この順序を守らないとアドレス衝突する。
- **HC-SR04 の ECHO は PCINT0 割り込みで計測する。**
  `pulseIn()` は最大30ms ブロックし、その間サーボ更新もシリアル受信も止まる。
- **RPM (D11=PB3) と ECHO (D8=PB0) は同じ PCINT0 割り込みベクタ。**
  ISR 内で `PINB` の前回値と比較してどちらが変化したか判別している。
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

## シリアルプロトコル (v2.1)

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
| 0x11 | `CH_TOF_LEFT` | mm (0xFFFF = 無効) |
| 0x12 | `CH_TOF_RIGHT` | mm |
| 0x13 | `CH_SONAR` | mm |
| 0x14 | `CH_RPM` | 直近50msのパルス数 |
| 0x15 | `CH_STATUS` | ビットフィールド (下記) |
| 0x16 | `CH_VERSION` | FWバージョン (0x0201) |

**STATUS ビット**

| bit | 意味 |
|---|---|
| 0 | ARMED |
| 1 | FAILSAFE (指令途絶) |
| 2 | TOF_L_OK |
| 3 | TOF_R_OK |
| 4 | SONAR_OK |
| 5 | RPM_OK |
| 6 | REVERSING (ESC逆転シーケンス中) |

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
| `tire_diameter_m` | 0.063 | TT-02 標準タイヤ |
| `gear_ratio_total` | 8.27 | 内部2.6 × スパー70/ピニオン22 |
| `pulses_per_motor_rev` | 2.0 | センサ仕様による |

> **旧実装 (`legacy_42tokyo`) では `gear_ratio = 70/22 = 3.18` のみで、
> TT-02 の内部減速比 2.6 が抜けていた。**
> そのままだと走行距離が約2.6倍に出る。
> 上記の値も推定なので、[calibration.md](calibration.md) の
> 「車輪速較正」で必ず実測してください。
