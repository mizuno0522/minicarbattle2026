/* =====================================================================
 * 自動運転ミニカーバトル2026 (トヨタ技術会) 無制限部門
 * Arduino Nano V3.0 (FTDI / ATmega328P) 低レベル制御ファームウェア
 *
 *  役割:
 *    - ステアリングサーボ / ESC の PWM 出力
 *    - VL53L1X x2 (左右) の距離計測
 *    - HC-SR04 x1 (前方) の距離計測 (ノンブロッキング)
 *    - RPM センサのパルスカウント
 *    - 指令途絶時のフェイルセーフ (自律停止)
 *    - ESC 逆転シーケンス (駐車チャレンジのバック用)
 *
 *  IMU (MPU-9250) は Jetson 側の I2C に直結するため本FWでは扱わない。
 *
 *  必要ライブラリ:
 *    - Servo            (Arduino 標準)
 *    - VL53L1X          (Pololu 版: ライブラリマネージャで "VL53L1X" Pololu)
 *
 *  配線:
 *    D2  : (予備)
 *    D4  : VL53L1X 左  XSHUT
 *    D5  : VL53L1X 右  XSHUT
 *    D7  : HC-SR04 TRIG
 *    D8  : HC-SR04 ECHO   (PB0 / PCINT0)
 *    D11 : RPM センサ入力 (PB3 / PCINT3, オープンドレイン想定)
 *    D12 : ステアリングサーボ 信号
 *    D13 : ESC 信号
 *    A4  : I2C SDA (VL53L1X x2)
 *    A5  : I2C SCL
 *
 *  ※ HC-SR04 の ECHO は 5V。Nano は 5V ロジックのため直結可。
 *  ※ VL53L1X は 3.3V モジュール。I2C レベル変換付きの基板を使うこと。
 * ===================================================================== */

#include <Wire.h>
#include <Servo.h>
#include <VL53L1X.h>

// ============================ 設定 ==================================

#define FW_VERSION            0x0201   // v2.1

// --- ピン定義 ---
static const uint8_t PIN_XSHUT_L   = 4;
static const uint8_t PIN_XSHUT_R   = 5;
static const uint8_t PIN_SONAR_TRG = 7;
static const uint8_t PIN_SONAR_ECH = 8;   // PB0 / PCINT0
static const uint8_t PIN_RPM       = 11;  // PB3 / PCINT3
static const uint8_t PIN_STEER     = 12;
static const uint8_t PIN_ESC       = 13;

// --- PWM リミット (安全のため FW 側でもクランプする) ---
static const uint16_t STEER_MIN_US      = 1100;
static const uint16_t STEER_CENTER_US   = 1500;
static const uint16_t STEER_MAX_US      = 1900;
static const uint16_t THROTTLE_MIN_US   = 1100;
static const uint16_t THROTTLE_NEUTRAL_US = 1500;
static const uint16_t THROTTLE_MAX_US   = 1900;

// 中立とみなす不感帯 (ESC のブレーキ/逆転判定に使用)
static const uint16_t THROTTLE_DEADBAND_US = 25;

// --- タイミング ---
static const uint16_t FAILSAFE_MS      = 300;  // 指令途絶でフェイルセーフ
static const uint16_t TOF_PERIOD_MS    = 20;   // 左右交互 → 各 40ms (25Hz)
static const uint16_t SONAR_PERIOD_MS  = 60;   // HC-SR04 は最短 60ms 周期
static const uint16_t RPM_PERIOD_MS    = 50;   // 20Hz
static const uint16_t STATUS_PERIOD_MS = 200;  // 5Hz

// ESC 逆転シーケンス: 前進→後退の切替時に中立を挟む時間
static const uint16_t REVERSE_NEUTRAL_MS = 120;

// HC-SR04 タイムアウト (往復) : 4m ≒ 23200us
static const uint32_t SONAR_TIMEOUT_US = 23200UL;

// ======================== 通信プロトコル ============================
//  フレーム: STX | CH | HIGH | LOW | CHK | ETX   (6 バイト固定)
//  CHK = STX ^ CH ^ HIGH ^ LOW
static const uint8_t STX = 0x02;
static const uint8_t ETX = 0x03;

// Jetson → Arduino
static const uint8_t CMD_STEER     = 0x01;  // PWM us
static const uint8_t CMD_THROTTLE  = 0x02;  // PWM us
static const uint8_t CMD_ARM       = 0x03;  // 0=disarm, 1=arm
static const uint8_t CMD_HEARTBEAT = 0x04;  // 任意カウンタ
static const uint8_t CMD_PING      = 0x05;  // → STATUS 即時返信

// Arduino → Jetson
static const uint8_t CH_TOF_LEFT   = 0x11;  // mm (0xFFFF = 無効)
static const uint8_t CH_TOF_RIGHT  = 0x12;  // mm
static const uint8_t CH_SONAR      = 0x13;  // mm
static const uint8_t CH_RPM        = 0x14;  // 直近周期のパルス数
static const uint8_t CH_STATUS     = 0x15;  // ビットフィールド
static const uint8_t CH_VERSION    = 0x16;  // FW バージョン

// STATUS ビット
static const uint16_t ST_ARMED     = 1 << 0;
static const uint16_t ST_FAILSAFE  = 1 << 1;
static const uint16_t ST_TOF_L_OK  = 1 << 2;
static const uint16_t ST_TOF_R_OK  = 1 << 3;
static const uint16_t ST_SONAR_OK  = 1 << 4;
static const uint16_t ST_RPM_OK    = 1 << 5;
static const uint16_t ST_REVERSING = 1 << 6;

// ============================ 状態 ==================================

Servo esc;
Servo steering;

VL53L1X tofL;
VL53L1X tofR;
bool tofL_ok = false;
bool tofR_ok = false;

// 受信ステートマシン
enum RxState { WAIT_STX, READ_CMD, READ_HIGH, READ_LOW, READ_CHK, WAIT_ETX };
static RxState rx_state = WAIT_STX;
static uint8_t rx_cmd, rx_high, rx_low, rx_chk;

// 指令値
static uint16_t cmd_steer_us    = STEER_CENTER_US;
static uint16_t cmd_throttle_us = THROTTLE_NEUTRAL_US;
static bool     armed           = false;
static uint32_t last_cmd_ms     = 0;
static bool     failsafe        = true;

// ESC 逆転シーケンサ
enum EscPhase { ESC_NORMAL, ESC_REV_NEUTRAL };
static EscPhase esc_phase = ESC_NORMAL;
static uint32_t esc_phase_start_ms = 0;
static bool     esc_last_forward = true;

// 実際に出力した PWM
static uint16_t out_steer_us    = STEER_CENTER_US;
static uint16_t out_throttle_us = THROTTLE_NEUTRAL_US;

// 超音波 (ISR で計測)
volatile uint32_t sonar_rise_us   = 0;
volatile uint32_t sonar_width_us  = 0;
volatile bool     sonar_ready     = false;
volatile bool     sonar_measuring = false;
static uint32_t   sonar_trig_ms   = 0;
static bool       sonar_ok        = false;

// RPM (ISR でカウント)
volatile uint32_t rpm_pulses = 0;
static uint32_t   rpm_last_total = 0;
static bool       rpm_ok = false;

// PCINT の前回状態 (PB0/PB3 を 1 つの ISR で判別するため)
volatile uint8_t  pinb_prev = 0;

// 診断
static uint32_t frame_errors    = 0;
static uint32_t checksum_errors = 0;

// タイマ
static uint32_t t_tof = 0, t_sonar = 0, t_rpm = 0, t_status = 0;
static uint8_t  tof_turn = 0;

// ========================= ユーティリティ ===========================

static inline uint16_t clampU16(uint16_t v, uint16_t lo, uint16_t hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static void sendFrame(uint8_t ch, uint16_t value) {
  uint8_t hi = (uint8_t)(value >> 8);
  uint8_t lo = (uint8_t)(value & 0xFF);
  uint8_t chk = STX ^ ch ^ hi ^ lo;
  uint8_t buf[6] = { STX, ch, hi, lo, chk, ETX };
  Serial.write(buf, 6);
}

// ==================== PCINT0 (PB0=D8 ECHO, PB3=D11 RPM) ==============

ISR(PCINT0_vect) {
  uint8_t now_b = PINB;
  uint8_t changed = now_b ^ pinb_prev;
  pinb_prev = now_b;

  // --- HC-SR04 ECHO (PB0) ---
  if (changed & (1 << PB0)) {
    if (now_b & (1 << PB0)) {
      sonar_rise_us = micros();
      sonar_measuring = true;
    } else if (sonar_measuring) {
      sonar_width_us = micros() - sonar_rise_us;
      sonar_measuring = false;
      sonar_ready = true;
    }
  }

  // --- RPM (PB3) 立ち上がりのみカウント ---
  if ((changed & (1 << PB3)) && (now_b & (1 << PB3))) {
    rpm_pulses++;
  }
}

// ========================= センサ初期化 =============================

static void initToF() {
  Wire.begin();
  Wire.setClock(400000);

  pinMode(PIN_XSHUT_L, OUTPUT);
  pinMode(PIN_XSHUT_R, OUTPUT);
  digitalWrite(PIN_XSHUT_L, LOW);
  digitalWrite(PIN_XSHUT_R, LOW);
  delay(20);

  // --- 左センサを起動してアドレス 0x30 に変更 ---
  digitalWrite(PIN_XSHUT_L, HIGH);
  delay(20);
  tofL.setTimeout(100);
  if (tofL.init()) {
    tofL.setAddress(0x30);
    // Short モード: 最大約 1.3m, 外光に強い。狭い道の壁検出に最適。
    tofL.setDistanceMode(VL53L1X::Short);
    tofL.setMeasurementTimingBudget(20000);  // 20ms
    tofL.startContinuous(20);
    tofL_ok = true;
  }

  // --- 右センサを起動 (アドレスはデフォルト 0x29 のまま 0x31 へ) ---
  digitalWrite(PIN_XSHUT_R, HIGH);
  delay(20);
  tofR.setTimeout(100);
  if (tofR.init()) {
    tofR.setAddress(0x31);
    tofR.setDistanceMode(VL53L1X::Short);
    tofR.setMeasurementTimingBudget(20000);
    tofR.startContinuous(20);
    tofR_ok = true;
  }
}

static void initSonar() {
  pinMode(PIN_SONAR_TRG, OUTPUT);
  digitalWrite(PIN_SONAR_TRG, LOW);
  pinMode(PIN_SONAR_ECH, INPUT);
}

static void initRpm() {
  pinMode(PIN_RPM, INPUT_PULLUP);
}

// ======================= アクチュエータ出力 =========================

// 指令スロットルを ESC 逆転シーケンスを考慮して実出力へ変換する。
// ホビー ESC は前進中にいきなり逆転パルスを与えるとブレーキとして解釈するため、
// 一度中立を挟んでから後退指令を出す必要がある (駐車チャレンジのバックで必須)。
static uint16_t sequenceThrottle(uint16_t desired_us, uint32_t now) {
  bool desired_forward = (desired_us > THROTTLE_NEUTRAL_US + THROTTLE_DEADBAND_US);
  bool desired_reverse = (desired_us < THROTTLE_NEUTRAL_US - THROTTLE_DEADBAND_US);

  switch (esc_phase) {
    case ESC_NORMAL:
      if (desired_reverse && esc_last_forward) {
        // 前進 → 後退 の切替: 中立を挟む
        esc_phase = ESC_REV_NEUTRAL;
        esc_phase_start_ms = now;
        return THROTTLE_NEUTRAL_US;
      }
      if (desired_forward) esc_last_forward = true;
      if (desired_reverse) esc_last_forward = false;
      return desired_us;

    case ESC_REV_NEUTRAL:
      if (!desired_reverse) {
        // 後退要求が取り下げられた
        esc_phase = ESC_NORMAL;
        return desired_us;
      }
      if (now - esc_phase_start_ms >= REVERSE_NEUTRAL_MS) {
        esc_phase = ESC_NORMAL;
        esc_last_forward = false;
        return desired_us;
      }
      return THROTTLE_NEUTRAL_US;
  }
  return THROTTLE_NEUTRAL_US;
}

static void applyOutputs(uint32_t now) {
  if (failsafe || !armed) {
    // フェイルセーフ / 非アーム時は必ず中立 (レギュレーション: 自律停止)
    out_throttle_us = THROTTLE_NEUTRAL_US;
    out_steer_us    = STEER_CENTER_US;
    esc_phase = ESC_NORMAL;
    esc_last_forward = true;
  } else {
    out_steer_us    = clampU16(cmd_steer_us, STEER_MIN_US, STEER_MAX_US);
    uint16_t th     = clampU16(cmd_throttle_us, THROTTLE_MIN_US, THROTTLE_MAX_US);
    out_throttle_us = sequenceThrottle(th, now);
  }

  steering.writeMicroseconds(out_steer_us);
  esc.writeMicroseconds(out_throttle_us);
}

// ========================= 受信処理 =================================

static void handleCommand(uint8_t cmd, uint16_t value, uint32_t now) {
  switch (cmd) {
    case CMD_STEER:
      cmd_steer_us = value;
      last_cmd_ms = now;
      break;
    case CMD_THROTTLE:
      cmd_throttle_us = value;
      last_cmd_ms = now;
      break;
    case CMD_ARM:
      armed = (value != 0);
      if (!armed) cmd_throttle_us = THROTTLE_NEUTRAL_US;
      last_cmd_ms = now;
      break;
    case CMD_HEARTBEAT:
      last_cmd_ms = now;
      break;
    case CMD_PING:
      sendFrame(CH_VERSION, FW_VERSION);
      break;
    default:
      break;
  }
}

static void pollSerial(uint32_t now) {
  while (Serial.available()) {
    uint8_t b = (uint8_t)Serial.read();

    switch (rx_state) {
      case WAIT_STX:
        if (b == STX) rx_state = READ_CMD;
        else frame_errors++;
        break;
      case READ_CMD:  rx_cmd  = b; rx_state = READ_HIGH; break;
      case READ_HIGH: rx_high = b; rx_state = READ_LOW;  break;
      case READ_LOW:  rx_low  = b; rx_state = READ_CHK;  break;
      case READ_CHK:  rx_chk  = b; rx_state = WAIT_ETX;  break;
      case WAIT_ETX:
        if (b == ETX) {
          uint8_t calc = STX ^ rx_cmd ^ rx_high ^ rx_low;
          if (calc == rx_chk) {
            handleCommand(rx_cmd, ((uint16_t)rx_high << 8) | rx_low, now);
          } else {
            checksum_errors++;
          }
        } else {
          frame_errors++;
        }
        rx_state = WAIT_STX;
        break;
    }
  }
}

// ========================= センサ更新 ===============================

static void updateToF(uint32_t now) {
  if (now - t_tof < TOF_PERIOD_MS) return;
  t_tof = now;

  if (tof_turn == 0) {
    uint16_t mm = 0xFFFF;
    if (tofL_ok && tofL.dataReady()) {
      mm = tofL.read(false);
      if (tofL.timeoutOccurred() || tofL.ranging_data.range_status != VL53L1X::RangeValid) {
        mm = 0xFFFF;
      }
    }
    sendFrame(CH_TOF_LEFT, mm);
  } else {
    uint16_t mm = 0xFFFF;
    if (tofR_ok && tofR.dataReady()) {
      mm = tofR.read(false);
      if (tofR.timeoutOccurred() || tofR.ranging_data.range_status != VL53L1X::RangeValid) {
        mm = 0xFFFF;
      }
    }
    sendFrame(CH_TOF_RIGHT, mm);
  }
  tof_turn ^= 1;
}

static void updateSonar(uint32_t now) {
  // 計測完了フレームの送出
  if (sonar_ready) {
    noInterrupts();
    uint32_t w = sonar_width_us;
    sonar_ready = false;
    interrupts();

    uint16_t mm = 0xFFFF;
    if (w > 0 && w < SONAR_TIMEOUT_US) {
      // 距離[mm] = 往復時間[us] * 音速(0.343 mm/us) / 2
      uint32_t d = (w * 343UL) / 2000UL;
      if (d >= 20 && d <= 4000) mm = (uint16_t)d;
    }
    sonar_ok = (mm != 0xFFFF);
    sendFrame(CH_SONAR, mm);
  }

  // 次のトリガ
  if (now - sonar_trig_ms < SONAR_PERIOD_MS) return;
  sonar_trig_ms = now;

  // 前回の計測が返ってこなかった場合はタイムアウト扱い
  if (sonar_measuring) {
    noInterrupts();
    sonar_measuring = false;
    interrupts();
    sonar_ok = false;
    sendFrame(CH_SONAR, 0xFFFF);
  }

  digitalWrite(PIN_SONAR_TRG, LOW);
  delayMicroseconds(3);
  digitalWrite(PIN_SONAR_TRG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_SONAR_TRG, LOW);
}

static void updateRpm(uint32_t now) {
  if (now - t_rpm < RPM_PERIOD_MS) return;
  t_rpm = now;

  noInterrupts();
  uint32_t total = rpm_pulses;
  interrupts();

  uint32_t delta = total - rpm_last_total;
  rpm_last_total = total;

  rpm_ok = true;  // 停車中は 0 が正常値なので存在確認のみ
  sendFrame(CH_RPM, (uint16_t)(delta & 0xFFFF));
}

static void updateStatus(uint32_t now) {
  if (now - t_status < STATUS_PERIOD_MS) return;
  t_status = now;

  uint16_t st = 0;
  if (armed)                     st |= ST_ARMED;
  if (failsafe)                  st |= ST_FAILSAFE;
  if (tofL_ok)                   st |= ST_TOF_L_OK;
  if (tofR_ok)                   st |= ST_TOF_R_OK;
  if (sonar_ok)                  st |= ST_SONAR_OK;
  if (rpm_ok)                    st |= ST_RPM_OK;
  if (esc_phase == ESC_REV_NEUTRAL) st |= ST_REVERSING;

  sendFrame(CH_STATUS, st);
}

// ============================ setup =================================

void setup() {
  Serial.begin(115200);

  steering.attach(PIN_STEER);
  esc.attach(PIN_ESC);
  steering.writeMicroseconds(STEER_CENTER_US);
  esc.writeMicroseconds(THROTTLE_NEUTRAL_US);

  initSonar();
  initRpm();
  initToF();

  // PCINT0 グループ (PB0=D8 ECHO, PB3=D11 RPM) を有効化
  pinb_prev = PINB;
  PCICR  |= (1 << PCIE0);
  PCMSK0 |= (1 << PCINT0) | (1 << PCINT3);

  last_cmd_ms = millis();

  // ESC のアーミング待ち (中立パルスを 2 秒送出)
  delay(2000);

  sendFrame(CH_VERSION, FW_VERSION);
}

// ============================= loop =================================

void loop() {
  uint32_t now = millis();

  pollSerial(now);

  // フェイルセーフ判定: 指令が途絶したら必ず中立へ落とす
  failsafe = (now - last_cmd_ms > FAILSAFE_MS);

  applyOutputs(now);

  updateToF(now);
  updateSonar(now);
  updateRpm(now);
  updateStatus(now);
}
