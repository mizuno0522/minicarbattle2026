/* =====================================================================
 * 自動運転ミニカーバトル2026 (トヨタ技術会) 無制限部門
 * Arduino Nano V3.0 (FTDI / ATmega328P) 低レベル制御ファームウェア
 *
 *  役割:
 *    - ステアリングサーボ / ESC の PWM 出力
 *    - VL53L0X x4 の距離計測 (すべて前方側)
 *        左前45度 / 右前45度 / 左90度 / 右90度
 *    - HC-SR04 x2 (前方 / 後方) の距離計測 (ノンブロッキング・交互発振)
 *    - 後輪の白い帯 (1 周 6 本) を数える赤外線センサのパルスカウント
 *    - 指令途絶時のフェイルセーフ (自律停止)
 *    - ESC 逆転シーケンス (駐車チャレンジのバック用)
 *
 *  IMU (MPU-9250) とカメラ (IMX219 魚眼) と LiDAR (RPLIDAR A1M8) は Jetson に
 *  直結するため本FWでは扱わない。Arduino が持つのは測距 (ToF/超音波) と RPM だけ。
 *
 *  v3.1 で後方45度 ToF x2 を廃止した。後方を見るのは超音波 1 本だけになる
 *  (前方マウントの LiDAR も後ろ 90 度が死角なので、後退時の唯一の目)。
 *
 *  v3.3 で ToF を VL53L0X に統一した (2026-09-30)。実機に載っているのが
 *  VL53L0X だったため (ID レジスタ 0xC0=0xEE / 0xC1=0xAA)。v3.1 までの VL53L1X
 *  前提では 4 本とも初期化に失敗していた。L0X の最大測距は真横 (既定設定) で
 *  約 1.2m、45 度 (LONG_RANGE 設定) で約 2m。
 *  また I2C にタイムアウトを入れた。無い版はセンサ無電源・断線で setup が
 *  永久に止まり、VERSION すら送らなくなる (実際に踏んだ)。
 *
 *  v3.4 で ESC への出力を中立中心に鏡映した (2026-10-01)。実機の ESC
 *  (タミヤ TBLE-04SR) はパルス幅が短い側が前進で、1600us を出すと後退した
 *  (目視で確認)。ESC のハイポイント設定で向きを合わせる手もあるが、LED が
 *  マウントの陰で見えないため FW 側で合わせる。プロトコル上の意味
 *  (1500us より長い = 前進) は変えていないので Jetson 側は変更不要。
 *
 *  v3.8: 後輪センサ (白い帯) 用 (2026-12-28)。2 ms より短い点滅を数えない (帯の境目で止まったときの振動)。
 *  CMD_BRAKE_ONLY: 負のスロットルを後退へ移らせず、ブレーキだけにする (Jetson がアクセルを切るときに使う)。
 *  v3.7: 舵の中立と左右の端を Jetson から設定し EEPROM に保存する (2026-10-28)。ステアリングの機械を
 *  いじったら中立が 1790us になり、定数の中立 1500us は右の突き当たり (1490us でサーボが鳴る) になった。
 *  v3.6 までは起動時とフェイルセーフで必ず 1500us を出していたので、通信が切れると右いっぱいに押し付けていた。
 *  また 1100〜1900us の固定クランプで、左が中立から 110us しか切れなかった。
 *  起動時・フェイルセーフ・非アームは保存した中立を出す。設定できる範囲は STEER_HARD_*。
 *  v3.6: 回転センサなしの構成で、走行中のブレーキが 0.1 秒で後退の駆動に変わっていたのを直した (2026-10-11)。
 *  v3.5 で後退シーケンスを「ブレーキ → 中立 → 後退」に直した (2026-10-01)。
 *  TBLE-04SR は前進のあとの最初の後退指令をブレーキとして扱い、中立へ戻して
 *  からもう一度出さないと後退しない。v3.4 までの「中立を 120ms 挟むだけ」
 *  では、前進後に中立を 1 秒置いても後退に入らなかった (実測)。
 *
 *  必要ライブラリ:
 *    - Servo            (Arduino 標準)
 *    - VL53L0X          (Pololu 版: ライブラリマネージャで "VL53L0X" Pololu)
 *
 *  配線:
 *    D2  : VL53L0X 左前45度 XSHUT   (I2C 0x30)
 *    D3  : VL53L0X 右前45度 XSHUT   (I2C 0x31)
 *    D4  : VL53L0X 左90度   XSHUT   (I2C 0x32)
 *    D5  : VL53L0X 右90度   XSHUT   (I2C 0x33)
 *    D6  : 空き (旧: 左後45度 XSHUT)
 *    D9  : 空き (旧: 右後45度 XSHUT)
 *    D7  : HC-SR04 前 TRIG
 *    D8  : HC-SR04 前 ECHO  (PB0 / PCINT0)
 *    A0  : HC-SR04 後 TRIG  (デジタル出力として使用)
 *    D10 : HC-SR04 後 ECHO  (PB2 / PCINT2)
 *    D11 : 後輪センサ入力   (PB3 / PCINT3)
 *          Grove の赤外線センサ (デジタル出力) の SIG。後輪の白い帯 6 本を数える。
 *          INPUT_PULLUP で受ける。立ち上がりだけを数えるので、帯 1 本 = 1 カウント。
 *          (2026-10-10 までは HOBBYWING のブラシレス用 RPM センサ)
 *    D12 : ステアリングサーボ 信号
 *    D13 : ESC 信号
 *    A4  : I2C SDA (VL53L0X x4)
 *    A5  : I2C SCL
 *
 *  ※ HC-SR04 の ECHO は 5V。Nano は 5V ロジックのため直結可。
 *  ※ VL53L0X は 3.3V モジュール。I2C レベル変換付きの基板を使うこと。
 *  ※ 4 本とも既定アドレス 0x29 で起動するので、XSHUT が配線されていないと
 *     アドレスを振り分けられない (XSHUT=LOW でも 0x29 が応答する = 未配線)。
 *  ※ 超音波 2 個は同時に鳴らすと互いの反射を拾う (クロストーク) ので、
 *     前→後→前… と交互にトリガする。
 * ===================================================================== */

#include <Wire.h>
#include <Servo.h>
#include <VL53L0X.h>
#include <EEPROM.h>

// ============================ 設定 ==================================

#define FW_VERSION            0x0380   // v3.8 (後輪センサの短い点滅を除く・ブレーキだけの指令)

// --- ピン定義 ---
// ToF の XSHUT。配列の並びは TOF_* の index と一致させること。
// D6 / D9 は v3.0 で後方45度 ToF に使っていたが v3.1 で空きピンになった。
static const uint8_t PIN_XSHUT[4]  = { 2, 3, 4, 5 };
static const uint8_t PIN_SONAR_TRG = 7;
static const uint8_t PIN_SONAR_ECH = 8;   // PB0 / PCINT0
static const uint8_t PIN_SONAR_R_TRG = A0;
static const uint8_t PIN_SONAR_R_ECH = 10;  // PB2 / PCINT2
static const uint8_t PIN_RPM       = 11;  // PB3 / PCINT3
static const uint8_t PIN_STEER     = 12;
static const uint8_t PIN_ESC       = 13;

// --- PWM リミット (安全のため FW 側でもクランプする) ---
// 舵は Jetson から設定した値 (EEPROM) を使う。下の DEFAULT は EEPROM が空・壊れているときだけ。
// HARD は設定として受け付ける範囲 (サーボに出してよいパルス幅の外枠)。
static const uint16_t STEER_HARD_MIN_US     = 1000;
static const uint16_t STEER_HARD_MAX_US     = 2200;
static const uint16_t STEER_DEFAULT_MIN_US    = 1100;
static const uint16_t STEER_DEFAULT_CENTER_US = 1500;
static const uint16_t STEER_DEFAULT_MAX_US    = 1900;
static const uint16_t THROTTLE_MIN_US   = 1100;
static const uint16_t THROTTLE_NEUTRAL_US = 1500;
static const uint16_t THROTTLE_MAX_US   = 1900;

// ESC がパルス幅の短い側を前進として扱う場合 true。最終出力だけを中立中心に
// 鏡映するので、逆転シーケンスやフェイルセーフの判定は指令値のまま行う。
// ★ ESC のハイポイント設定をやり直して向きが変わったら false に戻すこと。
static const bool THROTTLE_REVERSED = true;

// 中立とみなす不感帯 (ESC のブレーキ/逆転判定に使用)
static const uint16_t THROTTLE_DEADBAND_US = 25;

// --- タイミング ---
static const uint16_t FAILSAFE_MS      = 300;  // 指令途絶でフェイルセーフ
static const uint16_t TOF_PERIOD_MS    = 10;   // 4本を順に → 各 40ms (25Hz)。
                                               // startContinuous(40) と同じ周期
                                               // にして取りこぼしを最小にする。
static const uint16_t SONAR_PERIOD_MS  = 40;   // 前後交互 → 各 80ms (HC-SR04 は
                                               // 自身の再トリガに 60ms 必要)
static const uint16_t TOF_STALE_MS     = 200;  // この時間送れなければ無効値を送る
static const uint16_t RPM_PERIOD_MS    = 50;   // 20Hz
static const uint16_t STATUS_PERIOD_MS = 200;  // 5Hz

// ESC 逆転シーケンス (前進 → 後退): 後退指令 (= ブレーキ) → 中立 → 後退指令。
// 実測 (TBLE-04SR, 空転): ブレーキ 40ms + 中立 60ms でも後退に入ったので、
// それぞれ 100ms にして余裕を取る。
// ブレーキは車輪が止まるまで (RPM パルスが REVERSE_STOPPED_MS 途絶えるまで)
// 続ける。走行中の負のスロットルは減速の指令でもあるので、止まる前に
// 後退へ切り替えない。RPM が取れない・止まらない場合は MAX で先へ進む。
static const uint16_t REVERSE_BRAKE_MIN_MS = 100;
// 回転センサのパルスを一度も見ていない (センサなし) ときは「止まった」が分からない。v3.5 までは常に止まった扱いで、
// 走行中のブレーキが 0.1 秒で打ち切られ 中立 → 後退の駆動 (出力 50%) に変わっていた (2026-10-11、-0.60 で 1.4〜1.8 m/s²)。
// センサなしではこの時間はブレーキのまま保つ (今日の走行のブレーキ区間は最長 0.82 秒)。
static const uint16_t REVERSE_BRAKE_NO_RPM_MS = 1200;
static const uint16_t REVERSE_BRAKE_MAX_MS = 2000;
static const uint16_t REVERSE_STOPPED_MS   = 150;
static const uint16_t REVERSE_NEUTRAL_MS   = 100;
// これより短い点滅は数えない (仮の値)。3 m/s で白・黒が約 5 ms ずつなので、その半分より短くする
static const uint16_t RPM_DEBOUNCE_US      = 2000;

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
static const uint8_t CMD_PING      = 0x05;  // → VERSION と舵の設定を返信
static const uint8_t CMD_STEER_CENTER = 0x06;  // 舵の中立 us (EEPROM に保存)
static const uint8_t CMD_STEER_MIN    = 0x07;  // 舵の短い側の端 us (EEPROM に保存)
static const uint8_t CMD_BRAKE_ONLY   = 0x09;  // v3.8: 1 = 負のスロットルを後退へ移らせない
static const uint8_t CMD_STEER_MAX    = 0x08;  // 舵の長い側の端 us (EEPROM に保存)

// Arduino → Jetson
static const uint8_t CH_TOF_LEFT   = 0x11;  // mm (0xFFFF = 無効)
static const uint8_t CH_TOF_RIGHT  = 0x12;  // mm
static const uint8_t CH_SONAR      = 0x13;  // mm
static const uint8_t CH_RPM        = 0x14;  // 直近周期のパルス数
static const uint8_t CH_STATUS     = 0x15;  // ビットフィールド
static const uint8_t CH_VERSION    = 0x16;  // FW バージョン
static const uint8_t CH_TOF_FL     = 0x17;  // mm 左前45度
static const uint8_t CH_TOF_FR     = 0x18;  // mm 右前45度
// 0x19 / 0x1A は後方45度 ToF に使っていた。v3.1 で廃止 (欠番。再利用しないこと)
static const uint8_t CH_SONAR_REAR = 0x1B;  // mm 後方超音波
static const uint8_t CH_STEER_CENTER = 0x1C;  // us 舵の中立 (設定したとき・PING で返す)
static const uint8_t CH_STEER_MIN    = 0x1D;  // us
static const uint8_t CH_STEER_MAX    = 0x1E;  // us

// STATUS ビット
static const uint16_t ST_ARMED     = 1 << 0;
static const uint16_t ST_FAILSAFE  = 1 << 1;
static const uint16_t ST_TOF_L_OK  = 1 << 2;
static const uint16_t ST_TOF_R_OK  = 1 << 3;
static const uint16_t ST_SONAR_OK  = 1 << 4;
static const uint16_t ST_RPM_OK    = 1 << 5;
static const uint16_t ST_REVERSING = 1 << 6;
static const uint16_t ST_TOF_FL_OK = 1 << 7;
static const uint16_t ST_TOF_FR_OK = 1 << 8;
// bit9 / bit10 は後方45度 ToF 用。v3.1 で欠番 (Jetson 側と番号を揃えるため詰めない)
static const uint16_t ST_SONAR_R_OK = 1 << 11;

// ============================ 状態 ==================================

Servo esc;
Servo steering;

// ToF の並び (PIN_XSHUT / TOF_CH と対応させる)
enum { TOF_FL = 0, TOF_FR, TOF_L, TOF_R, TOF_N };
// 添字 TOF_N は XSHUT が効かない個体 (後述の「はぐれ」) を一時的に置く枠
VL53L0X tof[TOF_N + 1];
bool    tof_ok[TOF_N] = { false, false, false, false };
// 初期化できた個体か (添字 TOF_N ははぐれ個体の枠)
bool    tof_found[TOF_N + 1] = { false, false, false, false, false };
static const uint8_t TOF_ADDR_STRAY = 0x3F;   // はぐれ個体の退避先
static const uint8_t TOF_CH[TOF_N] = {
  CH_TOF_FL, CH_TOF_FR, CH_TOF_LEFT, CH_TOF_RIGHT
};
// 45 度センサは経路が長いので LONG_RANGE 設定 (感度を上げて約 2m)、
// 真横は既定設定 (約 1.2m だが外光に強い)。狭い道の壁は真横で見るので既定が適する。
static const bool TOF_LONG[TOF_N] = { true, true, false, false };

// 受信ステートマシン
enum RxState { WAIT_STX, READ_CMD, READ_HIGH, READ_LOW, READ_CHK, WAIT_ETX };
static RxState rx_state = WAIT_STX;
static uint8_t rx_cmd, rx_high, rx_low, rx_chk;

// 舵の設定 (setup で EEPROM から読む)
static uint16_t steer_center_us = STEER_DEFAULT_CENTER_US;
static uint16_t steer_min_us    = STEER_DEFAULT_MIN_US;
static uint16_t steer_max_us    = STEER_DEFAULT_MAX_US;
// EEPROM: [0..1] 印 0x37A5 / [2..3] 中立 / [4..5] 短い側の端 / [6..7] 長い側の端
static const int      EE_ADDR_MAGIC  = 0;
static const uint16_t EE_MAGIC       = 0x37A5;
static const int      EE_ADDR_CENTER = 2;
static const int      EE_ADDR_MIN    = 4;
static const int      EE_ADDR_MAX    = 6;

// 指令値
static uint16_t cmd_steer_us    = STEER_DEFAULT_CENTER_US;
static uint16_t cmd_throttle_us = THROTTLE_NEUTRAL_US;
static bool     armed           = false;
static uint32_t last_cmd_ms     = 0;
static bool     failsafe        = true;

// ESC 逆転シーケンサ
enum EscPhase { ESC_NORMAL, ESC_REV_BRAKE, ESC_REV_NEUTRAL };
static EscPhase esc_phase = ESC_NORMAL;
static uint32_t esc_phase_start_ms = 0;
static bool     esc_last_forward = true;

// 実際に出力した PWM
static uint16_t out_steer_us    = STEER_DEFAULT_CENTER_US;
static uint16_t out_throttle_us = THROTTLE_NEUTRAL_US;

// 超音波 (ISR で計測)。前後 2 個。index 0=前, 1=後。
volatile uint32_t sonar_rise_us[2]   = { 0, 0 };
volatile uint32_t sonar_width_us[2]  = { 0, 0 };
volatile bool     sonar_ready[2]     = { false, false };
volatile bool     sonar_measuring[2] = { false, false };
static uint32_t   sonar_trig_ms   = 0;
static uint8_t    sonar_turn      = 0;      // 次に鳴らす方 (0=前, 1=後)
static bool       sonar_ok        = false;  // 前方
static bool       sonar_r_ok      = false;  // 後方

// RPM (ISR でカウント)
volatile uint32_t rpm_pulses = 0;
static uint32_t   rpm_last_total = 0;
static uint32_t   rpm_last_pulse_ms = 0;   // 最後にパルスを数えた時刻 (停止判定用)
volatile uint32_t rpm_edge_us = 0;         // 直前に向きが変わった時刻
volatile bool     rpm_level = false;       // 点滅を除いたあとの明るさ
static bool       brake_only = false;      // 負のスロットルを後退へ移らせない
static bool       rpm_seen = false;        // 起動してからパルスを見たか (センサの有無)
static bool       rpm_ok = false;

// PCINT の前回状態 (PB0/PB3 を 1 つの ISR で判別するため)
volatile uint8_t  pinb_prev = 0;

// 診断
static uint32_t frame_errors    = 0;
static uint32_t checksum_errors = 0;

// タイマ
static uint32_t t_tof = 0, t_sonar = 0, t_rpm = 0, t_status = 0;
static uint8_t  tof_turn = 0;   // 0..TOF_N-1 を順に読む
static uint32_t t_tof_sent[TOF_N] = { 0, 0, 0, 0 };  // 最後にフレームを送った時刻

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

// ============ PCINT0 (PB0=D8 前ECHO, PB2=D10 後ECHO, PB3=D11 RPM) =====

// 続いた明るさを受け入れる。暗 → 明 に変わったら 1 本 (割り込みの中か、割り込みを止めて呼ぶ)
static inline void acceptRpmLevel(bool level, uint32_t lasted_us) {
  if (lasted_us >= RPM_DEBOUNCE_US && level != rpm_level) {
    rpm_level = level;
    if (level) rpm_pulses++;
  }
}

ISR(PCINT0_vect) {
  uint8_t now_b = PINB;
  uint8_t changed = now_b ^ pinb_prev;
  pinb_prev = now_b;

  // --- HC-SR04 前 ECHO (PB0) ---
  if (changed & (1 << PB0)) {
    if (now_b & (1 << PB0)) {
      sonar_rise_us[0] = micros();
      sonar_measuring[0] = true;
    } else if (sonar_measuring[0]) {
      sonar_width_us[0] = micros() - sonar_rise_us[0];
      sonar_measuring[0] = false;
      sonar_ready[0] = true;
    }
  }

  // --- HC-SR04 後 ECHO (PB2) ---
  if (changed & (1 << PB2)) {
    if (now_b & (1 << PB2)) {
      sonar_rise_us[1] = micros();
      sonar_measuring[1] = true;
    } else if (sonar_measuring[1]) {
      sonar_width_us[1] = micros() - sonar_rise_us[1];
      sonar_measuring[1] = false;
      sonar_ready[1] = true;
    }
  }

  // --- 後輪センサ (PB3) ---
  // 明るさが変わったとき、直前の明るさが RPM_DEBOUNCE_US 以上続いていたものだけを本物とみなす
  if (changed & (1 << PB3)) {
    uint32_t t = micros();
    acceptRpmLevel(!(now_b & (1 << PB3)), t - rpm_edge_us);
    rpm_edge_us = t;
  }
}

// ========================= センサ初期化 =============================

static bool isVL53L0X();
static bool present29();

// 0x29 にいる個体を初期化して addr へ移し、枠 k に入れる。測距はまだ始めない。
// VL53L0X の ID でなければ (配線違い・別のデバイス) 触らずに失敗とする。
static bool tofInitAt(uint8_t k, uint8_t addr) {
  if (!isVL53L0X()) return false;
  tof[k].setTimeout(100);
  if (!tof[k].init()) return false;
  tof[k].setAddress(addr);
  return true;
}

// 枠 i の個体に位置 i の設定を入れて連続測距を始める。
// 4 本を 10ms 間隔で順に読むので、1 本あたりの更新は 40ms。
// タイミングバジェットはそれより短くしておく。
static void tofStart(uint8_t i) {
  tof_ok[i] = tof_found[i];
  if (!tof_ok[i]) return;
  if (TOF_LONG[i]) {
    // Pololu の LONG_RANGE 例と同じ設定 (感度を上げて約 2m まで)
    tof[i].setSignalRateLimit(0.1);
    tof[i].setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange, 18);
    tof[i].setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange, 14);
  }
  tof[i].setMeasurementTimingBudget(33000);
  tof[i].startContinuous(40);
}

static void initToF() {
  Wire.begin();
  Wire.setClock(400000);
  // I2C が無反応 (センサ無電源・断線・SDA 張り付き) でも setup で固まらないように。
  // 既定はタイムアウト無しで、初期化の途中で永久に止まって VERSION すら送らなくなる。
  // 25ms で諦めてバスをリセットし、そのセンサは tof_ok=false として続行する。
  Wire.setWireTimeout(25000, true);

  // 全部を XSHUT=LOW で寝かせてから 1 本ずつ起こし、既定アドレス 0x29 の
  // 競合を避けながら 0x30 以降へ振り分ける。1 本でも欠けたら残りは動くので、
  // 失敗しても続行する (tof_ok で欠落を Jetson へ伝える)。
  for (uint8_t i = 0; i < TOF_N; i++) {
    pinMode(PIN_XSHUT[i], OUTPUT);
    digitalWrite(PIN_XSHUT[i], LOW);
  }
  delay(20);

  // 全部寝かせたのに 0x29 が応答する = XSHUT が効いていない「はぐれ」個体
  // (2026-09-30 実機: 左90度の XSHUT が効かなかった)。放っておくと次に起こした
  // 個体と同じ 0x29 に並び、アドレス変更が 2 台同時に効いて値が混ざる。
  // 先に退避アドレスへ移しておき、どの位置かは後で消去法で決める。
  bool stray = present29() && tofInitAt(TOF_N, TOF_ADDR_STRAY);

  uint8_t n_fail = 0, fail_i = 0;
  for (uint8_t i = 0; i < TOF_N; i++) {
    digitalWrite(PIN_XSHUT[i], HIGH);
    delay(20);
    tof_found[i] = present29() && tofInitAt(i, 0x30 + i);
    if (!tof_found[i]) { n_fail++; fail_i = i; }
  }
  // 起こしても現れなかった位置が 1 つだけなら、そこがはぐれ個体の位置。
  // 2 つ以上だと区別できない (はぐれが複数いると退避先で重なっている) ので使わない。
  if (stray && n_fail == 1) {
    tof[fail_i] = tof[TOF_N];
    tof_found[fail_i] = true;
  }
  for (uint8_t i = 0; i < TOF_N; i++) tofStart(i);
}

// 既定アドレス 0x29 にいるのが VL53L0X か。ID レジスタは 8 ビット番地の
// 0xC0=0xEE / 0xC1=0xAA。読むだけで書き込まない。
static uint8_t readReg8At29(uint8_t reg) {
  Wire.beginTransmission(0x29);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0;
  if (Wire.requestFrom((uint8_t)0x29, (uint8_t)1) != 1) return 0;
  return Wire.read();
}

static bool present29() {
  Wire.beginTransmission(0x29);
  return Wire.endTransmission() == 0;
}

static bool isVL53L0X() {
  return readReg8At29(0xC0) == 0xEE && readReg8At29(0xC1) == 0xAA;
}

static void initSonar() {
  pinMode(PIN_SONAR_TRG, OUTPUT);
  digitalWrite(PIN_SONAR_TRG, LOW);
  pinMode(PIN_SONAR_ECH, INPUT);
  pinMode(PIN_SONAR_R_TRG, OUTPUT);
  digitalWrite(PIN_SONAR_R_TRG, LOW);
  pinMode(PIN_SONAR_R_ECH, INPUT);
}

static void initRpm() {
  pinMode(PIN_RPM, INPUT_PULLUP);
}

// ======================= アクチュエータ出力 =========================

// 中立は端の内側に収める (3 つの値は別々のフレームで届くので、途中で前後が入れ替わることがある)
static uint16_t steerCenter() {
  return clampU16(steer_center_us, steer_min_us, steer_max_us);
}

static void loadSteerConfig() {
  uint16_t magic, c, lo, hi;
  EEPROM.get(EE_ADDR_MAGIC, magic);
  EEPROM.get(EE_ADDR_CENTER, c);
  EEPROM.get(EE_ADDR_MIN, lo);
  EEPROM.get(EE_ADDR_MAX, hi);
  if (magic == EE_MAGIC && lo >= STEER_HARD_MIN_US && hi <= STEER_HARD_MAX_US && lo <= c && c <= hi) {
    steer_center_us = c;
    steer_min_us = lo;
    steer_max_us = hi;
  }
}

// 指令スロットルを ESC 逆転シーケンスを考慮して実出力へ変換する。
// ホビー ESC は前進のあとの逆転パルスをブレーキとして解釈し、中立へ戻して
// からもう一度逆転パルスを与えて初めて後退する (駐車チャレンジのバックで必須)。
// そこで 逆転パルス (ブレーキ) → 中立 → 逆転パルス の順に出す。
static uint16_t sequenceThrottle(uint16_t desired_us, uint32_t now) {
  bool desired_forward = (desired_us > THROTTLE_NEUTRAL_US + THROTTLE_DEADBAND_US);
  bool desired_reverse = (desired_us < THROTTLE_NEUTRAL_US - THROTTLE_DEADBAND_US);

  switch (esc_phase) {
    case ESC_NORMAL:
      if (desired_reverse && esc_last_forward) {
        // 前進 → 後退 の切替: まず逆転パルスをブレーキとして通す
        esc_phase = ESC_REV_BRAKE;
        esc_phase_start_ms = now;
        return desired_us;
      }
      if (desired_forward) esc_last_forward = true;
      if (desired_reverse) esc_last_forward = false;
      return desired_us;

    case ESC_REV_BRAKE: {
      if (!desired_reverse) {
        // 後退要求が取り下げられた (減速だけして前進へ戻る場合など)
        esc_phase = ESC_NORMAL;
        return desired_us;
      }
      uint32_t elapsed = now - esc_phase_start_ms;
      bool stopped = rpm_seen ? (now - rpm_last_pulse_ms >= REVERSE_STOPPED_MS)
                              : (elapsed >= REVERSE_BRAKE_NO_RPM_MS);
      if (brake_only) return desired_us;     // ブレーキのまま保つ
      if ((elapsed >= REVERSE_BRAKE_MIN_MS && stopped) ||
          elapsed >= REVERSE_BRAKE_MAX_MS) {
        esc_phase = ESC_REV_NEUTRAL;
        esc_phase_start_ms = now;
        return THROTTLE_NEUTRAL_US;
      }
      return desired_us;
    }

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
    out_steer_us    = steerCenter();
    esc_phase = ESC_NORMAL;
    esc_last_forward = true;
    brake_only = false;
  } else {
    out_steer_us    = clampU16(cmd_steer_us, steer_min_us, steer_max_us);
    uint16_t th     = clampU16(cmd_throttle_us, THROTTLE_MIN_US, THROTTLE_MAX_US);
    out_throttle_us = sequenceThrottle(th, now);
  }

  steering.writeMicroseconds(out_steer_us);
  esc.writeMicroseconds(THROTTLE_REVERSED
                            ? (uint16_t)(2 * THROTTLE_NEUTRAL_US - out_throttle_us)
                            : out_throttle_us);
}

// ========================= 受信処理 =================================

static void sendSteerConfig() {
  sendFrame(CH_STEER_CENTER, steer_center_us);
  sendFrame(CH_STEER_MIN, steer_min_us);
  sendFrame(CH_STEER_MAX, steer_max_us);
}

// 設定の舵の値を受け付ける。範囲外は捨てて今の値を返す (Jetson 側で食い違いが分かる)。
// EEPROM.put は変わったバイトだけ書く (update) ので、毎回の起動で送られても書き込み回数は増えない。
static void setSteerValue(uint16_t *dst, int addr, uint16_t value) {
  if (value >= STEER_HARD_MIN_US && value <= STEER_HARD_MAX_US) {
    *dst = value;
    EEPROM.put(addr, value);
    EEPROM.put(EE_ADDR_MAGIC, EE_MAGIC);
  }
  sendSteerConfig();
}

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
      sendSteerConfig();
      break;
    // 舵の設定はフェイルセーフの計時 (last_cmd_ms) を更新しない
    case CMD_BRAKE_ONLY:
      brake_only = (value != 0);
      break;

    case CMD_STEER_CENTER: setSteerValue(&steer_center_us, EE_ADDR_CENTER, value); break;
    case CMD_STEER_MIN:    setSteerValue(&steer_min_us,    EE_ADDR_MIN,    value); break;
    case CMD_STEER_MAX:    setSteerValue(&steer_max_us,    EE_ADDR_MAX,    value); break;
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

// 新しい測定があれば *mm に入れて true (無効な測定は 0xFFFF)。無ければ false。
// readRangeContinuousMillimeters は測定完了まで待つ (ブロックする) ので使わず、
// 割り込み状態を見てから読む。
static bool readToF(uint8_t i, uint16_t *mm) {
  VL53L0X &t = tof[i];
  if ((t.readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) == 0) return false;
  // 範囲状態 (bit6:3) 11 = 有効。8190/8191 は「対象なし」の印
  uint8_t st = (t.readReg(VL53L0X::RESULT_RANGE_STATUS) >> 3) & 0x0F;
  uint16_t r = t.readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
  t.writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
  *mm = (st == 11 && r < 8190 && !t.timeoutOccurred()) ? r : 0xFFFF;
  return true;
}

static void updateToF(uint32_t now) {
  if (now - t_tof < TOF_PERIOD_MS) return;
  t_tof = now;

  uint8_t i = tof_turn;
  tof_turn = (uint8_t)((tof_turn + 1) % TOF_N);

  // ポーリング周期 (40ms) と測距周期 (40ms) はほぼ同じなので、位相のずれで
  // 「まだ新しい測定が無い」順番が時々出る。そこで無効値を送ると Jetson 側は
  // 「壁が見えない」と解釈してしまうので、その回は**何も送らず**次を待つ。
  // ただし黙り続けると値が古いまま残るため、TOF_STALE_MS 過ぎたら無効値を送る。
  if (tof_ok[i]) {
    uint16_t mm;
    if (!readToF(i, &mm)) {
      if (now - t_tof_sent[i] >= TOF_STALE_MS) {
        t_tof_sent[i] = now;
        sendFrame(TOF_CH[i], 0xFFFF);
      }
      return;
    }
    t_tof_sent[i] = now;
    sendFrame(TOF_CH[i], mm);
  } else {
    // 初期化に失敗した個体。存在しないことを Jetson に伝え続ける。
    sendFrame(TOF_CH[i], 0xFFFF);
  }
}

static void updateSonar(uint32_t now) {
  // 計測完了フレームの送出 (前後それぞれ)
  for (uint8_t i = 0; i < 2; i++) {
    if (!sonar_ready[i]) continue;
    noInterrupts();
    uint32_t w = sonar_width_us[i];
    sonar_ready[i] = false;
    interrupts();

    uint16_t mm = 0xFFFF;
    if (w > 0 && w < SONAR_TIMEOUT_US) {
      // 距離[mm] = 往復時間[us] * 音速(0.343 mm/us) / 2
      uint32_t d = (w * 343UL) / 2000UL;
      if (d >= 20 && d <= 4000) mm = (uint16_t)d;
    }
    if (i == 0) { sonar_ok   = (mm != 0xFFFF); sendFrame(CH_SONAR, mm); }
    else        { sonar_r_ok = (mm != 0xFFFF); sendFrame(CH_SONAR_REAR, mm); }
  }

  // 次のトリガ。前後を交互に鳴らす (同時に鳴らすと互いの反射を拾う)。
  if (now - sonar_trig_ms < SONAR_PERIOD_MS) return;
  sonar_trig_ms = now;

  uint8_t i = sonar_turn;
  sonar_turn ^= 1;

  // 前回の計測が返ってこなかった場合はタイムアウト扱い
  if (sonar_measuring[i]) {
    noInterrupts();
    sonar_measuring[i] = false;
    interrupts();
    if (i == 0) { sonar_ok = false;   sendFrame(CH_SONAR, 0xFFFF); }
    else        { sonar_r_ok = false; sendFrame(CH_SONAR_REAR, 0xFFFF); }
  }

  uint8_t trg = (i == 0) ? PIN_SONAR_TRG : PIN_SONAR_R_TRG;
  digitalWrite(trg, LOW);
  delayMicroseconds(3);
  digitalWrite(trg, HIGH);
  delayMicroseconds(10);
  digitalWrite(trg, LOW);
}

static void updateRpm(uint32_t now) {
  if (now - t_rpm < RPM_PERIOD_MS) return;
  t_rpm = now;

  noInterrupts();
  acceptRpmLevel(pinb_prev & (1 << PB3), micros() - rpm_edge_us);   // いま続いている明るさ (止まる直前の 1 本を遅らせない)
  uint32_t total = rpm_pulses;
  interrupts();

  uint32_t delta = total - rpm_last_total;
  rpm_last_total = total;
  if (delta > 0) { rpm_last_pulse_ms = now; rpm_seen = true; }

  rpm_ok = true;  // 停車中は 0 が正常値なので存在確認のみ
  sendFrame(CH_RPM, (uint16_t)(delta & 0xFFFF));
}

static void updateStatus(uint32_t now) {
  if (now - t_status < STATUS_PERIOD_MS) return;
  t_status = now;

  uint16_t st = 0;
  if (armed)                     st |= ST_ARMED;
  if (failsafe)                  st |= ST_FAILSAFE;
  if (tof_ok[TOF_L])             st |= ST_TOF_L_OK;
  if (tof_ok[TOF_R])             st |= ST_TOF_R_OK;
  if (tof_ok[TOF_FL])            st |= ST_TOF_FL_OK;
  if (tof_ok[TOF_FR])            st |= ST_TOF_FR_OK;
  if (sonar_ok)                  st |= ST_SONAR_OK;
  if (sonar_r_ok)                st |= ST_SONAR_R_OK;
  if (rpm_ok)                    st |= ST_RPM_OK;
  if (esc_phase != ESC_NORMAL)    st |= ST_REVERSING;

  sendFrame(CH_STATUS, st);
}

// ============================ setup =================================

void setup() {
  Serial.begin(115200);

  loadSteerConfig();
  cmd_steer_us = steerCenter();
  out_steer_us = cmd_steer_us;
  steering.attach(PIN_STEER);
  esc.attach(PIN_ESC);
  steering.writeMicroseconds(out_steer_us);
  esc.writeMicroseconds(THROTTLE_NEUTRAL_US);

  initSonar();
  initRpm();
  initToF();

  // PCINT0 グループ (PB0=D8 前ECHO, PB2=D10 後ECHO, PB3=D11 RPM) を有効化
  pinb_prev = PINB;
  PCICR  |= (1 << PCIE0);
  PCMSK0 |= (1 << PCINT0) | (1 << PCINT2) | (1 << PCINT3);

  last_cmd_ms = millis();

  // ESC のアーミング待ち (中立パルスを 2 秒送出)
  delay(2000);

  sendFrame(CH_VERSION, FW_VERSION);
  sendSteerConfig();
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
