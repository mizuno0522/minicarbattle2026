/* =====================================================================
 *  rpm_diag.ino — 車輪速 (RPM) センサの誤検出を切り分ける診断用 FW
 *  (Arduino Nano / ATmega328P)。レース用の minicar_fw_2026 とは別物。
 *  診断が終わったら minicar_fw_2026 を書き戻すこと。
 *
 *  やること: 入力の「すべてのエッジ」を時刻つきで PC に流す。
 *    - D11 (PB3)      : HOBBYWING の RPM センサ (オープンドレイン)
 *    - A1/A2/A3 (PC1-3): モーターのセンサーケーブルのホール A/B/C (任意。
 *                        分岐ケーブルで ESC と並列に取る。ESC 側にプルアップが
 *                        あるので既定では内部プルアップを入れない)
 *    - D13            : ESC 信号 (PC から指令。500 ms 途絶で中立)
 *    - D12            : ステアリング (中立に固定)
 *
 *  PC → Nano (改行区切りのテキスト)
 *    T<us>  : 論理スロットル [us] (1500 中立、大きいほど前進。minicar_fw_2026 と同じく
 *             出力は THROTTLE_REVERSED で鏡映する)。500 ms ごとに送り直すこと
 *    P0/P1  : RPM 入力の内部プルアップ 切/入 (外付けプルアップの比較用。既定 入)
 *    Q0/Q1  : ホール入力の内部プルアップ 切/入 (既定 切)
 *  Nano → PC (115200 では足りないので 500000 bps)
 *    R,<t_us>,<level>   : RPM 入力のエッジ (level = 変化後の値)
 *    H,<t_us>,<state>   : ホール A/B/C の状態 (bit0=A, bit1=B, bit2=C)
 *    S,<t_us>,<thr_us>,<drops>,<rpm_level>,<hall_state> : 20 ms ごとの状態
 *    drops = 記録が間に合わず捨てたエッジの累計 (高い周波数の雑音があると増える)
 * ===================================================================== */
#include <Servo.h>

static const uint8_t PIN_STEER = 12;
static const uint8_t PIN_ESC = 13;
static const uint8_t PIN_RPM = 11;  // PB3 / PCINT3
static const uint16_t NEUTRAL_US = 1500;
static const uint16_t THR_MIN_US = 1100, THR_MAX_US = 1900;
static const bool THROTTLE_REVERSED = true;  // minicar_fw_2026 と同じ
static const uint16_t FAILSAFE_MS = 500;
static const uint16_t STATUS_MS = 20;

struct Ev { uint32_t t; uint8_t code; };  // code: 0x10|level (RPM), 0x20|state (hall)
static const uint8_t NBUF = 128;          // 2 の累乗
volatile Ev buf[NBUF];
volatile uint8_t head = 0, tail = 0;
volatile uint32_t drops = 0;
volatile uint8_t pinb_prev = 0, hall_prev = 0;

Servo esc, steer;
static uint16_t thr_us = NEUTRAL_US;
static uint32_t last_cmd_ms = 0, last_status_ms = 0;
static char line[16];
static uint8_t nline = 0;

static inline void push(uint32_t t, uint8_t code) {
  uint8_t n = (head + 1) & (NBUF - 1);
  if (n == tail) { drops++; return; }
  buf[head].t = t;
  buf[head].code = code;
  head = n;
}

ISR(PCINT0_vect) {  // D11
  uint32_t t = micros();
  uint8_t b = PINB;
  uint8_t ch = b ^ pinb_prev;
  pinb_prev = b;
  if (ch & (1 << PB3)) push(t, 0x10 | ((b >> PB3) & 1));
}

ISR(PCINT1_vect) {  // A1-A3
  uint32_t t = micros();
  uint8_t s = (PINC >> 1) & 0x07;
  if (s != hall_prev) { hall_prev = s; push(t, 0x20 | s); }
}

static void writeEsc(uint16_t us) {
  us = constrain(us, THR_MIN_US, THR_MAX_US);
  esc.writeMicroseconds(THROTTLE_REVERSED ? (uint16_t)(2 * NEUTRAL_US - us) : us);
}

static void handleLine() {
  line[nline] = 0;
  if (nline >= 2 && line[0] == 'T') {
    thr_us = constrain(atoi(line + 1), THR_MIN_US, THR_MAX_US);
    last_cmd_ms = millis();
  } else if (nline == 2 && line[0] == 'P') {
    pinMode(PIN_RPM, line[1] == '1' ? INPUT_PULLUP : INPUT);
  } else if (nline == 2 && line[0] == 'Q') {
    uint8_t m = line[1] == '1' ? INPUT_PULLUP : INPUT;
    pinMode(A1, m); pinMode(A2, m); pinMode(A3, m);
  }
  nline = 0;
}

void setup() {
  Serial.begin(500000);
  steer.attach(PIN_STEER);
  steer.writeMicroseconds(NEUTRAL_US);
  esc.attach(PIN_ESC);
  writeEsc(NEUTRAL_US);
  pinMode(PIN_RPM, INPUT_PULLUP);
  pinMode(A1, INPUT); pinMode(A2, INPUT); pinMode(A3, INPUT);
  pinb_prev = PINB;
  hall_prev = (PINC >> 1) & 0x07;
  PCMSK0 = (1 << PCINT3);
  PCMSK1 = (1 << PCINT9) | (1 << PCINT10) | (1 << PCINT11);
  PCIFR = (1 << PCIF0) | (1 << PCIF1);
  PCICR = (1 << PCIE0) | (1 << PCIE1);
  Serial.println(F("# rpm_diag v1"));
}

void loop() {
  uint32_t now = millis();
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { if (nline) handleLine(); }
    else if (nline < sizeof(line) - 1) line[nline++] = c;
  }
  if (now - last_cmd_ms > FAILSAFE_MS) thr_us = NEUTRAL_US;
  writeEsc(thr_us);

  // 溜まったエッジを書き出す (1 回の loop で最大 16 件。状態行を遅らせないため)
  for (uint8_t k = 0; k < 16; k++) {
    noInterrupts();
    if (tail == head) { interrupts(); break; }
    uint32_t t = buf[tail].t;
    uint8_t code = buf[tail].code;
    tail = (tail + 1) & (NBUF - 1);
    interrupts();
    Serial.print((code & 0x20) ? F("H,") : F("R,"));
    Serial.print(t);
    Serial.print(',');
    Serial.println(code & 0x0F);
  }

  if (now - last_status_ms >= STATUS_MS) {
    last_status_ms = now;
    noInterrupts();
    uint32_t d = drops;
    interrupts();
    Serial.print(F("S,"));
    Serial.print(micros());
    Serial.print(',');
    Serial.print(thr_us);
    Serial.print(',');
    Serial.print(d);
    Serial.print(',');
    Serial.print((PINB >> PB3) & 1);
    Serial.print(',');
    Serial.println((PINC >> 1) & 0x07);
  }
}
