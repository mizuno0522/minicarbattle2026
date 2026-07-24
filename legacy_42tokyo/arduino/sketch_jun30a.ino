#include <Wire.h>
#include <VL53L0X.h>
#include <Servo.h>

// =========================
// ==== PWM CONTROL PART ===
// =========================

Servo esc;
Servo steering;

#define DEBUG     0        // 1 : Debug
const uint8_t STX = 0x02;
const uint8_t ETX = 0x03;

enum State {
  WAIT_STX,
  READ_CMD,
  READ_HIGH,
  READ_LOW,
  READ_CHECKSUM,
  WAIT_ETX
};

State state = WAIT_STX;

uint8_t cmd;
uint8_t checksum_recv;

// ---- PWM LIMITS ----
const int STEER_CENTER_US = 1500;
const int THROTTLE_NEUTRAL_US = 1500;

// ---- Error counters ----
unsigned long frame_error_count = 0;
unsigned long checksum_error_count = 0;
unsigned long invalid_cmd_count = 0;

// ====================================
// ==== VL53L0X ToF SENSOR (I2C) ======
// ====================================

// XSHUT を連続ピンに割り当て（D2〜D6）
const int xshutPins[5] = {2, 3, 4, 5, 6};

// 割り当てる I2C アドレス
const uint8_t tofAddresses[5] = {0x30, 0x31, 0x32, 0x33, 0x34};

// VL53L0X インスタンス
VL53L0X tofSensors[5];

// 計測タイミング制御
unsigned long lastToFTime = 0;
#if !(DEBUG)
const unsigned long tofInterval = 20;   // ms
#else
const unsigned long tofInterval = 1000; // ms
#endif
int currentSensor = 0;

// ================================
// ==== VL53L0X 初期化関数 ========
// ================================
void initToFSensors() {
  Wire.begin();

  // 全センサーを停止
  for (int i = 0; i < 5; i++) {
    pinMode(xshutPins[i], OUTPUT);
    digitalWrite(xshutPins[i], LOW);
  }
  delay(10);

  // 1つずつ起動してアドレス変更
  for (int i = 0; i < 5; i++) {
    digitalWrite(xshutPins[i], HIGH);
    delay(10);

    if (!tofSensors[i].init(true)) {
      continue;
    }

    tofSensors[i].setTimeout(50);
    tofSensors[i].setAddress(tofAddresses[i]);
    tofSensors[i].startContinuous(30);
  }
}

// ================================
// ==== 距離測定（VL53L0X, mm）===
// ================================
long measureToF(int sensorIndex) {
  uint16_t d = tofSensors[sensorIndex].readRangeContinuousMillimeters();
  if (tofSensors[sensorIndex].timeoutOccurred()) return 0xFFFF;
  return (long)d;
}

// ================================
// ==== バイナリ送信（XOR方式）====
// ================================
void sendBinaryFrame(byte channel, unsigned int value) {
#if !(DEBUG)
  byte highByte = (value >> 8) & 0xFF;
  byte lowByte  = value & 0xFF;
  byte checksum = STX ^ channel ^ highByte ^ lowByte;
  Serial.write(STX);
  Serial.write(channel);
  Serial.write(highByte);
  Serial.write(lowByte);
  Serial.write(checksum);
  Serial.write(ETX);
#endif
}

// =========================
// ===== APPLY COMMAND =====
// =========================
void applyCommand(uint8_t cmd, uint16_t pwm) {
  if (cmd == 0x01) steering.writeMicroseconds(pwm);
  else if (cmd == 0x02) esc.writeMicroseconds(pwm);
}

// =========================
// ==== RPM SENSOR PART ====
// =========================

// D11 = PB3 = PCINT3
volatile unsigned long rpm_pulse_count = 0;
unsigned long lastRPMTime = 0;
const unsigned long rpmInterval = 50;  // 50ms

ISR(PCINT0_vect) {
  // 立ち上がり検出
  if (PINB & (1 << PB3)) {
    rpm_pulse_count++;
  }
}

// =========================
// ========= SETUP =========
// =========================
void setup() {
  Serial.begin(115200);

  steering.attach(12);
  esc.attach(13);
  steering.writeMicroseconds(STEER_CENTER_US);
  esc.writeMicroseconds(THROTTLE_NEUTRAL_US);

  initToFSensors();

  // ==== RPM SENSOR INIT ====
  pinMode(11, INPUT_PULLUP);  // Hobbywing RPMはオープンドレイン
  PCICR |= (1 << PCIE0);      // PCINT0 グループを有効化
  PCMSK0 |= (1 << PCINT3);    // D11 (PB3) の割り込みを有効化
}

// =========================
// ========= LOOP ==========
// =========================
void loop() {

  // ============================
  // === PWM CONTROL RECEIVE ====
  // ============================
  while (Serial.available()) {
    uint8_t b = Serial.read();
    static uint8_t highByte, lowByte;

    switch (state) {
      case WAIT_STX:
        if (b == STX) state = READ_CMD;
        else frame_error_count++;
        break;

      case READ_CMD:
        cmd = b;
        state = READ_HIGH;
        break;

      case READ_HIGH:
        highByte = b;
        state = READ_LOW;
        break;

      case READ_LOW:
        lowByte = b;
        state = READ_CHECKSUM;
        break;

      case READ_CHECKSUM:
        checksum_recv = b;
        state = WAIT_ETX;
        break;

      case WAIT_ETX:
        if (b == ETX) {
          uint16_t pwm = ((uint16_t)highByte << 8) | lowByte;
          uint8_t checksum_calc = STX ^ cmd ^ highByte ^ lowByte;

          if (checksum_calc == checksum_recv) {
            if (cmd == 0x01 || cmd == 0x02) applyCommand(cmd, pwm);
            else invalid_cmd_count++;
          } else checksum_error_count++;
        } else frame_error_count++;

        state = WAIT_STX;
        break;
    }
  }

  unsigned long now = millis();

  // ====================================
  // === ToF SENSOR SENDING (5ch) ======
  // ====================================
  if (now - lastToFTime >= tofInterval) {
    lastToFTime = now;

    long dist_mm = measureToF(currentSensor);
    if (dist_mm <= 0) dist_mm = 0xFFFF;

    sendBinaryFrame(currentSensor + 1, (unsigned int)dist_mm);

#if DEBUG
    Serial.print("ToF[");
    Serial.print(currentSensor);
    Serial.print("] = ");
    Serial.print(dist_mm);
    Serial.println(" mm");
#endif

    currentSensor++;
    if (currentSensor >= 5) currentSensor = 0;
  }

  // ============================
  // ==== RPM SENDING (0x10) ====
  // ============================
  if (now - lastRPMTime >= rpmInterval) {
    lastRPMTime = now;

    noInterrupts();
    unsigned long count = rpm_pulse_count;
    rpm_pulse_count = 0;
    interrupts();

    unsigned int value = (unsigned int)(count & 0xFFFF);

    sendBinaryFrame(0x10, value);

#if DEBUG
    Serial.print("RPM pulses = ");
    Serial.println(value);
#endif
  }
}
