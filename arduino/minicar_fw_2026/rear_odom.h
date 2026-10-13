// =====================================================================
//  rear_odom.h — M-05 後輪エンコーダ（左右 2 輪 × ホール IC 2 個）の計数
//  minicar_fw_2026.ino から 1 回だけ include する（ISR を定義するため）。
//
//  配線（すべて PORTD・PCINT2 の 1 本の割り込みで読む）
//    D2 (PD2) : 左 A     D3 (PD3) : 左 B
//    D4 (PD4) : 右 A     D5 (PD5) : 右 B
//    センサ側に 10 kΩ のプルアップ（内蔵 30〜50 kΩ は使わない）。
//  ★ D2〜D5 は旧 ToF の XSHUT。ToF の初期化（initToF）を止めてから使うこと。
//
//  1 回の割り込みで PIND を 1 回だけ読み、左右それぞれ 4 逓倍で数える。
//  1 回の処理は約 5 µs。最高 4.5 m/s で 1 輪 600 カウント/s なので負荷は 1 % 未満。
// =====================================================================
#pragma once
#include <Arduino.h>

namespace rear_odom {

// 4 逓倍デコード表: index = (旧状態 << 2) | 新状態、状態 = (B << 1) | A
// 0 になる組み合わせのうち 旧 != 新 のもの（00↔11, 01↔10）は 2 本同時の変化 = 不正
static const int8_t QDEC[16] = { 0, +1, -1,  0,
                                -1,  0,  0, +1,
                                +1,  0,  0, -1,
                                 0, -1, +1,  0 };

volatile int32_t  count[2]   = { 0, 0 };   // 0 = 左, 1 = 右
volatile uint32_t edge_us[2] = { 0, 0 };   // 最後に数えた時刻 (micros)
volatile uint16_t errors[2]  = { 0, 0 };   // 不正遷移の累計
volatile uint8_t  prev_state = 0;          // bit0-1 = 左 (A,B), bit2-3 = 右 (A,B)

inline void begin() {
  DDRD  &= ~0x3C;                 // PD2..PD5 入力
  PORTD &= ~0x3C;                 // 内蔵プルアップ切（外付け 10 kΩ）
  prev_state = (PIND >> 2) & 0x0F;
  PCMSK2 |= (1 << PCINT18) | (1 << PCINT19) | (1 << PCINT20) | (1 << PCINT21);
  PCIFR  = (1 << PCIF2);
  PCICR |= (1 << PCIE2);
}

struct Snapshot {
  uint32_t t_us;        // スナップショットを取った時刻
  int32_t  count[2];
  uint32_t age_us[2];   // 最後のカウントからの経過
  uint16_t errors[2];
};

inline Snapshot snapshot() {
  Snapshot s;
  noInterrupts();
  s.t_us = micros();
  for (uint8_t w = 0; w < 2; w++) {
    s.count[w]  = count[w];
    s.age_us[w] = s.t_us - edge_us[w];
    s.errors[w] = errors[w];
  }
  interrupts();
  return s;
}

// 逆転シーケンサ用: 両輪とも ms ミリ秒以上カウントが無ければ止まっている
inline bool stopped(uint16_t ms) {
  Snapshot s = snapshot();
  uint32_t lim = (uint32_t)ms * 1000UL;
  return s.age_us[0] >= lim && s.age_us[1] >= lim;
}

}  // namespace rear_odom

ISR(PCINT2_vect) {
  uint32_t t = micros();
  uint8_t s = (PIND >> 2) & 0x0F;
  uint8_t p = rear_odom::prev_state;
  rear_odom::prev_state = s;
  for (uint8_t w = 0; w < 2; w++) {
    uint8_t o = (p >> (2 * w)) & 0x03;
    uint8_t n = (s >> (2 * w)) & 0x03;
    if (o == n) continue;                       // もう片方の輪の変化
    int8_t d = rear_odom::QDEC[(o << 2) | n];
    if (d) { rear_odom::count[w] += d; rear_odom::edge_us[w] = t; }
    else   { rear_odom::errors[w]++; }
  }
}
