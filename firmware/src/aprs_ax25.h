// ============================================================================
//  aprs_ax25.h — пакетный режим AX.25/APRS для SX1278 (LilyGo LoRa32 T3)
//  ---------------------------------------------------------------------------
//  Что даёт модуль:
//    1) CRC-16/X.25, сборка кадра AX.25 UI (dest/src/digipeaters/pid/info);
//    2) HDLC: флаги 0x7E, бит-стаффинг, NRZI;
//    3) скремблер G3RUH  x^17 + x^12 + 1  (для 9600 бод);
//    4) передача бит через FRF-хак SX1278 (тот же приём, что и в SSTV-режиме):
//         Bell 202 AFSK 1200 — непрерывно-фазовый DDS 1200/2200 Гц, девиация 2.5 кГц;
//         G3RUH 9600        — двухуровневый FSK ±2.4 кГц, 104.17 мкс/бит.
//
//  Модуль НЕ зависит от остального проекта: нужен только доступ к регистрам
//  SX1278 (две функции-обёртки задаются через aprs::RfBackend).
//
//  Проверка: aprs::selfTest() сверяет CRC, кадр и скремблер с эталонными
//  векторами, посчитанными в tools/verify_math.py.
// ============================================================================
#pragma once

#include <Arduino.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

namespace aprs {

// ---------------------------------------------------------------------------
// 1. Константы SX1278 (FXOSC = 32 МГц)
// ---------------------------------------------------------------------------
constexpr float    kFrfStepHz   = 61.03515625f;      // 32e6 / 2^19, 1 LSB
constexpr uint8_t  kRegFifo     = 0x00;
constexpr uint8_t  kRegOpMode   = 0x01;
constexpr uint8_t  kRegBitRateM = 0x02;
constexpr uint8_t  kRegBitRateL = 0x03;
constexpr uint8_t  kRegFdevM    = 0x04;
constexpr uint8_t  kRegFdevL    = 0x05;
constexpr uint8_t  kRegFrfMsb   = 0x06;
constexpr uint8_t  kRegFrfMid   = 0x07;
constexpr uint8_t  kRegFrfLsb   = 0x08;
constexpr uint8_t  kRegPaConfig = 0x09;
constexpr uint8_t  kRegPaRamp   = 0x0A;
constexpr uint8_t  kRegOcp      = 0x0B;
constexpr uint8_t  kRegPktCfg1  = 0x37;
constexpr uint8_t  kRegPktCfg2  = 0x39;
constexpr uint8_t  kRegVersion  = 0x42;

//  RegOpMode: [7] LoRa, [6:5] модуляция, [4] резерв, [3] LowFrequencyModeOn,
//  [2:0] режим (0 Sleep, 1 Stdby, 2 TX...). Для 433 МГц бит 3 = 1.
constexpr uint8_t kOpModeStdby433 = 0x08 | 0x01;     // 0x09
constexpr uint8_t kOpModeTx433    = 0x08 | 0x03;     // 0x0B, FSK TX
constexpr uint8_t kOpModeRx433    = 0x08 | 0x05;     // 0x0D, FSK RX (continuous)

constexpr float kBaudAfsk   = 1200.0f;
constexpr float kBaudG3ruh  = 9600.0f;
constexpr float kMarkHz     = 1200.0f;               // Bell 202: "1" = 1200 Гц
constexpr float kSpaceHz    = 2200.0f;               // Bell 202: "0" = 2200 Гц
constexpr uint32_t kFsAfsk  = 16000;                 // частота обновления FRF

// ---------------------------------------------------------------------------
// 2. Обратный вызов к шине SPI
// ---------------------------------------------------------------------------
struct RfBackend {
  void    (*writeReg)(uint8_t reg, uint8_t val, void* ctx);
  uint8_t (*readReg)(uint8_t reg, void* ctx);
  void*    ctx;
};

// ---------------------------------------------------------------------------
// 3. CRC-16/X.25 (он же CRC-CCITT с инверсией; эталон "123456789" = 0x906E)
// ---------------------------------------------------------------------------
inline uint16_t crcX25(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 1u) ? (uint16_t)((crc >> 1) ^ 0x8408u) : (uint16_t)(crc >> 1);
    }
  }
  return (uint16_t)(~crc);
}

// ---------------------------------------------------------------------------
// 4. Сборка кадра AX.25 UI
//    header: "N0CALL-1>APRS,WIDE1-1,RS0ISS*"   (SSID необязателен, '*' игнор.)
// ---------------------------------------------------------------------------
inline bool encodeAddress(uint8_t* out7, const char* call, size_t callLen,
                          uint8_t ssid, bool last, bool cBit) {
  if (callLen == 0 || callLen > 6) return false;
  memset(out7, 0x40 /* ' ' << 1 */, 6);
  for (size_t i = 0; i < callLen; ++i) {
    char c = call[i];
    if (c >= 'a' && c <= 'z') c = (char)(c - 32);
    if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'))) return false;
    out7[i] = (uint8_t)(((uint8_t)c) << 1);
  }
  uint8_t b = (uint8_t)(0x60 | ((ssid & 0x0Fu) << 1));
  if (last) b |= 0x01;
  if (cBit) b |= 0x80;
  out7[6] = b;
  return true;
}

// Разбирает "CALL" / "CALL-7" / "CALL*" -> длина имени, SSID, флаг повторения.
inline bool parseAddressToken(const char* s, size_t len, size_t& nameLen, uint8_t& ssid) {
  nameLen = len;
  ssid = 0;
  while (nameLen > 0 && (s[nameLen - 1] == '*' || s[nameLen - 1] == ' ')) --nameLen;
  const char* dash = nullptr;
  for (size_t i = 0; i < nameLen; ++i) if (s[i] == '-') dash = s + i;
  if (dash) {
    size_t off = (size_t)(dash - s);
    if (off == 0 || off + 1 >= nameLen) return false;
    int v = 0;
    for (size_t i = off + 1; i < nameLen; ++i) {
      if (s[i] < '0' || s[i] > '9') return false;
      v = v * 10 + (s[i] - '0');
    }
    if (v > 15) return false;
    ssid = (uint8_t)v;
    nameLen = off;
  }
  return nameLen >= 1 && nameLen <= 6;
}

inline size_t buildUiFrame(uint8_t* out, size_t cap, const char* header,
                           const uint8_t* info, size_t infoLen) {
  if (!header || !out) return 0;
  const char* gt = strchr(header, '>');
  if (!gt) return 0;

  // Источник
  size_t srcLen = 0; uint8_t srcSsid = 0;
  if (!parseAddressToken(header, (size_t)(gt - header), srcLen, srcSsid)) return 0;

  // Назначение и дигипитеры — по запятым
  const char* p = gt + 1;
  const char* end = header + strlen(header);
  size_t dstLen = 0; uint8_t dstSsid = 0;
  {
    const char* comma = p;
    while (comma < end && *comma != ',') ++comma;
    if (!parseAddressToken(p, (size_t)(comma - p), dstLen, dstSsid)) return 0;
    p = comma;
  }

  size_t n = 0;
  auto put = [&](const uint8_t* src, size_t len) -> bool {
    if (n + len > cap) return false;
    memcpy(out + n, src, len);
    n += len;
    return true;
  };

  uint8_t a[7];
  // Назначение: бит продолжения всегда 0 — за ним всегда идёт источник.
  if (!encodeAddress(a, gt + 1, dstLen, dstSsid, false, false)) return 0;
  if (!put(a, 7)) return 0;

  // Источник (C-бит = 0 для команды)
  if (!encodeAddress(a, header, srcLen, srcSsid, *p != ',', false)) return 0;
  if (!put(a, 7)) return 0;

  // Дигипитеры
  while (*p == ',') {
    ++p;
    const char* comma = p;
    while (comma < end && *comma != ',') ++comma;
    size_t nameLen = 0; uint8_t ssid = 0;
    if (!parseAddressToken(p, (size_t)(comma - p), nameLen, ssid)) return 0;
    bool last = (*comma != ',');
    if (!encodeAddress(a, p, nameLen, ssid, last, false)) return 0;
    if (!put(a, 7)) return 0;
    p = comma;
  }

  const uint8_t ctrlPid[2] = { 0x03 /* UI */, 0xF0 /* no L3 */ };
  if (!put(ctrlPid, 2)) return 0;
  if (infoLen && !put(info, infoLen)) return 0;

  if (n + 2 > cap) return 0;
  const uint16_t fcs = crcX25(out, n);
  out[n++] = (uint8_t)(fcs & 0xFF);        // AX.25: младший байт вперёд
  out[n++] = (uint8_t)(fcs >> 8);
  return n;
}

// ---------------------------------------------------------------------------
// 5. HDLC: флаги + бит-стаффинг, по одному биту на байт
// ---------------------------------------------------------------------------
inline size_t hdlcBits(const uint8_t* frame, size_t len, uint8_t* bits, size_t cap,
                       uint8_t flagsBefore = 3, uint8_t flagsAfter = 2) {
  static const uint8_t kFlag[8] = { 0, 1, 1, 1, 1, 1, 1, 0 };  // 0x7E, LSB-first
  size_t n = 0;
  auto push = [&](uint8_t b) -> bool {
    if (n >= cap) return false;
    bits[n++] = b;
    return true;
  };
  for (uint8_t f = 0; f < flagsBefore; ++f)
    for (uint8_t k = 0; k < 8; ++k) if (!push(kFlag[k])) return 0;

  uint8_t ones = 0;
  for (size_t i = 0; i < len; ++i) {
    uint8_t byte = frame[i];
    for (int b = 0; b < 8; ++b) {
      uint8_t bit = (uint8_t)((byte >> b) & 1u);
      if (!push(bit)) return 0;
      ones = bit ? (uint8_t)(ones + 1) : 0;
      if (ones == 5) { if (!push(0)) return 0; ones = 0; }
    }
  }
  for (uint8_t f = 0; f < flagsAfter; ++f)
    for (uint8_t k = 0; k < 8; ++k) if (!push(kFlag[k])) return 0;
  return n;
}

// ---------------------------------------------------------------------------
// 6. NRZI и скремблер G3RUH
// ---------------------------------------------------------------------------
inline void nrziEncode(uint8_t* bits, size_t n, uint8_t initial = 1) {
  uint8_t prev = initial;
  for (size_t i = 0; i < n; ++i) {
    prev = bits[i] ? prev : (uint8_t)(prev ^ 1u);
    bits[i] = prev;
  }
}

// x^17 + x^12 + 1, состояние 17 бит (bit0 — последний выход)
inline void g3ruhScramble(uint8_t* bits, size_t n, uint32_t& state) {
  for (size_t i = 0; i < n; ++i) {
    const uint8_t fb = (uint8_t)(((state >> 11) ^ (state >> 16)) & 1u);
    const uint8_t y  = (uint8_t)(bits[i] ^ fb);
    state = (uint32_t)(((state << 1) | y) & 0x1FFFFu);
    bits[i] = y;
  }
}

// Полный тракт: кадр -> биты HDLC -> NRZI -> (скремблер для 9600)
inline size_t makePacketBits(const uint8_t* frame, size_t len, uint8_t* bits,
                             size_t cap, bool scramble) {
  size_t n = hdlcBits(frame, len, bits, cap);
  if (n == 0) return 0;
  nrziEncode(bits, n);
  if (scramble) {
    // Порядок "NRZI, затем скремблер" — обратный тому, что делает приёмник
    // (descramble, потом NRZI-декодирование). Если Direwolf не декодирует,
    // поменяйте порядок местами: это единственная неоднозначность в тракте.
    uint32_t state = 0;
    g3ruhScramble(bits, n, state);
  }
  return n;
}

// ---------------------------------------------------------------------------
// 7. Передатчик: подмена FRF (частота несущей) на каждом шаге
// ---------------------------------------------------------------------------
class FskStepper {
 public:
  FskStepper() : rf_{nullptr, nullptr, nullptr}, center_(0), devAfsk_(2500),
                 devG3ruh_(2400), ready_(false) {}

  // centerHz — несущая, например 433500000.
  bool begin(const RfBackend& rf, uint32_t centerHz) {
    rf_ = rf;
    center_ = (uint32_t)lroundf((float)centerHz / kFrfStepHz);
    if (!rf_.writeReg) return false;
    // Переключение LoRa -> FSK возможно только из режима Sleep, причём сам
    // бит LongRangeMode меняется лишь тогда, когда чип уже в Sleep.
    // Поэтому: (1) Sleep с текущим типом, (2) Sleep + FSK, (3) Standby.
    rf_.writeReg(kRegOpMode, 0x80, rf_.ctx);
    delay(2);
    rf_.writeReg(kRegOpMode, 0x00, rf_.ctx);
    delay(2);
    rf_.writeReg(kRegOpMode, kOpModeStdby433, rf_.ctx);
    delay(3);
    const uint8_t version = rf_.readReg ? rf_.readReg(kRegVersion, rf_.ctx) : 0x12;
    rf_.writeReg(kRegPaConfig, 0x8F, rf_.ctx);   // PA_BOOST, ~+17 дБм
    rf_.writeReg(kRegPaRamp,   0x09, rf_.ctx);   // 40 мкс
    rf_.writeReg(kRegOcp,      0x2B, rf_.ctx);
    rf_.writeReg(kRegFdevM,    0x00, rf_.ctx);   // девиацию задаём через FRF
    rf_.writeReg(kRegFdevL,    0x00, rf_.ctx);
    rf_.writeReg(kRegBitRateM, 0x0D, rf_.ctx);   // 9600 бод (для справки)
    rf_.writeReg(kRegBitRateL, 0x05, rf_.ctx);
    rf_.writeReg(kRegPktCfg1,  0x00, rf_.ctx);   // фикс. длина, без CRC/whitening
    rf_.writeReg(kRegPktCfg2,  0x00, rf_.ctx);   // continuous mode
    setFrfWord(center_);
    ready_ = (version == 0x12 || version == 0x22);   // SX1278 / SX1276
    return ready_;
  }

  void setBell202Deviation(uint16_t hz) { devAfsk_ = hz; }
  void setG3ruhDeviation(uint16_t hz)   { devG3ruh_ = hz; }
  uint8_t versionProbe() { return rf_.readReg ? rf_.readReg(kRegVersion, rf_.ctx) : 0; }

  // Bell 202 / AFSK 1200: непрерывная фаза, cos-огибающая девиации.
  void sendAfsk1200(const uint8_t* bits, size_t nbits) {
    if (!ready_ || !nbits) return;
    const float twoPi = 6.28318530718f;
    const uint32_t total = (uint32_t)(((uint64_t)nbits * kFsAfsk) / 1200u);
    const float devLsb = (float)devAfsk_ / kFrfStepHz;
    const uint32_t t0 = micros();
    txOn();
    float phase = 0.0f;
    for (uint32_t i = 0; i < total; ++i) {
      const size_t bi = (size_t)(((uint64_t)i * 1200u) / kFsAfsk);
      const float f = bits[bi] ? kMarkHz : kSpaceHz;
      phase += twoPi * f / (float)kFsAfsk;
      if (phase >= twoPi) phase -= twoPi;
      const int32_t off = (int32_t)lroundf(cosf(phase) * devLsb);
      setFrfWord((uint32_t)((int32_t)center_ + off));
      const uint32_t target = t0 + (uint32_t)(((uint64_t)i * 1000000u) / kFsAfsk);
      while ((int32_t)(micros() - target) < 0) { }
    }
    txOff();
  }

  // G3RUH 9600: два уровня, 104.17 мкс на бит, по одному FRF на бит.
  void sendFsk9600(const uint8_t* bits, size_t nbits) {
    if (!ready_ || !nbits) return;
    const int32_t devLsb = (int32_t)lroundf((float)devG3ruh_ / kFrfStepHz);
    const uint32_t t0 = micros();
    txOn();
    for (size_t i = 0; i < nbits; ++i) {
      setFrfWord((uint32_t)((int32_t)center_ + (bits[i] ? devLsb : -devLsb)));
      const uint32_t target = t0 + (uint32_t)(((uint64_t)i * 1000000u) / 9600u);
      while ((int32_t)(micros() - target) < 0) { }
    }
    txOff();
  }

  bool ready() const { return ready_; }
  void idle() { if (rf_.writeReg) rf_.writeReg(kRegOpMode, kOpModeStdby433, rf_.ctx); }

 private:
  void setFrfWord(uint32_t frf) {
    rf_.writeReg(kRegFrfMsb, (uint8_t)((frf >> 16) & 0xFF), rf_.ctx);
    rf_.writeReg(kRegFrfMid, (uint8_t)((frf >> 8) & 0xFF), rf_.ctx);
    rf_.writeReg(kRegFrfLsb, (uint8_t)(frf & 0xFF), rf_.ctx);
  }
  void txOn()  { rf_.writeReg(kRegOpMode, kOpModeTx433, rf_.ctx); delayMicroseconds(120); }
  void txOff() { rf_.writeReg(kRegOpMode, kOpModeStdby433, rf_.ctx); }

  RfBackend rf_;
  uint32_t center_;
  uint16_t devAfsk_;
  uint16_t devG3ruh_;
  bool ready_;
};

// ---------------------------------------------------------------------------
// 8. Самопроверка (векторы посчитаны в tools/verify_math.py)
// ---------------------------------------------------------------------------
inline bool selfTest(bool verbose = true) {
  bool ok = true;
  auto report = [&](const char* name, bool pass) {
    ok = ok && pass;
    if (verbose) Serial.printf("[APRS] %-22s %s\n", name, pass ? "OK" : "FAIL");
  };

  report("crc(x25)", crcX25((const uint8_t*)"123456789", 9) == 0x906E);

  static uint8_t frame[128];
  const uint8_t info[] = { '>', 'T', 'e', 's', 't' };
  const size_t flen = buildUiFrame(frame, sizeof(frame), "N0CALL-1>APRS,WIDE1-1",
                                   info, sizeof(info));
  static const uint8_t kExpected[] = {
    0x82, 0xA0, 0xA4, 0xA6, 0x40, 0x40, 0x60, 0x9C, 0x60, 0x86, 0x82, 0x98, 0x98,
    0x62, 0xAE, 0x92, 0x88, 0x8A, 0x62, 0x40, 0x63, 0x03, 0xF0, 0x3E, 0x54, 0x65,
    0x73, 0x74, 0x5B, 0x6F
  };
  bool frameOk = (flen == sizeof(kExpected)) &&
                 memcmp(frame, kExpected, sizeof(kExpected)) == 0;
  report("ax25 frame", frameOk);

  static uint8_t bits[600];
  const size_t n = hdlcBits(frame, flen, bits, sizeof(bits));
  bool stuffOk = (n > 0);
  uint8_t run = 0, maxRun = 0;
  for (size_t i = 0; i < n; ++i) {
    run = bits[i] ? (uint8_t)(run + 1) : 0;
    if (run > maxRun) maxRun = run;
  }
  stuffOk = stuffOk && (maxRun <= 6);        // 6 — только во флагах
  report("hdlc bitstuff", stuffOk);

  // NRZI: единица не меняет уровень, ноль — меняет.
  uint8_t nz[9] = { 1, 0, 1, 1, 0, 0, 1, 0, 1 };
  uint8_t expect[9] = { 1, 0, 0, 0, 1, 0, 0, 1, 1 };
  nrziEncode(nz, 9);
  report("nrzi", memcmp(nz, expect, sizeof(expect)) == 0);

  // Скремблер: эталон первых 4 байт (LSB-first упаковка первых 32 бит).
  static uint8_t sbuf[600];
  const size_t cpy = (n < sizeof(sbuf)) ? n : sizeof(sbuf);
  memcpy(sbuf, bits, cpy);
  uint32_t st = 0;
  g3ruhScramble(sbuf, 64, st);
  uint8_t packed[4] = { 0, 0, 0, 0 };
  for (int i = 0; i < 32; ++i) if (sbuf[i]) packed[i >> 3] |= (uint8_t)(1u << (i & 7));
  const uint8_t kScr[4] = { 0x7E, 0x9E, 0x65, 0xE7 };
  bool scrOk = memcmp(packed, kScr, 4) == 0;
  report("g3ruh scrambler", scrOk);

  if (verbose) Serial.printf("[APRS] %s\n", ok ? "self-test PASSED" : "self-test FAILED");
  return ok;
}

}  // namespace aprs
