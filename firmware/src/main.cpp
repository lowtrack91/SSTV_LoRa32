// ============================================================================
//  SSTV/FSK LoRa32 — тестовая прошивка с веб-интерфейсом
//  LilyGo LoRa32 T3 V1.6.1 (ESP32, SX1278, 433 МГц, без PSRAM)
//  ---------------------------------------------------------------------------
//  Wi-Fi AP: SSTV_LoRa32 / 12345678, адрес http://192.168.4.1
//
//  Что умеет:
//    * OLED (I2C 21/22), SD (HSPI), SX1278 (VSPI);
//    * веб-панель: статус, лог, кнопки тестов, настройки, список файлов SD;
//    * тесты: несущая, развёртка PLL, AFSK 1200, G3RUH 9600, маяк;
//    * самопроверка AX.25 при старте;
//    * команды из Serial (115200) — дублируют веб-кнопки.
//
//  Важно: на время точных передач (несущая/PLL/AFSK/G3RUH/маяк) при включённом
//  "quiet TX" точка доступа кратко выключается — иначе прерывания Wi-Fi дают
//  джиттер на бит. Страница переподключается сама.
// ============================================================================
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <SD.h>
#include <U8g2lib.h>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <Preferences.h>
#include <HTTPClient.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include <TJpg_Decoder.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <stdarg.h>

#include "aprs_ax25.h"

// ---------------------------------------------------------------------------
// Пины
// ---------------------------------------------------------------------------
#define LORA_CS    18
#define LORA_RST   14
#define LORA_DIO0  26
#define LORA_SCK    5
#define LORA_MISO  19
#define LORA_MOSI  27

#define SD_CS      13
#define SD_SCK     14      // тот же GPIO, что LORA_RST
#define SD_MISO     2
#define SD_MOSI    15

// В pins_arduino.h TTGO объявлены как 4/15, на плате реально 21/22.
#undef OLED_SDA
#undef OLED_SCL
#define OLED_SDA   21
#define OLED_SCL   22

#define BTN_UP     32
#define BTN_DOWN   33
#define BTN_SELECT 35

static const char* AP_SSID = "SSTV_LoRa32";
static const char* AP_PASS = "12345678";

// ---------------------------------------------------------------------------
// Объекты
// ---------------------------------------------------------------------------
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, /* reset=*/ U8X8_PIN_NONE);
SPIClass loraSPI(VSPI);
SPIClass sdSPI(HSPI);
AsyncWebServer server(80);
Preferences prefs;

// Частота передачи: 433.500 МГц по умолчанию, меняется из веба.
static uint32_t cfgFreqHz = 433500000UL;
static inline uint32_t freqToFrf(uint32_t hz) {
  return (uint32_t)(((uint64_t)hz * 524288ULL + 16000000ULL) / 32000000ULL);
}
static inline uint32_t centerFrf() { return freqToFrf(cfgFreqHz); }

static bool sdReady = false;
static uint8_t chipVersion = 0;
static bool modemReady = false;
static bool apRunning = false;
static String statusLine = "boot";
static volatile uint8_t lastOpmode = 0;   // кэш RegOpMode для веб-статуса

// Настройки
static String cfgHeader = "N0CALL-1>APRS,WIDE1-1";
static String cfgText   = ">SSTV LoRa32 test";
static bool   cfgQuietTx = true;
static String cfgStaSsid = "";
static String cfgStaPass = "";
static bool   staOk = false;

// ---------------------------------------------------------------------------
// Лог (кольцевой буфер, показывается в вебе)
// ---------------------------------------------------------------------------
static const uint8_t kLogLines = 14;
static String  logRing[kLogLines];
static uint8_t logPos = 0;
static uint8_t logCount = 0;

static void logLine(const char* fmt, ...) {
  char buf[144];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  Serial.println(buf);
  logRing[logPos] = String(buf);
  logPos = (uint8_t)((logPos + 1) % kLogLines);
  if (logCount < kLogLines) ++logCount;
}

// ---------------------------------------------------------------------------
// SX1278
// ---------------------------------------------------------------------------
static void rfSelect()   { digitalWrite(LORA_CS, LOW); }
static void rfDeselect() { digitalWrite(LORA_CS, HIGH); }

static void rfWrite(uint8_t reg, uint8_t val) {
  rfSelect();
  loraSPI.transfer((uint8_t)(reg | 0x80));
  loraSPI.transfer(val);
  rfDeselect();
}

static uint8_t rfRead(uint8_t reg) {
  rfSelect();
  loraSPI.transfer((uint8_t)(reg & 0x7F));
  const uint8_t v = loraSPI.transfer(0);
  rfDeselect();
  return v;
}

static void setFrf(uint32_t frf) {
  rfWrite(0x06, (uint8_t)((frf >> 16) & 0xFF));
  rfWrite(0x07, (uint8_t)((frf >> 8) & 0xFF));
  rfWrite(0x08, (uint8_t)(frf & 0xFF));
}

static void rfHardwareReset() {
  pinMode(LORA_RST, OUTPUT);
  digitalWrite(LORA_RST, LOW);
  delay(2);
  digitalWrite(LORA_RST, HIGH);
  delay(10);
}

static void rfBusBegin() {
  pinMode(LORA_CS, OUTPUT);
  digitalWrite(LORA_CS, HIGH);
  loraSPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
  loraSPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
}

static void radioTx(bool on) { rfWrite(0x01, on ? 0x0B : 0x09); }

// ---------------------------------------------------------------------------
// APRS-модем
// ---------------------------------------------------------------------------
static void rfWriteCb(uint8_t reg, uint8_t val, void*) { rfWrite(reg, val); }
static uint8_t rfReadCb(uint8_t reg, void*)            { return rfRead(reg); }

static aprs::FskStepper modem;

static void modemBegin() {
  aprs::RfBackend rf;
  rf.writeReg = rfWriteCb;
  rf.readReg  = rfReadCb;
  rf.ctx      = nullptr;
  modemReady = modem.begin(rf, cfgFreqHz);
  modem.setBell202Deviation(2500);
  modem.setG3ruhDeviation(2400);
  lastOpmode = rfRead(0x01);
}

// ---------------------------------------------------------------------------
// SD
// ---------------------------------------------------------------------------
static bool sdBegin() {
  sdSPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  sdReady = SD.begin(SD_CS, sdSPI, 40000000);
  return sdReady;
}

static String jsonEscape(const String& in) {
  String out;
  out.reserve(in.length() + 8);
  for (size_t i = 0; i < in.length(); ++i) {
    const char c = in[i];
    if (c == '"' || c == '\\') { out += '\\'; out += c; }
    else if ((uint8_t)c < 0x20) { out += ' '; }
    else out += c;
  }
  return out;
}

static String sdJson(uint8_t maxItems = 30) {
  String out = "[";
  if (sdReady) {
    File root = SD.open("/");
    if (root) {
      uint8_t n = 0;
      for (File f = root.openNextFile(); f && n < maxItems; f = root.openNextFile()) {
        if (n) out += ',';
        out += "{\"name\":\"" + jsonEscape(String(f.name())) + "\",\"size\":" +
               String((unsigned)f.size()) + "}";
        f.close();
        ++n;
      }
      root.close();
    }
  }
  out += "]";
  return out;
}

// ---------------------------------------------------------------------------
// Тесты
// ---------------------------------------------------------------------------
static void doPllSweep() {
  const int32_t dev = 33;                       // 33 * 61.035 = 2014 Гц
  const uint16_t tones[] = {100, 1000, 4000, 8000};
  logLine("[PLL] sweep 433.500 MHz, +-2 kHz, 2 s each");
  modemBegin();
  radioTx(true);
  for (uint8_t i = 0; i < sizeof(tones) / sizeof(tones[0]); ++i) {
    const uint32_t f = tones[i];
    logLine("[PLL] tone %u Hz (FRF update %u Hz)", (unsigned)f, (unsigned)(f * 2));
    const uint32_t half = 500000UL / f;
    uint32_t t = micros();
    const uint32_t end = millis() + 2000;
    bool high = false;
    while ((int32_t)(millis() - end) < 0) {
      setFrf(centerFrf() + (high ? dev : -dev));
      high = !high;
      t += half;
      while ((int32_t)(micros() - t) < 0) { }
    }
    delay(300);
  }
  radioTx(false);
  modemBegin();
  logLine("[PLL] done");
}

static void doCarrier(uint32_t seconds) {
  modemBegin();
  radioTx(true);
  setFrf(centerFrf());
  logLine("[TX] carrier 433.500 MHz, %lu s, opmode=0x%02X",
          (unsigned long)seconds, (unsigned)rfRead(0x01));
  const uint32_t end = millis() + seconds * 1000UL;
  while ((int32_t)(millis() - end) < 0) delay(200);
  radioTx(false);
  modemBegin();
  logLine("[TX] carrier off");
}

static void doSlowStep() {
  modemBegin();
  radioTx(true);
  logLine("[STEP] slow +3 kHz / -3 kHz, 0.5 s each");
  for (uint8_t i = 0; i < 8; ++i) {
    setFrf(centerFrf() + 50);
    delay(500);
    setFrf(centerFrf() - 50);
    delay(500);
  }
  radioTx(false);
  modemBegin();
  logLine("[STEP] done");
}

// Проверка, что запись FRF в Standby реально сдвигает несущую (+100 кГц).
static void doCarrierShift() {
  modemBegin();
  rfWrite(0x01, 0x09);
  setFrf(centerFrf() + 1638);          // +100 кГц при шаге 61.035 Гц
  delay(100);
  radioTx(true);
  logLine("[SHIFT] carrier ~433.600 MHz, 8 s (opmode=0x%02X)",
          (unsigned)rfRead(0x01));
  delay(8000);
  radioTx(false);
  modemBegin();
  logLine("[SHIFT] back to 433.500 MHz");
}

// Развёртка в звуковой полосе: где PLL ещё успевает за FRF.
// 5..500 Гц с шагом ±2 кГц, по 3 с на точку.
static void doPllLowSweep() {
  const uint16_t tones[] = {5, 10, 20, 50, 100, 200, 500};
  const int32_t dev = 33;                       // ±2014 Гц
  logLine("[LOW] PLL sweep 5..500 Hz, +-2 kHz, 3 s each");
  modemBegin();
  radioTx(true);
  for (uint8_t i = 0; i < sizeof(tones) / sizeof(tones[0]); ++i) {
    const uint32_t f = tones[i];
    logLine("[LOW] %u Hz", (unsigned)f);
    const uint32_t half = 500000UL / f;
    uint32_t t = micros();
    const uint32_t end = millis() + 3000;
    bool high = false;
    while ((int32_t)(millis() - end) < 0) {
      setFrf(centerFrf() + (high ? dev : -dev));
      high = !high;
      t += half;
      while ((int32_t)(micros() - t) < 0) { }
    }
  }
  radioTx(false);
  modemBegin();
  logLine("[LOW] done");
}

// Тон через штатный FSK-модулятор: 0x55 при 2400 бод = 1200 Гц (в полосе звука).
static void doModTone() {
  modemBegin();
  rfWrite(0x04, 0x00);
  rfWrite(0x05, 0x27);                // Fdev = 2400 Гц
  rfWrite(0x02, 0x34);
  rfWrite(0x03, 0x15);                // 2400 бод
  rfWrite(0x39, 0x00);                // continuous mode
  rfWrite(0x01, 0x0B);                // TX
  logLine("[MOD] tone ~1200 Hz, 6 s (Fdev=0x0027, bitrate=2400)");
  const uint32_t end = millis() + 6000UL;
  while ((int32_t)(millis() - end) < 0) {
    for (uint8_t i = 0; i < 32; ++i) rfWrite(0x00, 0x55);
    delay(5);
  }
  rfWrite(0x01, 0x09);
  modemBegin();
  logLine("[MOD] done");
}

// Тоны через штатный модулятор: 0x55 при bitrate = 2*f даёт тон f.
// Проверяем, применяется ли регистр скорости на ходу.
static void doBitrateTones() {
  const uint16_t tones[] = {800, 1200, 1600, 2000, 2400};
  modemBegin();
  rfWrite(0x04, 0x00);
  rfWrite(0x05, 0x27);                // Fdev = 2400 Гц
  rfWrite(0x39, 0x00);                // continuous mode
  rfWrite(0x01, 0x0B);                // TX
  for (uint8_t i = 0; i < sizeof(tones) / sizeof(tones[0]); ++i) {
    const uint32_t f = tones[i];
    const uint32_t baud = f * 2u;
    const uint32_t reg = 32000000UL / baud;
    rfWrite(0x02, (uint8_t)((reg >> 8) & 0xFF));
    rfWrite(0x03, (uint8_t)(reg & 0xFF));
    logLine("[TONE] %u Hz (bitrate %u, reg 0x%04X)",
            (unsigned)f, (unsigned)baud, (unsigned)reg);
    const uint32_t end = millis() + 2000;
    while ((int32_t)(millis() - end) < 0) {
      for (uint8_t k = 0; k < 4; ++k) rfWrite(0x00, 0x55);
      delay(8);
    }
  }
  rfWrite(0x01, 0x09);
  modemBegin();
  logLine("[TONE] done");
}

// ---------------------------------------------------------------------------
// Режимы SSTV: времена в микросекундах, VIS-коды стандартные.
// ---------------------------------------------------------------------------
enum SstvKind : uint8_t { SSTV_RGB = 0, SSTV_ROBOT36 = 1, SSTV_ROBOT72 = 2 };

struct SstvMode {
  const char* name;
  uint8_t  vis;
  uint8_t  kind;
  uint16_t lines;
  uint32_t syncUs;
  uint32_t porchUs;
  uint32_t sepUs;
  uint32_t porch2Us;
  uint32_t chanUs;      // RGB: канал; Robot: Y
  uint32_t chromaUs;    // Robot: R-Y / B-Y
};

static const SstvMode kModes[] = {
  {"Martin 1",  44, SSTV_RGB,     256, 4862,  572,  572,    0, 146432,     0},
  {"Martin 2",  40, SSTV_RGB,     256, 4862,  572,  572,    0,  73216,     0},
  {"Scottie 1", 60, SSTV_RGB,     256, 9000, 1500, 1500,    0, 138240,     0},
  {"Scottie 2", 56, SSTV_RGB,     256, 9000, 1500, 1500,    0,  88064,     0},
  {"Robot 36",   8, SSTV_ROBOT36, 240, 9000, 3000, 4500, 1500,  88000, 44000},
  {"Robot 72",  12, SSTV_ROBOT72, 240, 9000, 3000, 4500, 1500, 138000, 69000},
};
static const uint8_t kModeCount = sizeof(kModes) / sizeof(kModes[0]);
static uint8_t cfgProto = 0;                 // индекс в kModes

static uint16_t sstvRgb[160 * 120];          // RGB565 (вписанное изображение)
static bool     imgValid = false;
static bool     imgFromFile = false;          // картинка загружена из JPEG (иначе тестовая)
static uint16_t imgW = 160;
static uint16_t imgH = 120;
static uint16_t decW = 160, decH = 120;      // размер JPEG после масштаба TJpg
static String   txFileName = "";
static String   txWavName  = "";   // выбранный WAV (пусто — первый на SD)
static int      fitW = 320, fitH = 256, fitX = 0, fitY = 0;
static uint32_t sstvClock = 0;
static uint32_t sstvLastFeed = 0;
static uint32_t sstvLastYield = 0;

// Прогресс передачи для веба
static volatile bool     txActive = false;
static volatile uint8_t  txPercent = 0;
static volatile uint32_t txLine = 0;      // для звука — сэмплы, для SSTV — строки
static volatile uint32_t txLines = 0;
static volatile uint8_t  txKind = 0;      // 0 — SSTV (строки), 1 — звук (сэмплы), 2 — цифра (кадры)
static volatile uint16_t txRate = 4000;   // частота дискретизации звука, Гц

// Подписи для OLED: тип передачи и короткое имя файла.
static char txLabel[32] = "";
static char txFileShort[40] = "";

static void setTxFileLabel(const String& path) {
  const int slash = path.lastIndexOf('/');
  String name = (slash >= 0) ? path.substring((unsigned)slash + 1) : path;
  if (!name.length()) name = "built-in";
  strncpy(txFileShort, name.c_str(), sizeof(txFileShort) - 1);
  txFileShort[sizeof(txFileShort) - 1] = 0;
  for (char* p = txFileShort; *p; ++p) {
    if ((uint8_t)*p < 0x20 || (uint8_t)*p >= 0x7F) *p = '_';
  }
}

// Колбэк TJpg_Decoder: пиксели RGB565 -> sstvRgb. Изображение вписывается
// целиком в 160x120 (по пропорциям), без центрального кропа: каждый исходный
// пиксель заполняет свой диапазон целевых (nearest-neighbor при уменьшении).
static bool jpegOutput(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t* bitmap) {
  for (uint16_t j = 0; j < h; ++j) {
    const int sy = y + j;
    if (sy < 0 || sy >= (int)decH) continue;
    int py0 = (int)((uint32_t)sy * imgH / decH);
    int py1 = (int)((uint32_t)(sy + 1) * imgH / decH);
    if (py1 <= py0) py1 = py0 + 1;
    if (py1 > (int)imgH) py1 = (int)imgH;
    for (uint16_t i = 0; i < w; ++i) {
      const int sx = x + i;
      if (sx < 0 || sx >= (int)decW) continue;
      int px0 = (int)((uint32_t)sx * imgW / decW);
      int px1 = (int)((uint32_t)(sx + 1) * imgW / decW);
      if (px1 <= px0) px1 = px0 + 1;
      if (px1 > (int)imgW) px1 = (int)imgW;
      const uint16_t p = bitmap[j * w + i];
      for (int py = py0; py < py1; ++py) {
        uint16_t* row = sstvRgb + (uint32_t)py * imgW;
        for (int px = px0; px < px1; ++px) row[px] = p;
      }
    }
  }
  return true;
}

static inline uint8_t rgbR(uint16_t p) { return (uint8_t)(((p >> 11) & 0x1F) * 255 / 31); }
static inline uint8_t rgbG(uint16_t p) { return (uint8_t)(((p >> 5) & 0x3F) * 255 / 63); }
static inline uint8_t rgbB(uint16_t p) { return (uint8_t)((p & 0x1F) * 255 / 31); }


// Масштаб декодирования: мелкие картинки читаем целиком, крупные — с прореживанием,
// чтобы после масштаба ширина была 160..640 px (иначе превью 160x90 станет 20x11).
static uint8_t pickJpegScale(const char* path) {
  uint16_t w = 0, h = 0;
  if (TJpgDec.getSdJpgSize(&w, &h, path) != JDR_OK || w == 0) return 8;
  uint8_t s = 1;
  while (s < 8 && (w / s > 640 || h / s > 480)) s *= 2;
  return s;
}

static bool loadJpegImage(const char* path, uint8_t scale) {
  uint16_t w = 0, h = 0;
  if (TJpgDec.getSdJpgSize(&w, &h, path) != JDR_OK || w == 0 || h == 0) return false;
  const uint16_t sw = (uint16_t)(w / scale);
  const uint16_t sh = (uint16_t)(h / scale);
  if (sw == 0 || sh == 0) return false;
  // Вписываем картинку целиком в 160x120 с сохранением пропорций.
  // Раньше брался центральный кроп 160x120 — на фото обрезались края.
  uint32_t tw = 160;
  uint32_t th = (uint32_t)sh * 160u / sw;
  if (th > 120u) {
    th = 120u;
    tw = (uint32_t)sw * 120u / sh;
  }
  if (tw < 1) tw = 1;
  if (th < 1) th = 1;
  imgW = (uint16_t)tw;
  imgH = (uint16_t)th;
  decW = sw;
  decH = sh;
  logLine("[JPEG] %ux%u /%u -> %ux%u fit (decode %ux%u)", w, h, (unsigned)scale,
          imgW, imgH, decW, decH);
  imgValid = false;
  memset(sstvRgb, 0, sizeof(sstvRgb));
  TJpgDec.setJpgScale(scale);
  TJpgDec.setSwapBytes(false);
  TJpgDec.setCallback(jpegOutput);
  const JRESULT rc = TJpgDec.drawSdJpg(0, 0, path);
  if (rc == JDR_OK) {
    imgValid = true;
    imgFromFile = true;
  }
  return rc == JDR_OK;
}

static void prepareFit() {
  fitW = 320;
  fitH = (int)((uint32_t)imgH * 320u / imgW);
  if (fitH > 256) {
    fitH = 256;
    fitW = (int)((uint32_t)imgW * 256u / imgH);
  }
  fitX = (320 - fitW) / 2;
  fitY = (256 - fitH) / 2;
}

// Билинейная выборка: картинка 160x120 растягивается в 320x240 плавно,
// а не квадратами (для Robot/Martin разница заметна).
static inline uint16_t sampleRgb(int x, int y) {
  if (x < fitX || y < fitY || x >= fitX + fitW || y >= fitY + fitH) return 0;
  const int dx = x - fitX, dy = y - fitY;
  if (imgW < 2 || imgH < 2 || fitW < 2 || fitH < 2) {
    return sstvRgb[((dy * imgH) / (fitH ? fitH : 1)) * imgW + ((dx * imgW) / (fitW ? fitW : 1))];
  }
  const uint32_t u = (uint32_t)dx * (uint32_t)(imgW - 1) * 256u / (uint32_t)(fitW - 1);
  const uint32_t v = (uint32_t)dy * (uint32_t)(imgH - 1) * 256u / (uint32_t)(fitH - 1);
  const int x0 = (int)(u >> 8), y0 = (int)(v >> 8);
  const int x1 = (x0 + 1 < imgW) ? x0 + 1 : x0;
  const int y1 = (y0 + 1 < imgH) ? y0 + 1 : y0;
  const uint32_t ax = u & 0xFF, ay = v & 0xFF;
  const uint16_t p00 = sstvRgb[y0 * imgW + x0];
  const uint16_t p10 = sstvRgb[y0 * imgW + x1];
  const uint16_t p01 = sstvRgb[y1 * imgW + x0];
  const uint16_t p11 = sstvRgb[y1 * imgW + x1];
  const uint32_t w00 = (256 - ax) * (256 - ay);
  const uint32_t w10 = ax * (256 - ay);
  const uint32_t w01 = (256 - ax) * ay;
  const uint32_t w11 = ax * ay;
  const int r = (int)((rgbR(p00) * w00 + rgbR(p10) * w10 + rgbR(p01) * w01 + rgbR(p11) * w11) >> 16);
  const int g = (int)((rgbG(p00) * w00 + rgbG(p10) * w10 + rgbG(p01) * w01 + rgbG(p11) * w11) >> 16);
  const int b = (int)((rgbB(p00) * w00 + rgbB(p10) * w10 + rgbB(p01) * w01 + rgbB(p11) * w11) >> 16);
  return (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
}

static inline uint8_t lumaOf(uint16_t p) {
  return (uint8_t)((rgbR(p) * 77u + rgbG(p) * 150u + rgbB(p) * 29u) >> 8);
}

static inline uint8_t channelOf(uint16_t p, uint8_t ch) {
  switch (ch) {
    case 0: return rgbR(p);
    case 1: return rgbG(p);
    default: return rgbB(p);
  }
}

static void sstvTone(uint16_t hz) {
  const uint32_t reg = 16000000UL / hz;      // 32e6 / (2*f)
  rfWrite(0x02, (uint8_t)((reg >> 8) & 0xFF));
  rfWrite(0x03, (uint8_t)(reg & 0xFF));
}

// Ждём абсолютный дедлайн sstvClock. FIFO кормим в начале паузы (а не посреди
// неё), чтобы SPI-запись не сдвигала фронт тона; watchdog кормим только на
// длинных постоянных тонах (sync/porch), где сдвиг не влияет на пиксели.
static void waitClock() {
  const uint32_t now = micros();
  if (now - sstvLastFeed > 800) {
    rfWrite(0x00, 0x55);
    sstvLastFeed = now;
  }
  while ((int32_t)(micros() - sstvClock) < 0) {
    const int32_t left = (int32_t)(sstvClock - micros());
    if (left > 3000 && (millis() - sstvLastYield) > 4000) {
      sstvLastYield = millis();
      vTaskDelay(1);
    }
  }
}

static void toneWait(uint16_t hz, uint32_t us) {
  sstvTone(hz);
  sstvClock += us;
  waitClock();
}

static void sstvStart() {
  modemBegin();
  rfWrite(0x04, 0x00);
  rfWrite(0x05, 0x27);                       // Fdev 2400 Гц
  rfWrite(0x39, 0x00);                       // continuous mode
  rfWrite(0x01, 0x0B);                       // TX
  for (uint8_t i = 0; i < 64; ++i) rfWrite(0x00, 0x55);
  sstvClock = micros();
  sstvLastFeed = sstvClock;
  sstvLastYield = millis();
  logLine("[SSTV] start: opmode=0x%02X ver=0x%02X",
          (unsigned)rfRead(0x01), (unsigned)rfRead(0x42));
}

static void sstvStop() {
  rfWrite(0x01, 0x09);
  modemBegin();
}

// VIS-заголовок: 300/10/300/30 мс, 7 бит по 30 мс, чётность, стоп.
static void sstvVis(uint8_t code) {
  toneWait(1900, 300000);
  toneWait(1200, 10000);
  toneWait(1900, 300000);
  toneWait(1200, 30000);
  uint8_t ones = 0;
  for (uint8_t i = 0; i < 7; ++i) {
    const bool bit = ((code >> i) & 1u) != 0;
    ones = (uint8_t)(ones + (bit ? 1 : 0));
    toneWait(bit ? 1300 : 1100, 30000);
  }
  toneWait((ones & 1u) ? 1100 : 1300, 30000);   // чётность
  toneWait(1200, 30000);
}

static void makeTestImage() {
  imgW = 160;
  imgH = 120;
  imgValid = true;
  imgFromFile = false;
  // Верх — восемь цветных полос, низ — градиент серого.
  static const uint16_t bars[8] = {
    0xFFFF, 0xFFE0, 0x07FF, 0x07E0, 0xF81F, 0xF800, 0x001F, 0x0000
  };
  for (int y = 0; y < 120; ++y) {
    for (int x = 0; x < 160; ++x) {
      uint16_t p;
      if (y < 80) {
        p = bars[x / 20];
      } else {
        const uint8_t g = (uint8_t)((x * 255) / 159);
        p = (uint16_t)(((g >> 3) << 11) | ((g >> 2) << 5) | (g >> 3));
      }
      sstvRgb[y * 160 + x] = p;
    }
  }
}

static void doToneStairs() {
  logLine("[STAIR] 1500..2300 Hz, 1 s each");
  sstvStart();
  for (uint16_t f = 1500; f <= 2300; f += 100) {
    logLine("[STAIR] %u Hz", (unsigned)f);
    toneWait(f, 1000000);
  }
  sstvStop();
  logLine("[STAIR] done");
}

// Строка канала R/G/B: 320 пикселей за chanUs.
static void sstvScanChannel(int yNorm, uint32_t chanUs, uint8_t ch) {
  const uint32_t start = sstvClock;
  for (int x = 0; x < 320; ++x) {
    const uint8_t v = channelOf(sampleRgb(x, yNorm), ch);
    sstvTone((uint16_t)(1500 + (uint16_t)v * 800u / 255u));
    sstvClock = start + (uint32_t)((uint64_t)(x + 1) * chanUs / 320u);
    waitClock();
  }
}

// Строка яркости Y (Robot): 320 пикселей.
static void sstvScanY(int yNorm, uint32_t chanUs) {
  const uint32_t start = sstvClock;
  for (int x = 0; x < 320; ++x) {
    const uint8_t v = lumaOf(sampleRgb(x, yNorm));
    sstvTone((uint16_t)(1500 + (uint16_t)v * 800u / 255u));
    sstvClock = start + (uint32_t)((uint64_t)(x + 1) * chanUs / 320u);
    waitClock();
  }
}

// Цветовая строка Robot: 160 пикселей R-Y (ch=0) или B-Y (ch=1).
// yNormB >= 0 — усреднить хрому по двум строкам пары (Robot 36).
static void sstvChroma(int yNormA, int yNormB, uint32_t chanUs, uint8_t ch) {
  const uint32_t start = sstvClock;
  for (int x = 0; x < 160; ++x) {
    uint16_t p = sampleRgb(x * 2, yNormA);
    if (yNormB >= 0) {
      const uint16_t p2 = sampleRgb(x * 2, yNormB);
      const int r = (rgbR(p) + rgbR(p2)) / 2;
      const int g = (rgbG(p) + rgbG(p2)) / 2;
      const int b = (rgbB(p) + rgbB(p2)) / 2;
      p = (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
    }
    const int lum = (int)lumaOf(p);
    const int c = (ch == 0) ? (int)rgbR(p) : (int)rgbB(p);
    int v = 128 + (c - lum) * (ch == 0 ? 182 : 144) / 256;
    if (v < 0) v = 0;
    if (v > 255) v = 255;
    sstvTone((uint16_t)(1500 + (uint16_t)v * 800u / 255u));
    sstvClock = start + (uint32_t)((uint64_t)(x + 1) * chanUs / 160u);
    waitClock();
  }
}

static void doSstvMode() {
  const SstvMode& m = kModes[cfgProto < kModeCount ? cfgProto : 0];
  if (!imgValid) makeTestImage();
  prepareFit();
  logLine("[SSTV] %s (VIS %u), image %ux%u -> %dx%d, lines %u",
          m.name, (unsigned)m.vis, imgW, imgH, fitW, fitH, (unsigned)m.lines);
  snprintf(txLabel, sizeof(txLabel), "SSTV %s", m.name);
  setTxFileLabel(imgFromFile ? txFileName : String("test pattern"));
  sstvStart();
  sstvVis(m.vis);
  txActive = true;
  txKind = 0;
  txLines = m.lines;
  txLine = 0;
  txPercent = 0;
  for (uint16_t y = 0; y < m.lines; ++y) {
    const int yNorm = (int)((uint32_t)y * 256u / m.lines);
    toneWait(1200, m.syncUs);
    toneWait(1500, m.porchUs);
    if (m.kind == SSTV_RGB) {
      static const uint8_t kOrder[3] = {1, 2, 0};    // G, B, R
      for (uint8_t i = 0; i < 3; ++i) {
        sstvScanChannel(yNorm, m.chanUs, kOrder[i]);
        if (i < 2) toneWait(1500, m.sepUs);
      }
    } else {
      sstvScanY(yNorm, m.chanUs);
      if (m.kind == SSTV_ROBOT72) {
        // Y, 1500-маркер, 1900-порог, R-Y, 2300-маркер, 1900-порог, B-Y
        toneWait(1500, m.sepUs);
        toneWait(1900, m.porch2Us);
        sstvChroma(yNorm, -1, m.chromaUs, 0);
        toneWait(2300, m.sepUs);
        toneWait(1900, m.porch2Us);
        sstvChroma(yNorm, -1, m.chromaUs, 1);
      } else {
        // Robot 36: чётная строка пары — R-Y (маркер 1500), нечётная — B-Y (2300).
        const uint16_t row0 = (y & 1u) ? (uint16_t)(y - 1) : (uint16_t)y;
        const int ya = (int)((uint32_t)row0 * 256u / m.lines);
        const int yb = (int)((uint32_t)(row0 + 1) * 256u / m.lines);
        const uint8_t ch = (uint8_t)(y & 1u);
        toneWait(ch ? 2300 : 1500, m.sepUs);
        toneWait(1900, m.porch2Us);
        sstvChroma(ya, yb, m.chromaUs, ch);
      }
    }
    txLine = (uint16_t)(y + 1);
    txPercent = (uint8_t)((uint32_t)(y + 1) * 100u / m.lines);
    if (y == 0) logLine("[SSTV] after line0 opmode=0x%02X", (unsigned)rfRead(0x01));
    if ((y & 31) == 0) logLine("[SSTV] line %u/%u", y, (unsigned)m.lines);
  }
  sstvStop();
  txActive = false;
  txPercent = 100;
  logLine("[SSTV] done");
}

static void doTxFile();

static String findFirstJpeg() {
  if (!sdReady) return "";
  File root = SD.open("/");
  if (!root) return "";
  String found = "";
  for (File f = root.openNextFile(); f; f = root.openNextFile()) {
    String n = String(f.name());
    String lower = n;
    lower.toLowerCase();
    if (!f.isDirectory() && (lower.endsWith(".jpg") || lower.endsWith(".jpeg"))) {
      found = n.startsWith("/") ? n : ("/" + n);
      f.close();
      break;
    }
    f.close();
  }
  root.close();
  return found;
}

static void doTxFirstJpeg() {
  txFileName = findFirstJpeg();
  if (txFileName.length() == 0) { logLine("[TX] no JPEG on SD"); return; }
  logLine("[TX] picked %s", txFileName.c_str());
  doTxFile();
}

static void doTxFile() {  if (!sdReady) { logLine("[TX] SD not mounted"); return; }
  if (txFileName.length() == 0) { logLine("[TX] no file selected"); return; }
  String path = txFileName;
  if (!path.startsWith("/")) path = "/" + path;
  File f = SD.open(path, FILE_READ);
  if (!f) { logLine("[TX] open failed: %s", path.c_str()); return; }
  const size_t sz = f.size();
  f.close();
  if (sz < 200) { logLine("[TX] file too small: %u B", (unsigned)sz); return; }
  logLine("[TX] %s, %u B", path.c_str(), (unsigned)sz);
  if (!loadJpegImage(path.c_str(), pickJpegScale(path.c_str()))) { logLine("[TX] JPEG decode failed"); return; }
  doSstvMode();
}

static void doJpegThenCarrier() {
  txFileName = findFirstJpeg();
  if (txFileName.length() == 0) { logLine("[TX] no JPEG on SD"); return; }
  if (!loadJpegImage(txFileName.c_str(), pickJpegScale(txFileName.c_str()))) { logLine("[TX] decode failed"); return; }
  logLine("[TX] decoded %ux%u, now carrier (no SSTV)", imgW, imgH);
  doCarrier(10);
}

// ---------------------------------------------------------------------------
// Тональная передача звука: мгновенная частота следует за звуковой волной.
// 8 кГц обновлений -> демодулируется обычной NFM-станцией как звук.
// ---------------------------------------------------------------------------
static inline uint16_t audioToneFromSample(int s) {   // s: -128..127
  int hz = 1900 + s * 250 / 128;
  if (hz < 1500) hz = 1500;
  if (hz > 2300) hz = 2300;
  return (uint16_t)hz;
}

// Тестовая мелодия (простая гамма-фраза, не чужая музыка).
static void doAudioMelody() {
  struct Note { uint16_t hz; uint16_t ms; };
  static const Note tune[] = {
    {523, 350}, {587, 350}, {659, 350}, {523, 350},
    {659, 350}, {698, 350}, {784, 700},
    {659, 350}, {698, 350}, {784, 350}, {880, 700},
    {784, 350}, {698, 350}, {659, 350}, {523, 700},
  };
  const uint8_t count = sizeof(tune) / sizeof(tune[0]);
  uint32_t totalSamples = 0;
  for (uint8_t n = 0; n < count; ++n) totalSamples += (uint32_t)tune[n].ms * 8u;
  logLine("[AUD] melody, %u notes", (unsigned)count);
  strncpy(txLabel, "Melody", sizeof(txLabel));
  txLabel[sizeof(txLabel) - 1] = 0;
  strncpy(txFileShort, "built-in", sizeof(txFileShort));
  txFileShort[sizeof(txFileShort) - 1] = 0;
  sstvStart();
  txActive = true;
  txKind = 1;
  txRate = 8000;
  txLines = totalSamples;
  txLine = 0;
  txPercent = 0;
  const float twoPi = 6.28318530718f;
  uint32_t played = 0;
  for (uint8_t n = 0; n < count; ++n) {
    const uint32_t samples = (uint32_t)tune[n].ms * 8u;   // 8 кГц
    float phase = 0.0f;
    for (uint32_t i = 0; i < samples; ++i) {
      phase += twoPi * (float)tune[n].hz / 8000.0f;
      if (phase >= twoPi) phase -= twoPi;
      const int amp = (int)(110.0f * sinf(phase));
      sstvTone(audioToneFromSample(amp));
      sstvClock += 125;                                   // 8 кГц
      waitClock();
      if ((i & 63u) == 0) {
        txLine = played + i;
        txPercent = (uint8_t)((uint64_t)(played + i) * 100u / totalSamples);
      }
    }
    played += samples;
  }
  sstvStop();
  txActive = false;
  txPercent = 100;
  txLine = totalSamples;
  logLine("[AUD] melody done");
}

static void doAudioWav() {
  String path = "";
  if (txWavName.length()) {
    path = txWavName;
    if (!path.startsWith("/")) path = "/" + path;
    File f = SD.open(path, FILE_READ);
    if (!f) {
      logLine("[AUD] cannot open %s", path.c_str());
      path = "";
    } else {
      f.close();
    }
  }
  if (path.length() == 0 && sdReady) {
    File root = SD.open("/");
    if (root) {
      for (File f = root.openNextFile(); f; f = root.openNextFile()) {
        String n = String(f.name());
        String lower = n;
        lower.toLowerCase();
        if (!f.isDirectory() && lower.endsWith(".wav")) {
          path = n.startsWith("/") ? n : ("/" + n);
          f.close();
          break;
        }
        f.close();
      }
      root.close();
    }
  }
  if (path.length() == 0) { logLine("[AUD] no WAV on SD"); return; }
  File f = SD.open(path, FILE_READ);
  if (!f) { logLine("[AUD] open failed: %s", path.c_str()); return; }
  uint8_t hdr[44];
  if (f.read(hdr, 44) != 44 || memcmp(hdr, "RIFF", 4) != 0 || memcmp(hdr + 8, "WAVE", 4) != 0) {
    logLine("[AUD] not a WAV: %s", path.c_str());
    f.close();
    return;
  }
  const uint16_t channels = (uint16_t)(hdr[22] | (hdr[23] << 8));
  const uint32_t rate = (uint32_t)hdr[24] | ((uint32_t)hdr[25] << 8) |
                        ((uint32_t)hdr[26] << 16) | ((uint32_t)hdr[27] << 24);
  const uint16_t bits = (uint16_t)(hdr[34] | (hdr[35] << 8));
  logLine("[AUD] %s: %u Hz, %u ch, %u bit", path.c_str(), (unsigned)rate,
          (unsigned)channels, (unsigned)bits);
  if (channels < 1 || channels > 2 || (bits != 8 && bits != 16)) {
    logLine("[AUD] unsupported format");
    f.close();
    return;
  }
  const uint8_t bytesPer = (uint8_t)(bits / 8);
  const uint16_t frame = (uint16_t)(bytesPer * channels);
  const uint32_t kPlayRate = 4000;               // 4 кГц: буфер вдвое меньше
  uint8_t skip = (uint8_t)(rate / kPlayRate);
  if (skip == 0) skip = 1;

  // ВАЖНО: SD нельзя трогать во время передачи (SCK делит линию с RST радио),
  // поэтому сначала читаем и сжимаем звук в память, потом передаём.
  const uint32_t totalFrames = (uint32_t)((f.size() - 44) / frame);
  uint32_t outFrames = totalFrames / skip;
  if (outFrames > 96000u) outFrames = 96000u;      // не больше 24 секунд при 4 кГц
  uint8_t* pcm = (uint8_t*)malloc(outFrames);
  if (!pcm) {
    logLine("[AUD] no memory for %u samples", (unsigned)outFrames);
    f.close();
    return;
  }
  uint32_t n = 0, idx = 0;
  uint8_t buf[256];
  while (n < outFrames && f.available()) {
    const int got = f.read(buf, sizeof(buf) - (sizeof(buf) % frame));
    if (got <= 0) break;
    for (int i = 0; i + frame <= got && n < outFrames; i += frame) {
      if ((idx++ % skip) != 0) continue;
      int s;
      if (bits == 8) {
        s = (int)buf[i] - 128;
        if (channels == 2) s = (s + (int)buf[i + 1] - 128) / 2;   // стерео -> моно
      } else {
        const int16_t v = (int16_t)(buf[i] | (buf[i + 1] << 8));
        s = v / 256;
        if (channels == 2) {
          const int16_t vr = (int16_t)(buf[i + 2] | (buf[i + 3] << 8));
          s = (s + vr / 256) / 2;                                 // стерео -> моно
        }
      }
      pcm[n++] = (uint8_t)(s + 128);
    }
  }
  f.close();
  uint8_t peak = 0;
  for (uint32_t i = 0; i < n; ++i) {
    int d = (int)pcm[i] - 128;
    if (d < 0) d = -d;
    if (d > peak) peak = d;
  }
  // Нормализация: растягиваем до ±120, иначе девиация слишком мала и слышен тон.
  if (peak > 0) {
    uint32_t gain = (120u * 256u) / peak;
    if (gain > 4u * 256u) gain = 4u * 256u;
    for (uint32_t i = 0; i < n; ++i) {
      int d = (((int)pcm[i] - 128) * (int)gain) / 256;
      if (d > 127) d = 127;
      if (d < -128) d = -128;
      pcm[i] = (uint8_t)(d + 128);
    }
  }
  logLine("[AUD] loaded %u samples (%.1f s), peak=%u (normalized)",
          (unsigned)n, n / (float)kPlayRate, (unsigned)peak);

  snprintf(txLabel, sizeof(txLabel), "WAV %u Hz", (unsigned)rate);
  setTxFileLabel(path);
  sstvStart();
  txActive = true;
  txKind = 1;
  txRate = (uint16_t)kPlayRate;
  txLines = n;
  txLine = 0;
  txPercent = 0;
  for (uint32_t i = 0; i < n; ++i) {
    sstvTone(audioToneFromSample((int)pcm[i] - 128));
    sstvClock += (1000000UL / kPlayRate);
    waitClock();
    if ((i & 63u) == 0) {
      txLine = i;
      txPercent = (uint8_t)((uint64_t)i * 100u / n);
    }
  }
  sstvStop();
  txActive = false;
  txPercent = 100;
  txLine = n;
  free(pcm);
  logLine("[AUD] wav done, %u frames", (unsigned)n);
}

// Жёсткое восстановление радио: импульс на линии, которая делится с SD
// (GPIO14), и полная переинициализация. Помогает, если чип «залип» после
// обращений к карте и не входит в TX.
static void radioHardRecover() {
  sdSPI.end();
  pinMode(SD_SCK, OUTPUT);
  digitalWrite(SD_SCK, LOW);
  delay(3);
  digitalWrite(SD_SCK, HIGH);
  delay(5);
  sdSPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  sdReady = SD.begin(SD_CS, sdSPI, 40000000);
  modemBegin();
  logLine("[RF] hard recover: sd=%d ver=0x%02X opmode=0x%02X",
          (int)sdReady, (unsigned)rfRead(0x42), (unsigned)rfRead(0x01));
}

// Перезагрузка платы (например, чтобы применить новые настройки).
static void enterBootloaderMode() {
  logLine("[SYS] reboot");
  Serial.flush();
  delay(120);
  esp_restart();
}

static void doPacket(bool g3ruh) {
  static uint8_t frame[160];
  static uint8_t bits[1400];
  const String hdrStr = cfgHeader;      // снимок: веб-поток может менять настройки
  const String txtStr = cfgText;
  const char* hdr = hdrStr.c_str();
  const char* txt = txtStr.c_str();

  const size_t flen = aprs::buildUiFrame(frame, sizeof(frame), hdr,
                                         (const uint8_t*)txt, strlen(txt));
  if (flen == 0) { logLine("[TX] frame build failed: bad header '%s'", hdr); return; }

  const size_t nbits = aprs::makePacketBits(frame, flen, bits, sizeof(bits), g3ruh);
  if (nbits == 0) { logLine("[TX] bit pack failed"); return; }

  const uint32_t t0 = millis();
  if (g3ruh) modem.sendFsk9600(bits, nbits);
  else       modem.sendAfsk1200(bits, nbits);
  modem.idle();
  logLine("[TX] %s: %u B, %u bits, %lu ms", g3ruh ? "G3RUH 9600" : "AFSK 1200",
          (unsigned)flen, (unsigned)nbits, (unsigned long)(millis() - t0));
}

// ---------------------------------------------------------------------------
// Цифровая передача изображения: JPEG режется на кадры AX.25 UI.
// Кадр: "!IMG <id8> <total> <idx> <base64 от 128 B>" — приёмник склеивает по idx.
// Файл читается в память целиком: SD во время TX сбрасывает радио (GPIO14).
// ---------------------------------------------------------------------------
static const char kB64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

static size_t b64Encode(const uint8_t* in, size_t len, char* out) {
  size_t o = 0;
  for (size_t i = 0; i < len; i += 3) {
    const uint32_t b0 = in[i];
    const uint32_t b1 = (i + 1 < len) ? in[i + 1] : 0;
    const uint32_t b2 = (i + 2 < len) ? in[i + 2] : 0;
    const uint32_t v = (b0 << 16) | (b1 << 8) | b2;
    out[o++] = kB64[(v >> 18) & 63];
    out[o++] = kB64[(v >> 12) & 63];
    out[o++] = (i + 1 < len) ? kB64[(v >> 6) & 63] : '=';
    out[o++] = (i + 2 < len) ? kB64[v & 63] : '=';
  }
  out[o] = 0;
  return o;
}

static void doImageTx(bool g3ruh) {
  if (!sdReady) { logLine("[IMG] SD not mounted"); return; }
  String path = txFileName;
  if (!path.startsWith("/")) path = "/" + path;
  File f = SD.open(path, FILE_READ);
  if (!f) { logLine("[IMG] open failed: %s", path.c_str()); return; }
  const size_t sz = f.size();
  const size_t kMax = 32768;
  if (sz < 8 || sz > kMax) {
    logLine("[IMG] %s: %u B; digital mode takes 8..%u B (prepare a smaller JPEG)",
            path.c_str(), (unsigned)sz, (unsigned)kMax);
    f.close();
    return;
  }
  uint8_t* buf = (uint8_t*)malloc(sz);
  if (!buf) { logLine("[IMG] no memory for %u B", (unsigned)sz); f.close(); return; }
  const size_t got = f.read(buf, sz);
  f.close();
  if (got != sz) { logLine("[IMG] read %u/%u B", (unsigned)got, (unsigned)sz); free(buf); return; }

  const uint16_t kChunk = 128;
  const uint16_t total = (uint16_t)((sz + kChunk - 1) / kChunk);
  const uint16_t id = (uint16_t)(micros() ^ millis());
  logLine("[IMG] %s, %u B -> %u frames, %s", path.c_str(), (unsigned)sz,
          (unsigned)total, g3ruh ? "G3RUH 9600" : "AFSK 1200");

  snprintf(txLabel, sizeof(txLabel), g3ruh ? "DIGI G3RUH 9600" : "DIGI AFSK 1200");
  setTxFileLabel(path);
  modemBegin();
  txActive = true;
  txKind = 2;
  txLines = total;
  txLine = 0;
  txPercent = 0;

  static uint8_t frame[256];
  static uint8_t bits[2600];
  char info[224];
  char b64[200];
  uint16_t sent = 0;
  const uint32_t t0 = millis();
  for (uint16_t i = 0; i < total; ++i) {
    const size_t off = (size_t)i * kChunk;
    const size_t len = (sz - off > kChunk) ? kChunk : (sz - off);
    b64Encode(buf + off, len, b64);
    snprintf(info, sizeof(info), "!IMG %04X %u %u %s", (unsigned)id,
             (unsigned)total, (unsigned)i, b64);
    const size_t flen = aprs::buildUiFrame(frame, sizeof(frame), cfgHeader.c_str(),
                                           (const uint8_t*)info, strlen(info));
    if (flen == 0) { logLine("[IMG] frame %u: bad header", (unsigned)i); break; }
    const size_t nbits = aprs::makePacketBits(frame, flen, bits, sizeof(bits), g3ruh);
    if (nbits == 0) { logLine("[IMG] frame %u: bit pack failed", (unsigned)i); break; }
    if (g3ruh) modem.sendFsk9600(bits, nbits);
    else       modem.sendAfsk1200(bits, nbits);
    modem.idle();
    ++sent;
    txLine = (uint32_t)(i + 1);
    txPercent = (uint8_t)((uint32_t)(i + 1) * 100u / total);
    if ((i & 7u) == 0) vTaskDelay(0);
  }
  free(buf);
  txActive = false;
  txPercent = 100;
  logLine("[IMG] done, %u/%u frames, %lu ms", (unsigned)sent, (unsigned)total,
          (unsigned long)(millis() - t0));
}

static void doInfo() {
  logLine("[HW] chip=0x%02X sd=%d(%u MB) heap=%u maxblk=%u opmode=0x%02X",
          chipVersion, (int)sdReady,
          sdReady ? (unsigned)(SD.totalBytes() / (1024ULL * 1024ULL)) : 0u,
          (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap(),
          (unsigned)rfRead(0x01));
  logLine("[HW] stack_hwm=%u uptime=%lu s ap=%d",
          (unsigned)uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t),
          (unsigned long)(millis() / 1000), (int)apRunning);
}

static void doRegs() {
  const uint8_t regs[] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
                          0x09, 0x0A, 0x0B, 0x37, 0x39, 0x42};
  String s;
  for (uint8_t r : regs) {
    char b[10];
    snprintf(b, sizeof(b), "%02X=%02X ", r, rfRead(r));
    s += b;
  }
  logLine("[REG] %s", s.c_str());
}

static void doSelfTest() {
  const bool ok = aprs::selfTest(false);
  logLine("[APRS] self-test %s", ok ? "PASSED" : "FAILED");
}

static void doHttpSelfTest() {
  if (!apRunning) { logLine("[WEB] AP is off"); return; }
  HTTPClient http;
  http.setTimeout(3000);
  if (!http.begin("http://192.168.4.1/api/status")) {
    logLine("[WEB] begin() failed");
    return;
  }
  const int code = http.GET();
  const String body = http.getString();
  http.end();
  logLine("[WEB] GET /api/status -> %d, %u bytes", code, (unsigned)body.length());
}

// ---------------------------------------------------------------------------
// Профиль передачи без Wi-Fi
// ---------------------------------------------------------------------------
static void apStop() {
  if (!apRunning) return;
  WiFi.softAPdisconnect(true);
  apRunning = false;
  delay(40);
}

static void apStart() {
  if (apRunning) return;
  // Не сбрасываем STA-подключение к домашнему роутеру: при AP_STA оно должно
  // пережить «тихую» передачу (иначе IP в домашней сети теряется после TX).
  WiFi.mode(cfgStaSsid.length() ? WIFI_AP_STA : WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);
  apRunning = true;
  delay(40);
}

// ---------------------------------------------------------------------------
// Маяк: периодическая трансляция выбранных изображений
//   bcnMode: 0 — SSTV (аналог), 1 — цифра AFSK 1200, 2 — цифра G3RUH 9600
// ---------------------------------------------------------------------------
enum JobId : uint8_t {
  JOB_NONE = 0, JOB_INFO, JOB_REGS, JOB_SELFTEST, JOB_CARRIER, JOB_PLL,
  JOB_AFSK, JOB_G3RUH, JOB_BEACON, JOB_REINIT, JOB_SDLIST, JOB_HTTPTEST,
  JOB_SLOW, JOB_SHIFT, JOB_MODTONE, JOB_LOW, JOB_TONES, JOB_STAIR, JOB_MARTIN, JOB_TXFILE,
  JOB_MELODY, JOB_WAV, JOB_WAVFILE, JOB_TXIMG
};

static volatile uint8_t pendingJob = JOB_NONE;
static volatile uint8_t currentJob = JOB_NONE;   // что выполняется прямо сейчас
static uint32_t pendingJobAt = 0;
static volatile bool jobBusy = false;
static volatile uint32_t bootAt = 0;

static bool     beaconOn = false;
static bool     bcnAuto   = false;             // запускать маяк после включения питания
static uint16_t bcnMin   = 10;              // минут между трансляциями
static uint8_t  bcnMode  = 0;
static String   bcnList;                    // "/a.jpg|/b.jpg" — выбранные файлы
static volatile uint8_t  bcnIdx     = 0;
static volatile uint32_t bcnNextAt  = 0;
static volatile bool     bcnNow     = false;
static volatile bool     bcnActive  = false;   // сейчас идёт маяковая передача
static volatile bool     bcnG3ruh   = false;   // цифра: 9600 (иначе AFSK 1200)

static uint16_t bcnCount() {
  if (!bcnList.length()) return 0;
  uint16_t n = 1;
  for (size_t i = 0; i < bcnList.length(); ++i) if (bcnList[i] == '|') ++n;
  return n;
}

static String bcnName(uint16_t idx) {
  uint16_t n = 0;
  size_t start = 0;
  for (size_t i = 0; i <= bcnList.length(); ++i) {
    if (i == bcnList.length() || bcnList[i] == '|') {
      if (n == idx) return bcnList.substring(start, i);
      ++n;
      start = i + 1;
    }
  }
  return "";
}

static void bcnSchedule() {
  bcnNextAt = millis() + (uint32_t)bcnMin * 60000UL;
}

static uint32_t bcnNextSeconds() {
  if (!beaconOn) return 0;
  const int32_t d = (int32_t)(bcnNextAt - millis());
  return d > 0 ? (uint32_t)(d / 1000) : 0;
}

static void beaconToggle() {
  beaconOn = !beaconOn;
  prefs.putBool("bcnEn", beaconOn);
  bcnIdx = 0;
  bcnSchedule();
  logLine("[BCN] %s, %u min, %s", beaconOn ? "ON" : "OFF", (unsigned)bcnMin,
          bcnMode == 0 ? "SSTV" : (bcnMode == 1 ? "AFSK 1200" : "G3RUH 9600"));
  statusLine = beaconOn ? "beacon ON" : "ready";
}

// Ставит в очередь следующее изображение маяка.
static void beaconTick() {
  if (jobBusy || pendingJob != JOB_NONE) return;
  // «Передать сейчас» должно работать и при выключенном маяке.
  if (!beaconOn && !bcnNow) return;
  if (bcnCount() == 0) { bcnNow = false; return; }
  if (!bcnNow && (int32_t)(millis() - bcnNextAt) < 0) return;
  bcnNow = false;
  const String name = bcnName(bcnIdx);
  if (name.length() == 0) return;
  bcnIdx = (uint8_t)((bcnIdx + 1) % bcnCount());
  txFileName = name;
  bcnG3ruh = (bcnMode == 2);
  bcnActive = true;
  pendingJob = (bcnMode == 0) ? JOB_TXFILE : JOB_TXIMG;
  pendingJobAt = millis();
  logLine("[BCN] queue %s (%s)", name.c_str(),
          bcnMode == 0 ? "SSTV" : (bcnMode == 1 ? "AFSK 1200" : "G3RUH 9600"));
}

// ---------------------------------------------------------------------------
// Очередь заданий
// ---------------------------------------------------------------------------
static const char* jobName(uint8_t j) {
  switch (j) {
    case JOB_INFO: return "info";
    case JOB_REGS: return "regs";
    case JOB_SELFTEST: return "selftest";
    case JOB_CARRIER: return "carrier";
    case JOB_PLL: return "pll";
    case JOB_AFSK: return "afsk";
    case JOB_G3RUH: return "g3ruh";
    case JOB_BEACON: return "beacon";
    case JOB_REINIT: return "reinit";
    case JOB_SDLIST: return "sdlist";
    case JOB_HTTPTEST: return "httptest";
    case JOB_SLOW: return "slowstep";
    case JOB_SHIFT: return "shift";
    case JOB_MODTONE: return "modtone";
    case JOB_LOW: return "lowpll";
    case JOB_TONES: return "bitratetones";
    case JOB_STAIR: return "stairs";
    case JOB_MARTIN: return "martin";
    case JOB_TXFILE: return "txfile";
    case JOB_MELODY: return "melody";
    case JOB_WAV: return "wav";
    case JOB_WAVFILE: return "wavfile";
    case JOB_TXIMG: return "image";
    default: return "none";
  }
}

static void runJob(uint8_t job) {
  jobBusy = true;
  const bool timed = (job == JOB_CARRIER || job == JOB_PLL ||
                      job == JOB_AFSK || job == JOB_G3RUH ||
                      job == JOB_SLOW || job == JOB_SHIFT || job == JOB_MODTONE ||
                      job == JOB_LOW || job == JOB_TONES ||
                      job == JOB_STAIR || job == JOB_MARTIN || job == JOB_TXFILE ||
                      job == JOB_MELODY || job == JOB_WAV || job == JOB_WAVFILE ||
                      job == JOB_TXIMG);
  const bool quiet = timed && cfgQuietTx;
  if (quiet) apStop();

  switch (job) {
    case JOB_INFO:     doInfo(); break;
    case JOB_REGS:     doRegs(); break;
    case JOB_SELFTEST: doSelfTest(); break;
    case JOB_CARRIER:  doCarrier(10); break;
    case JOB_PLL:      doPllSweep(); break;
    case JOB_AFSK:     doPacket(false); break;
    case JOB_G3RUH:    doPacket(true); break;
    case JOB_BEACON:   logLine("[BCN] %s", beaconOn ? "ON" : "OFF"); break;
    case JOB_REINIT:   radioHardRecover(); break;
    case JOB_SDLIST:   logLine("[SD] files: %s", sdJson().c_str()); break;
    case JOB_HTTPTEST: doHttpSelfTest(); break;
    case JOB_SLOW:     doSlowStep(); break;
    case JOB_SHIFT:    doCarrierShift(); break;
    case JOB_MODTONE:  doModTone(); break;
    case JOB_LOW:      doPllLowSweep(); break;
    case JOB_TONES:    doBitrateTones(); break;
    case JOB_STAIR:    doToneStairs(); break;
    case JOB_MARTIN:   doSstvMode(); break;
    case JOB_TXFILE:   doTxFile(); break;
    case JOB_MELODY:   doAudioMelody(); break;
    case JOB_WAV:      doAudioWav(); break;
    case JOB_WAVFILE:  doAudioWav(); break;
    case JOB_TXIMG:    doImageTx(bcnG3ruh); break;
    default: break;
  }

  if (quiet) apStart();
  jobBusy = false;
  if (statusLine.length() == 0) statusLine = "ready";
}

// ---------------------------------------------------------------------------
// HTML
// ---------------------------------------------------------------------------
static const char INDEX_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="ru"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>SSTV/FSK LoRa32</title>
<style>
:root{--bg:#0f1216;--card:#171c22;--fg:#e6edf3;--dim:#8b949e;--acc:#2f81f7;--ok:#3fb950;--bad:#f85149}
*{box-sizing:border-box}
body{margin:0;font:14px/1.45 system-ui,Segoe UI,Roboto,sans-serif;background:var(--bg);color:var(--fg)}
header{display:flex;align-items:center;gap:10px;padding:12px 16px;border-bottom:1px solid #222a33}
header h1{font-size:16px;margin:0;font-weight:600}
.pill{font-size:12px;padding:2px 8px;border-radius:10px;background:#222a33;color:var(--dim)}
.pill.ok{background:#12301c;color:var(--ok)}
.pill.bad{background:#3a1415;color:var(--bad)}
main{max-width:900px;margin:0 auto;padding:14px;display:grid;gap:12px}
.card{background:var(--card);border:1px solid #222a33;border-radius:10px;padding:12px}
.card h2{font-size:13px;text-transform:uppercase;letter-spacing:.06em;color:var(--dim);margin:0 0 10px}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(96px,1fr));gap:8px}
button{background:#1f2630;color:var(--fg);border:1px solid #2b3542;border-radius:8px;padding:9px 10px;font-size:13px;cursor:pointer}
button:hover{background:#26303c}
button.pri{border-color:#2f81f7}
button.danger{border-color:#f85149}
table{width:100%;border-collapse:collapse;font-size:13px}
td{padding:3px 0;color:var(--dim)}td+td{text-align:right;color:var(--fg);font-variant-numeric:tabular-nums}
pre{margin:0;font:12px/1.5 ui-monospace,Consolas,monospace;white-space:pre-wrap;word-break:break-word;color:#c9d1d9;max-height:240px;overflow:auto}
label{display:block;font-size:12px;color:var(--dim);margin:8px 0 4px}
input[type=text]{width:100%;padding:8px;border-radius:8px;border:1px solid #2b3542;background:#0d1117;color:var(--fg)}
input[type=number],input[type=password]{width:100%;padding:8px;border-radius:8px;border:1px solid #2b3542;background:#0d1117;color:var(--fg)}
select{width:100%;padding:8px;border-radius:8px;border:1px solid #2b3542;background:#0d1117;color:var(--fg)}
.row{display:flex;gap:10px;align-items:center;flex-wrap:wrap}
</style></head><body>
<header>
  <h1>SSTV/FSK LoRa32</h1>
  <span id="conn" class="pill">…</span>
  <span id="busy" class="pill">idle</span>
</header>
<main>
  <section class="card"><h2>Состояние</h2>
    <table>
      <tr><td>Прошивка</td><td id="s_fw">—</td></tr>
      <tr><td>SX1278</td><td id="s_chip">—</td></tr>
      <tr><td>SD</td><td id="s_sd">—</td></tr>
      <tr><td>Heap / max block</td><td id="s_heap">—</td></tr>
      <tr><td>Uptime</td><td id="s_up">—</td></tr>
      <tr><td>Режим (RegOpMode)</td><td id="s_opmode">—</td></tr>
      <tr><td>AP</td><td id="s_ap">—</td></tr>
      <tr><td>IP в домашней сети</td><td id="s_staip">—</td></tr>
      <tr><td>Маяк</td><td id="s_bcn">—</td></tr>
    </table>
  </section>

  <section class="card"><h2>Передача</h2>
    <div style="background:#0d1117;border:1px solid #2b3542;border-radius:6px;height:14px;overflow:hidden">
      <div id="bar" style="height:100%;width:0%;background:var(--acc);transition:width .4s"></div>
    </div>
    <div id="txinfo" style="color:var(--dim);font-size:12px;margin-top:6px">idle</div>
  </section>

  <section class="card"><h2>Тесты</h2>
    <div class="grid">
      <button onclick="cmd('info')">Инфо</button>
      <button onclick="cmd('regs')">Регистры</button>
      <button onclick="cmd('selftest')">Self-test</button>
      <button onclick="cmd('httptest')">Web-test</button>
      <button class="pri" onclick="cmd('carrier')">Несущая 10 с</button>
      <button class="pri" onclick="cmd('pll')">PLL sweep</button>
      <button class="pri" onclick="cmd('slowstep')">Медленный ±3к</button>
      <button class="pri" onclick="cmd('shift')">Сдвиг +100к</button>
      <button class="pri" onclick="cmd('modtone')">Тон модема</button>
      <button class="pri" onclick="cmd('lowpll')">PLL 5–500 Гц</button>
      <button class="pri" onclick="cmd('bitratetones')">Тоны по bitrate</button>
      <button class="pri" onclick="cmd('stairs')">Лестница 1500–2300</button>
      <button class="danger" onclick="cmd('martin')">SSTV (текущий протокол)</button>
      <button class="pri" onclick="cmd('melody')">Мелодия</button>
      <button class="pri" onclick="cmd('wav')">WAV с SD</button>
      <button class="pri" onclick="cmd('afsk')">AFSK 1200</button>
      <button class="pri" onclick="cmd('g3ruh')">G3RUH 9600</button>
      <button onclick="cmd('beacon')">Маяк вкл/выкл</button>
      <button onclick="cmd('sdlist')">Список SD</button>
      <button class="danger" onclick="cmd('reinit')">Реинит радио</button>
    </div>
  </section>

  <section class="card"><h2>Настройки передачи</h2>
    <label>Протокол SSTV</label>
    <select id="f_proto"></select>
    <label>Частота, кГц (137000…525000)</label>
    <input id="f_freq" type="number" min="137000" max="525000" step="5">
    <label>Wi-Fi роутер (SSID, необязательно)</label>
    <input id="f_ssid" type="text" spellcheck="false">
    <label>Пароль роутера</label>
    <input id="f_pass" type="password" placeholder="оставьте пустым, чтобы не менять">
    <label>Заголовок AX.25</label>
    <input id="f_hdr" type="text" spellcheck="false">
    <label>Текст в кадре</label>
    <input id="f_txt" type="text" spellcheck="false">
    <div class="row" style="margin-top:10px">
      <label style="margin:0"><input id="f_quiet" type="checkbox"> Отключать Wi-Fi на время TX</label>
      <button class="pri" onclick="save()">Сохранить</button>
    </div>
  </section>

  <section class="card"><h2>Маяк</h2>
    <div class="row" style="margin-bottom:8px">
      <label style="margin:0"><input id="b_en" type="checkbox"> Включён сейчас</label>
      <label style="margin:0"><input id="b_auto" type="checkbox"> Запускать при включении питания</label>
      <span id="b_status" class="pill">—</span>
    </div>
    <div style="color:var(--dim);font-size:12px;margin:-4px 0 8px">
      «Включён сейчас» — трансляция идёт сразу; «Запускать при включении» — маяк
      сам поднимется после подачи питания.
    </div>
    <label>Интервал между трансляциями</label>
    <select id="b_min">
      <option value="5">5 минут</option><option value="10">10 минут</option>
      <option value="15">15 минут</option><option value="30">30 минут</option>
      <option value="60">60 минут</option>
    </select>
    <label>Тип модуляции</label>
    <select id="b_mode">
      <option value="0">SSTV (аналог)</option>
      <option value="1">Цифра — AFSK 1200</option>
      <option value="2">Цифра — G3RUH 9600</option>
    </select>
    <label>Изображения для трансляции (JPEG с SD)</label>
    <div id="b_list" style="display:grid;gap:4px">—</div>
    <div class="row" style="margin-top:10px">
      <button class="pri" onclick="saveBcn()">Сохранить</button>
      <button onclick="bcnNow()">Передать сейчас</button>
    </div>
  </section>

  <section class="card"><h2>Файлы SD (JPEG)</h2>
    <div id="files" style="display:grid;gap:6px">—</div>
    <div class="row" style="margin-top:10px">
      <input id="upfile" type="file" accept="image/jpeg,audio/wav,.wav">
      <button class="pri" onclick="upload()">Загрузить</button>
      <button onclick="refreshFiles()">Обновить</button>
    </div>
  </section>

  <section class="card"><h2>Обновление прошивки</h2>
    <div class="row">
      <input id="fwfile" type="file" accept=".bin">
      <button class="danger" onclick="uploadFw()">Прошить</button>
    </div>
    <div id="otastat" style="color:var(--dim);font-size:12px;margin-top:8px"></div>
  </section>

  <section class="card"><h2>Лог</h2><pre id="log">—</pre></section>
</main>
<script>
const $ = id => document.getElementById(id);
async function json(url, opts){ const r = await fetch(url, Object.assign({cache:'no-store'}, opts||{})); return r.json(); }
async function poll(){
  try{
    const s = await json('/api/status');
    $('conn').textContent = 'online'; $('conn').className='pill ok';
    $('busy').textContent = s.busy ? 'busy: '+s.job : 'idle';
    $('s_fw').textContent = s.fw;
    $('s_chip').textContent = '0x'+s.chip.toString(16).toUpperCase()+(s.modem?' · ready':' · no answer');
    $('s_sd').textContent = s.sd ? (s.sdmb+' MB, свободно '+s.sdfree+' MB') : 'нет';
    $('s_heap').textContent = s.heap+' / '+s.maxblk;
    $('s_up').textContent = s.up+' с';
    $('s_opmode').textContent = '0x'+s.opmode.toString(16).toUpperCase();
    $('s_ap').textContent = s.ap ? 'on' : 'off (TX)';
    $('s_staip').textContent = s.sta ? (s.staIp + '  (' + s.ssid + ')') : '—';
    $('s_bcn').textContent = s.beacon ? 'on' : 'off';
    const tx = s.tx || {a:0,p:0,l:0,n:0,k:0,r:4000};
    $('bar').style.width = (tx.a ? tx.p : 0) + '%';
    if (!tx.a) {
      $('txinfo').textContent = 'idle';
    } else if (tx.k === 1) {
      const r = tx.r || 4000;
      $('txinfo').textContent = 'звук: ' + tx.p + ' % (' +
        (tx.l / r).toFixed(1) + ' из ' + (tx.n / r).toFixed(1) + ' с)';
    } else if (tx.k === 2) {
      $('txinfo').textContent = 'цифра: ' + tx.p + ' % (' +
        tx.l + ' / ' + tx.n + ' кадров)';
    } else {
      $('txinfo').textContent = 'передача: ' + tx.p + ' % (' +
        tx.l + ' / ' + tx.n + ' строк)';
    }
    $('log').textContent = (s.log||[]).join('\n') || '—';
    if (document.activeElement !== $('f_hdr')) $('f_hdr').value = s.hdr;
    if (document.activeElement !== $('f_txt')) $('f_txt').value = s.text;
    if (document.activeElement !== $('f_ssid')) $('f_ssid').value = s.ssid || '';
    $('f_quiet').checked = !!s.quiet;
    const sel = $('f_proto');
    if (sel.options.length !== (s.protoNames||[]).length) {
      sel.innerHTML = '';
      (s.protoNames||[]).forEach(function(n, i){
        const o = document.createElement('option'); o.value = i; o.textContent = n; sel.appendChild(o);
      });
    }
    sel.value = s.proto;
    if (document.activeElement !== $('f_freq')) $('f_freq').value = s.freq;
    const b = s.bcn || {en:0,auto:0,min:10,mode:0,next:0,name:'',list:[],count:0};
    window.bcnSel = b.list || [];
    if (!window.bcnDirty) {
      $('b_en').checked = !!b.en;
      $('b_auto').checked = !!b.auto;
      $('b_min').value = String(b.min);
      $('b_mode').value = String(b.mode);
    }
    $('b_status').textContent = b.en
      ? ('через ' + fmtSecs(b.next) + ': ' + (b.name || '—'))
      : 'выключен';
    $('b_status').className = b.en ? 'pill ok' : 'pill';
  }catch(e){
    $('conn').textContent='offline'; $('conn').className='pill bad';
  }
}
async function cmd(c){ try{ await fetch('/api/cmd?c='+c,{cache:'no-store'}); }catch(e){} setTimeout(poll,400); }
let fileCache = [];
function fmtSecs(s){
  s = Math.max(0, s|0);
  if (s < 60) return s + ' с';
  return Math.floor(s/60) + ' мин ' + (s%60) + ' с';
}
function renderBcnList(selected){
  const box = $('b_list');
  if (!box) return;
  box.innerHTML = '';
  const list = (fileCache||[]).filter(function(f){ return /\.(jpg|jpeg)$/i.test(f.name); });
  if (!list.length) { box.textContent = 'нет JPEG на SD'; return; }
  list.forEach(function(f){
    const big = f.size > 32768;
    const l = document.createElement('label');
    l.style.cssText = 'display:flex;gap:8px;align-items:center;font-size:13px;margin:0;color:' + (big ? 'var(--bad)' : 'var(--fg)');
    const cb = document.createElement('input');
    cb.type = 'checkbox';
    cb.dataset.name = f.name;
    cb.checked = (selected||[]).indexOf(f.name) >= 0;
    cb.onchange = function(){ window.bcnDirty = true; };
    l.appendChild(cb);
    l.appendChild(document.createTextNode(f.name + '  (' + Math.round(f.size/1024) + ' КБ)' +
      (big ? ' — для цифры велик, нужен JPEG до 32 КБ' : '')));
    box.appendChild(l);
  });
}
async function saveBcn(){
  const sel = [].map.call(document.querySelectorAll('#b_list input:checked'), function(cb){ return cb.dataset.name; });
  const q = new URLSearchParams({en:$('b_en').checked?1:0, auto:$('b_auto').checked?1:0, min:$('b_min').value, mode:$('b_mode').value, list:sel.join('|')});
  try{ await fetch('/api/beacon?'+q.toString(),{cache:'no-store'}); }catch(e){}
  window.bcnDirty = false;
  poll();
}
async function bcnNow(){
  try{ await fetch('/api/beacon?now=1',{cache:'no-store'}); }catch(e){}
  setTimeout(poll, 300);
}
async function refreshFiles(){
  try{
    const d = await json('/api/files');
    const box = $('files'); box.innerHTML='';
    const list = d.files || [];
    fileCache = list;
    if (window.bcnSel === undefined) {
      try { const s = await json('/api/status'); window.bcnSel = (s.bcn||{}).list||[]; }
      catch(e) { window.bcnSel = []; }
    }
    renderBcnList(window.bcnSel);
    if (!list.length) { box.textContent='файлов нет'; return; }
    list.forEach(function(f){
      const b = document.createElement('button');
      const isWav = /\.wav$/i.test(f.name);
      b.textContent = f.name + '  (' + Math.round(f.size/1024) + ' КБ) — ' + (isWav ? 'проиграть' : 'передать');
      b.onclick = function(){ txfile(f.name); };
      box.appendChild(b);
    });
  }catch(e){ $('files').textContent='нет связи'; }
}
async function txfile(name){
  try{ await fetch('/api/txfile?name='+encodeURIComponent(name),{cache:'no-store'}); }catch(e){}
  setTimeout(poll,400);
}
async function upload(){
  const inp = $('upfile');
  if (!inp.files || !inp.files.length) return;
  const fd = new FormData();
  fd.append('file', inp.files[0], inp.files[0].name);
  $('files').textContent = 'загрузка...';
  try{ await fetch('/api/upload',{method:'POST',body:fd}); }catch(e){}
  refreshFiles();
}
async function uploadFw(){
  const inp = $('fwfile');
  if (!inp.files || !inp.files.length) return;
  const fd = new FormData();
  fd.append('file', inp.files[0], inp.files[0].name);
  $('otastat').textContent = 'прошивка... не выключайте питание';
  try{
    await fetch('/api/ota',{method:'POST',body:fd});
  }catch(e){
    $('otastat').textContent = 'связь потеряна — плата перезагружается';
    return;
  }
  $('otastat').textContent = 'готово, плата перезагружается';
}
async function save(){
  const q = new URLSearchParams({hdr:$('f_hdr').value, text:$('f_txt').value, quiet:$('f_quiet').checked?1:0, proto:$('f_proto').value, freq:$('f_freq').value});
  try{ await fetch('/api/settings?'+q.toString(),{cache:'no-store'}); }catch(e){}
  poll();
}
['b_en','b_min','b_mode','b_auto'].forEach(function(id){
  const el = $(id);
  if (el) el.addEventListener('change', function(){ window.bcnDirty = true; });
});
const autoEl = $('b_auto'), enEl = $('b_en');
if (autoEl && enEl) {
  autoEl.addEventListener('change', function(){ if (this.checked) enEl.checked = true; });
  enEl.addEventListener('change', function(){ if (!this.checked) autoEl.checked = false; });
}
poll(); refreshFiles(); setInterval(poll, 2000);
</script></body></html>)HTML";

// ---------------------------------------------------------------------------
// Веб-сервер
// ---------------------------------------------------------------------------
static String statusJson() {
  String j = "{";
  j += "\"fw\":\"" __DATE__ " " __TIME__ "\"";
  j += ",\"chip\":" + String((unsigned)chipVersion);
  j += ",\"modem\":" + String(modemReady ? 1 : 0);
  j += ",\"sd\":" + String(sdReady ? 1 : 0);
  j += ",\"sdmb\":" + String(sdReady ? (unsigned)(SD.totalBytes() / (1024ULL * 1024ULL)) : 0u);
  j += ",\"sdfree\":" + String(sdReady ? (unsigned)((SD.totalBytes() - SD.usedBytes()) / (1024ULL * 1024ULL)) : 0u);
  j += ",\"heap\":" + String((unsigned)ESP.getFreeHeap());
  j += ",\"maxblk\":" + String((unsigned)ESP.getMaxAllocHeap());
  j += ",\"up\":" + String((unsigned long)(millis() / 1000));
  j += ",\"opmode\":" + String((unsigned)lastOpmode);
  j += ",\"ap\":" + String(apRunning ? 1 : 0);
  j += ",\"beacon\":" + String(beaconOn ? 1 : 0);
  j += ",\"busy\":" + String(jobBusy ? 1 : 0);
  j += ",\"job\":\"" + String(jobName(jobBusy ? currentJob : pendingJob)) + "\"";
  j += ",\"tx\":{\"a\":" + String(txActive ? 1 : 0) +
       ",\"p\":" + String((unsigned)txPercent) +
       ",\"l\":" + String((unsigned long)txLine) +
       ",\"n\":" + String((unsigned long)txLines) +
       ",\"k\":" + String((unsigned)txKind) +
       ",\"r\":" + String((unsigned)txRate) + "}";
  j += ",\"hdr\":\"" + jsonEscape(cfgHeader) + "\"";
  j += ",\"text\":\"" + jsonEscape(cfgText) + "\"";
  j += ",\"quiet\":" + String(cfgQuietTx ? 1 : 0);
  j += ",\"freq\":" + String(cfgFreqHz / 1000UL);
  j += ",\"sta\":" + String(staOk ? 1 : 0);
  j += ",\"staIp\":\"" + (staOk ? WiFi.localIP().toString() : String("")) + "\"";
  j += ",\"ssid\":\"" + jsonEscape(cfgStaSsid) + "\"";
  j += ",\"proto\":" + String((unsigned)cfgProto);
  j += ",\"protoNames\":[";
  for (uint8_t i = 0; i < kModeCount; ++i) {
    if (i) j += ",";
    j += "\"" + jsonEscape(String(kModes[i].name)) + "\"";
  }
  j += "]";
  j += ",\"bcn\":{\"en\":" + String(beaconOn ? 1 : 0) +
       ",\"auto\":" + String(bcnAuto ? 1 : 0) +
       ",\"min\":" + String((unsigned)bcnMin) +
       ",\"mode\":" + String((unsigned)bcnMode) +
       ",\"idx\":" + String((unsigned)bcnIdx) +
       ",\"count\":" + String((unsigned)bcnCount()) +
       ",\"next\":" + String((unsigned long)bcnNextSeconds()) +
       ",\"name\":\"" + jsonEscape(bcnName(bcnIdx)) + "\",\"list\":[";
  const uint16_t cnt = bcnCount();
  for (uint16_t i = 0; i < cnt; ++i) {
    if (i) j += ",";
    j += "\"" + jsonEscape(bcnName(i)) + "\"";
  }
  j += "]}";
  j += ",\"log\":[";
  for (uint8_t i = 0; i < logCount; ++i) {
    const uint8_t idx = (uint8_t)((logPos + kLogLines - logCount + i) % kLogLines);
    if (i) j += ",";
    j += "\"" + jsonEscape(logRing[idx]) + "\"";
  }
  j += "]}";
  return j;
}

// ---------------------------------------------------------------------------
// OTA по Wi-Fi: после первой ручной заливки обновления идут по сети
// ---------------------------------------------------------------------------
static void otaBegin() {
  ArduinoOTA.setHostname("sstv-lora32");
  ArduinoOTA.setPassword("sstv");
  ArduinoOTA.onStart([]() { logLine("[OTA] start"); });
  ArduinoOTA.onEnd([]() { logLine("[OTA] end, rebooting"); });
  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    static uint8_t lastPct = 0;
    if (!total) return;
    const uint8_t pct = (uint8_t)(progress * 100u / total);
    if (pct >= lastPct + 20) {
      lastPct = pct;
      logLine("[OTA] %u%%", (unsigned)pct);
    }
  });
  ArduinoOTA.onError([](ota_error_t err) { logLine("[OTA] error %u", (unsigned)err); });
  ArduinoOTA.begin();
  logLine("[OTA] ready: sstv-lora32.local / pass 'sstv'");
}

static void webBegin() {  server.on("/", HTTP_GET, [](AsyncWebServerRequest* r) {
    AsyncWebServerResponse* resp = r->beginResponse_P(200, "text/html; charset=utf-8", INDEX_HTML);
    resp->addHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    r->send(resp);
  });

  server.on("/api/status", HTTP_GET, [](AsyncWebServerRequest* r) {
    r->send(200, "application/json", statusJson());
  });

  server.on("/api/cmd", HTTP_GET, [](AsyncWebServerRequest* r) {
    if (!r->hasParam("c")) { r->send(400, "application/json", "{\"ok\":false}"); return; }
    const String c = r->getParam("c")->value();
    uint8_t job = JOB_NONE;
    if (c == "info") job = JOB_INFO;
    else if (c == "regs") job = JOB_REGS;
    else if (c == "selftest") job = JOB_SELFTEST;
    else if (c == "carrier") job = JOB_CARRIER;
    else if (c == "pll") job = JOB_PLL;
    else if (c == "afsk") job = JOB_AFSK;
    else if (c == "g3ruh") job = JOB_G3RUH;
    else if (c == "reinit") job = JOB_REINIT;
    else if (c == "sdlist") job = JOB_SDLIST;
    else if (c == "httptest") job = JOB_HTTPTEST;
    else if (c == "slowstep") job = JOB_SLOW;
    else if (c == "shift") job = JOB_SHIFT;
    else if (c == "modtone") job = JOB_MODTONE;
    else if (c == "lowpll") job = JOB_LOW;
    else if (c == "bitratetones") job = JOB_TONES;
    else if (c == "stairs") job = JOB_STAIR;
    else if (c == "martin") job = JOB_MARTIN;
    else if (c == "melody") job = JOB_MELODY;
    else if (c == "wav") { txWavName = ""; job = JOB_WAV; }
    else if (c == "beacon") { beaconToggle(); r->send(200, "application/json", "{\"ok\":true,\"job\":\"beacon\"}"); return; }
    if (job == JOB_NONE) { r->send(400, "application/json", "{\"ok\":false}"); return; }
    pendingJob = job;
    pendingJobAt = millis();
    r->send(200, "application/json", "{\"ok\":true,\"job\":\"" + String(jobName(job)) + "\"}");
  });

  server.on("/api/files", HTTP_GET, [](AsyncWebServerRequest* r) {
    r->send(200, "application/json", "{\"files\":" + sdJson(40) + "}");
  });

  server.on("/api/settings", HTTP_GET, [](AsyncWebServerRequest* r) {
    if (r->hasParam("hdr")) cfgHeader = r->getParam("hdr")->value();
    if (r->hasParam("text")) cfgText = r->getParam("text")->value();
    if (r->hasParam("quiet")) cfgQuietTx = (r->getParam("quiet")->value() == "1");
    bool netChanged = false;
    if (r->hasParam("ssid")) {
      const String v = r->getParam("ssid")->value();
      if (v != cfgStaSsid) { cfgStaSsid = v; netChanged = true; }
    }
    if (r->hasParam("pass")) {
      // Пустое поле — «не менять пароль»: страница не возвращает сохранённый.
      const String v = r->getParam("pass")->value();
      if (v.length() && v != cfgStaPass) { cfgStaPass = v; netChanged = true; }
    }
    if (r->hasParam("freq")) {
      const long khz = r->getParam("freq")->value().toInt();
      if (khz >= 137000 && khz <= 525000) cfgFreqHz = (uint32_t)khz * 1000UL;
      logLine("[RF] freq -> %lu kHz", (unsigned long)(cfgFreqHz / 1000UL));
    }
    if (r->hasParam("proto")) {
      const long v = r->getParam("proto")->value().toInt();
      if (v >= 0 && v < (long)kModeCount) cfgProto = (uint8_t)v;
    }
    prefs.putString("hdr", cfgHeader);
    prefs.putString("text", cfgText);
    prefs.putBool("quiet", cfgQuietTx);
    prefs.putUChar("proto", cfgProto);
    prefs.putUInt("freq", cfgFreqHz);
    prefs.putString("ssid", cfgStaSsid);
    prefs.putString("pass", cfgStaPass);
    if (netChanged) {
      if (cfgStaSsid.length()) {
        WiFi.begin(cfgStaSsid.c_str(), cfgStaPass.c_str());
        logLine("[NET] STA begin '%s'", cfgStaSsid.c_str());
      } else {
        WiFi.disconnect(false);
        logLine("[NET] STA disabled");
      }
    }
    r->send(200, "application/json", "{\"ok\":true}");
  });

  server.on("/api/beacon", HTTP_GET, [](AsyncWebServerRequest* r) {
    if (r->hasParam("en")) beaconOn = (r->getParam("en")->value() == "1");
    if (r->hasParam("min")) {
      const long v = r->getParam("min")->value().toInt();
      if (v >= 1 && v <= 1440) bcnMin = (uint16_t)v;
    }
    if (r->hasParam("mode")) {
      const long v = r->getParam("mode")->value().toInt();
      if (v >= 0 && v <= 2) bcnMode = (uint8_t)v;
    }
    if (r->hasParam("list")) bcnList = r->getParam("list")->value();
    if (r->hasParam("auto")) bcnAuto = (r->getParam("auto")->value() == "1");
    prefs.putBool("bcnEn", beaconOn);
    prefs.putBool("bcnAuto", bcnAuto);
    prefs.putUShort("bcnMin", bcnMin);
    prefs.putUChar("bcnMode", bcnMode);
    prefs.putString("bcnList", bcnList);
    bcnIdx = 0;
    bcnSchedule();
    if (r->hasParam("now")) bcnNow = true;
    logLine("[BCN] en=%d auto=%d min=%u mode=%u files=%u", (int)beaconOn,
            (int)bcnAuto, (unsigned)bcnMin, (unsigned)bcnMode, (unsigned)bcnCount());
    r->send(200, "application/json", "{\"ok\":true}");
  });

  server.on("/api/boot", HTTP_GET, [](AsyncWebServerRequest* r) {
    bootAt = millis() + 400;
    r->send(200, "application/json", "{\"ok\":true}");
  });

  server.on("/api/txfile", HTTP_GET, [](AsyncWebServerRequest* r) {
    if (!r->hasParam("name")) { r->send(400, "application/json", "{\"ok\":false}"); return; }
    String name = r->getParam("name")->value();
    String lower = name;
    lower.toLowerCase();
    if (lower.endsWith(".wav")) {
      txWavName = name;                        // выбрать конкретный WAV
      pendingJob = JOB_WAVFILE;
    } else {
      txFileName = name;
      pendingJob = JOB_TXFILE;
    }
    pendingJobAt = millis();
    r->send(200, "application/json",
            "{\"ok\":true,\"file\":\"" + jsonEscape(name) + "\"}");
  });

  server.on("/api/upload", HTTP_POST,
    [](AsyncWebServerRequest* r) {
      r->send(200, "application/json", "{\"ok\":true}");
    },
    [](AsyncWebServerRequest* r, const String& filename, size_t index,
       uint8_t* data, size_t len, bool final) {
      static File   up;
      static String upPath;
      static size_t upBytes = 0;
      if (index == 0) {
        upPath = filename.startsWith("/") ? filename : ("/" + filename);
        up = SD.open(upPath, FILE_WRITE);
        upBytes = 0;
        logLine("[UP] %s", upPath.c_str());
        if (!up) logLine("[UP] open failed (read-only card?)");
      }
      if (up) {
        const size_t wrote = up.write(data, len);
        upBytes += wrote;
        if (wrote != len) logLine("[UP] write %u/%u failed", (unsigned)wrote, (unsigned)len);
        if (final) {
          up.close();
          logLine("[UP] done, %u B", (unsigned)upBytes);
        }
      }
    });

  server.on("/api/ota", HTTP_POST,
    [](AsyncWebServerRequest* r) {
      r->send(200, "application/json",
              Update.hasError() ? "{\"ok\":false}" : "{\"ok\":true}");
    },
    [](AsyncWebServerRequest* r, const String& filename, size_t index,
       uint8_t* data, size_t len, bool final) {
      if (index == 0) {
        logLine("[OTA] http upload '%s'", filename.c_str());
        if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
          logLine("[OTA] begin failed: %s", Update.errorString());
        }
      }
      if (Update.isRunning() && len) Update.write(data, len);
      if (final) {
        if (Update.end(true)) {
          logLine("[OTA] ok, rebooting");
          delay(300);
          ESP.restart();
        } else {
          logLine("[OTA] failed: %s", Update.errorString());
        }
      }
    });

  server.onNotFound([](AsyncWebServerRequest* r) {
    r->send(404, "application/json", "{\"ok\":false}");
  });

  server.begin();
}

// ---------------------------------------------------------------------------
// Serial-консоль
// ---------------------------------------------------------------------------
static void handleSerial() {
  while (Serial.available()) {
    const char c = (char)Serial.read();
    switch (c) {
      case 'i': doInfo(); break;
      case 'c': doRegs(); break;
      case 't': doSelfTest(); break;
      case 'p': doPllSweep(); break;
      case 'a': doPacket(false); break;
      case 'g': doPacket(true); break;
      case 'x': doCarrier(10); break;
      case 'z': doSlowStep(); break;
      case 'k': doCarrierShift(); break;
      case 'm': doModTone(); break;
      case 'q': doPllLowSweep(); break;
      case 'y': doBitrateTones(); break;
      case 'v': doToneStairs(); break;
      case 'j': doSstvMode(); break;
      case 'o': makeTestImage(); logLine("[SSTV] test pattern ready"); break;
      case '1': case '2': case '3': case '4': case '5': case '6':
        cfgProto = (uint8_t)(c - '1');
        logLine("[SSTV] proto %u: %s", (unsigned)cfgProto, kModes[cfgProto].name);
        break;
      case 'f': doTxFirstJpeg(); break;
      case 'u': doJpegThenCarrier(); break;
      case 'B': enterBootloaderMode(); break;
      case 'n': doAudioMelody(); break;
      case 'e': doAudioWav(); break;
      case 'b': beaconToggle(); break;
      case 'w': doHttpSelfTest(); break;
      case 'd': logLine("[SD] %s", sdJson().c_str()); break;
      case 'r': radioHardRecover(); break;
      case 'h': case '?':
        Serial.println("i c t p x a g b w d r | z slow, k shift, m modtone | web 192.168.4.1");
        break;
      default: break;
    }
  }
}

// ---------------------------------------------------------------------------
// OLED
// ---------------------------------------------------------------------------
static void drawScreen() {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr(0, 9, "SSTV/FSK LoRa32");
  u8g2.drawHLine(0, 11, 128);

  if (txActive) {
    // Экран передачи: тип, имя файла, полоса и проценты.
    u8g2.drawStr(0, 22, txLabel[0] ? txLabel : "TX");
    u8g2.drawStr(0, 33, txFileShort[0] ? txFileShort : "-");
    u8g2.drawFrame(0, 36, 128, 10);
    const int w = (int)((uint32_t)txPercent * 126u / 100u);
    if (w > 0) u8g2.drawBox(1, 37, (uint8_t)w, 8);
    char b[40];
    if (txKind == 1) {
      const uint32_t r = txRate ? txRate : 1;
      const uint32_t c10 = (uint32_t)((uint64_t)txLine * 10u / r);
      const uint32_t t10 = (uint32_t)((uint64_t)txLines * 10u / r);
      snprintf(b, sizeof(b), "%u%%  %lu.%lu/%lu.%lu s", (unsigned)txPercent,
               (unsigned long)(c10 / 10), (unsigned long)(c10 % 10),
               (unsigned long)(t10 / 10), (unsigned long)(t10 % 10));
    } else if (txKind == 2) {
      snprintf(b, sizeof(b), "%u%%  %lu/%lu frames", (unsigned)txPercent,
               (unsigned long)txLine, (unsigned long)txLines);
    } else {
      snprintf(b, sizeof(b), "%u%%  %lu/%lu lines", (unsigned)txPercent,
               (unsigned long)txLine, (unsigned long)txLines);
    }
    u8g2.drawStr(0, 59, b);
  } else {
    String l1 = "0x";
    l1 += String(chipVersion, HEX);
    l1 += apRunning ? "  AP:on" : "  AP:off";
    l1 += sdReady ? "  SD:ok" : "  SD:--";
    u8g2.drawStr(0, 22, l1.c_str());

    String l2 = "heap ";
    l2 += String((unsigned)ESP.getFreeHeap());
    if (cfgStaSsid.length()) l2 += staOk ? "  STA:ok" : "  STA:--";
    u8g2.drawStr(0, 33, l2.c_str());

    if (staOk) {
      String ip = WiFi.localIP().toString();
      ip += "  (STA)";
      u8g2.drawStr(0, 44, ip.c_str());
    } else {
      u8g2.drawStr(0, 44, "AP 192.168.4.1");
    }

    String st = "> ";
    st += beaconOn ? String("beacon ON") : statusLine;
    u8g2.drawStr(0, 58, st.c_str());
  }
  u8g2.sendBuffer();
}

// OLED обновляется отдельной задачей на core 0: передачи блокируют loop(),
// поэтому рисовать прогресс из основного цикла невозможно. I2C-обновление
// (~20 мс) не влияет на тайминг SSTV, который считается на core 1.
static void oledTask(void*) {
  for (;;) {
    drawScreen();
    vTaskDelay(pdMS_TO_TICKS(txActive ? 400 : 1000));
  }
}

// ---------------------------------------------------------------------------
// setup
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(150);
  Serial.println();
  Serial.println("=== SSTV/FSK LoRa32 test firmware (web) ===");

  Wire.begin(OLED_SDA, OLED_SCL);
  u8g2.begin();
  u8g2.setFont(u8g2_font_6x10_tf);   // без шрифта drawStr падает (Guru Meditation)
  u8g2.clearBuffer();
  u8g2.drawStr(0, 12, "booting...");
  u8g2.sendBuffer();

  prefs.begin("sstv", false);
  cfgHeader  = prefs.getString("hdr", cfgHeader);
  cfgText    = prefs.getString("text", cfgText);
  cfgQuietTx = prefs.getBool("quiet", true);
  cfgProto   = prefs.getUChar("proto", 0);
  cfgFreqHz  = prefs.getUInt("freq", 433500000UL);
  cfgStaSsid = prefs.getString("ssid", "");
  cfgStaPass = prefs.getString("pass", "");
  if (cfgProto >= kModeCount) cfgProto = 0;
  beaconOn = prefs.getBool("bcnEn", false);
  bcnAuto  = prefs.getBool("bcnAuto", false);
  // Автозапуск: маяк поднимается после подачи питания только если это разрешено.
  beaconOn = beaconOn && bcnAuto;
  bcnMin   = prefs.getUShort("bcnMin", 10);
  bcnMode  = prefs.getUChar("bcnMode", 0);
  bcnList  = prefs.getString("bcnList", "");
  if (bcnMin < 1 || bcnMin > 1440) bcnMin = 10;
  if (bcnMode > 2) bcnMode = 0;
  if (beaconOn) bcnSchedule();
  logLine("[BCN] load: en=%d auto=%d min=%u mode=%u files=%u", (int)beaconOn,
          (int)bcnAuto, (unsigned)bcnMin, (unsigned)bcnMode, (unsigned)bcnCount());

  rfHardwareReset();
  rfBusBegin();
  chipVersion = rfRead(0x42);
  logLine("[RF] version=0x%02X", chipVersion);

  sdBegin();
  logLine("[SD] begin=%d size=%u MB", (int)sdReady,
          sdReady ? (unsigned)(SD.totalBytes() / (1024ULL * 1024ULL)) : 0u);

  modemBegin();
  logLine("[APRS] modem=%d opmode=0x%02X", (int)modemReady, (unsigned)rfRead(0x01));

  const bool ok = aprs::selfTest(false);
  logLine("[APRS] self-test %s", ok ? "PASSED" : "FAILED");

  WiFi.mode(WIFI_AP_STA);
  const bool ap = WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);
  apRunning = ap;
  logLine("[NET] AP '%s' %s, ip=%s", AP_SSID, ap ? "up" : "FAILED",
          WiFi.softAPIP().toString().c_str());
  if (cfgStaSsid.length()) {
    WiFi.begin(cfgStaSsid.c_str(), cfgStaPass.c_str());
    logLine("[NET] STA connecting to '%s'...", cfgStaSsid.c_str());
  }

  webBegin();
  logLine("[WEB] server on :80");

  otaBegin();

  statusLine = ok ? "ready" : "SELF-TEST FAIL";
  drawScreen();
  xTaskCreatePinnedToCore(oledTask, "oled", 6144, nullptr, 1, nullptr, 0);
  Serial.println("[BOOT] ready");
}

// ---------------------------------------------------------------------------
// loop
// ---------------------------------------------------------------------------
void loop() {
  handleSerial();
  ArduinoOTA.handle();
  if (bootAt && (int32_t)(millis() - bootAt) >= 0) enterBootloaderMode();

  if (pendingJob != JOB_NONE && millis() - pendingJobAt > 120) {
    const uint8_t job = pendingJob;
    pendingJob = JOB_NONE;
    currentJob = job;
    runJob(job);
    currentJob = JOB_NONE;
    if (bcnActive) { bcnActive = false; bcnSchedule(); }
  }

  beaconTick();

  static uint32_t lastDraw = 0;
  if (millis() - lastDraw > 1000) {
    lastDraw = millis();
    lastOpmode = rfRead(0x01);
    const bool staNow = (WiFi.status() == WL_CONNECTED);
    if (staNow != staOk) {
      staOk = staNow;
      if (staOk) logLine("[NET] STA connected, ip=%s", WiFi.localIP().toString().c_str());
      else if (cfgStaSsid.length()) logLine("[NET] STA connection lost");
    }
  }
  delay(5);
}
