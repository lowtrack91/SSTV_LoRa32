# 03. Интеграция пакетного режима AX.25/APRS в основной main.cpp

Улучшение, которое реализовано: **APRS-совместимый пакетный режим** —
настоящий Bell 202 AFSK 1200 (синтез НЧ через FRF) и G3RUH 9600 с корректным
скремблером, плюс сборка кадров AX.25 UI. Это закрывает сразу две задачи из
списка: «AX.25-фрейминг для AFSK/G3RUH» и «тестирование реальной передачи»
(пакет проверяется Direwolf'ом однозначно: принял — значит тракт рабочий).

Все правки ниже — вставные блоки в существующий `main.cpp`. Ничего из
существующей логики не удаляется.

---

## 1. Подключение модуля

Скопируйте `firmware/src/aprs_ax25.h` в `src/` проекта и добавьте в начало `main.cpp`,
после `#include`-ов:

```cpp
#include "aprs_ax25.h"
```

Обёртки под ваши функции доступа к регистрам (имена подставьте свои — они, судя
по коду, уже есть):

```cpp
// ==== APRS: доступ к SX1278 ====
static void rfWriteReg(uint8_t reg, uint8_t val, void* /*ctx*/) { writeRegister(reg, val); }
static uint8_t rfReadReg(uint8_t reg, void* /*ctx*/)            { return readRegister(reg); }

static aprs::FskStepper aprsModem;
static bool aprsReady = false;

static bool aprsInit() {
  aprs::RfBackend rf;
  rf.writeReg = rfWriteReg;
  rf.readReg  = rfReadReg;
  rf.ctx      = nullptr;
  aprsReady = aprsModem.begin(rf, 433500000UL);   // та же несущая, что у SSTV
  aprsModem.setBell202Deviation(2500);            // ±2.5 кГц для AFSK
  aprsModem.setG3ruhDeviation(2400);              // ±2.4 кГц для 9600
  Serial.printf("[APRS] modem init=%d ver=0x%02X\n", (int)aprsReady,
                aprsModem.versionProbe());
  return aprsReady;
}
```

Вызвать `aprsInit()` в `setup()` после инициализации радио **и заново перед
каждой передачей** — из-за общего пина `GPIO14` (`LORA_RST` == `SD_SCK`):

```cpp
static void radioReinitBeforeTx() {
  initLoRa();      // ваш существующий код инициализации SX1278
  aprsInit();
}
```

---

## 2. Отправка пакета

```cpp
static uint8_t aprsFrame[160];
static uint8_t aprsBits[1200];

// header: "N0CALL-1>APRS,WIDE1-1"; text: до ~80 символов (без '>' в начале —
// статус APRS добавляется автоматически, если его нет).
static bool aprsSend(const char* header, const char* text, bool g3ruh9600) {
  if (!aprsReady && !aprsInit()) { lastStatus = "APRS: modem"; return false; }

  String info = String(text ? text : "");
  if (info.length() == 0) info = ">SSTV LoRa32 ready";
  if (info[0] != '>') info = ">" + info;          // статус-пакет APRS

  const size_t flen = aprs::buildUiFrame(aprsFrame, sizeof(aprsFrame), header,
                                         (const uint8_t*)info.c_str(), info.length());
  if (flen == 0) { lastStatus = "APRS: header"; return false; }

  const size_t nbits = aprs::makePacketBits(aprsFrame, flen, aprsBits,
                                            sizeof(aprsBits), g3ruh9600);
  if (nbits == 0) { lastStatus = "APRS: bits"; return false; }

  Serial.printf("[APRS] frame=%uB bits=%u mode=%s\n", (unsigned)flen,
                (unsigned)nbits, g3ruh9600 ? "9600" : "1200");

  // Критично: Wi-Fi-прерывания дают джиттер на 833 мкс/бит (1200 бод) и
  // 104 мкс/бит (9600). На время передачи точность важнее веба.
  const bool wifiWasOn = (WiFi.getMode() != WIFI_OFF);
  if (wifiWasOn) WiFi.mode(WIFI_OFF);
  delay(30);

  if (g3ruh9600) aprsModem.sendFsk9600(aprsBits, nbits);
  else           aprsModem.sendAfsk1200(aprsBits, nbits);
  aprsModem.idle();

  if (wifiWasOn) WiFi.softAP(AP_SSID, AP_PASS);
  lastStatus = g3ruh9600 ? "APRS 9600 OK" : "APRS 1200 OK";
  return true;
}
```

Длительность: кадр 40 байт ≈ 0.45 с при 1200 бод и ≈ 0.06 с при 9600.

---

## 3. Очередь (как у остальных передач)

Веб-обработчик ничего не передаёт сам — только ставит флаг, как и `triggerTx`:

```cpp
static bool     triggerAprs    = false;
static bool     aprsUse9600    = false;
static String   aprsHeader     = "N0CALL-1>APRS,WIDE1-1";
static String   aprsText       = ">SSTV LoRa32";
```

В `loop()` (или в задаче `txTask` из `01-file-error-diagnosis.md`, §5.2):

```cpp
  if (triggerAprs && !isTransmitting) {
    triggerAprs = false;
    isTransmitting = true;
    radioReinitBeforeTx();
    aprsSend(aprsHeader.c_str(), aprsText.c_str(), aprsUse9600);
    isTransmitting = false;
  }
```

---

## 4. Веб-API

```cpp
// GET /api/aprs?text=...&mode=1200&hdr=N0CALL-1%3EAPRS,WIDE1-1
server.on("/api/aprs", HTTP_GET, [](AsyncWebServerRequest* req) {
  if (req->hasParam("text"))  aprsText = req->getParam("text")->value();
  if (req->hasParam("hdr"))   aprsHeader = req->getParam("hdr")->value();
  if (req->hasParam("mode"))  aprsUse9600 = (req->getParam("mode")->value() == "9600");
  triggerAprs = true;
  req->send(200, "application/json", "{\"queued\":true}");
});

// POST /api/aprs  {"hdr":"N0CALL-1>APRS,WIDE1-1","text":">hello","mode":1200}
server.on("/api/aprs", HTTP_POST, [](AsyncWebServerRequest* req) {
  req->send(200, "application/json", "{\"queued\":true}");   // TODO: разбор body
}, nullptr, [](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t index,
               size_t total) {
  static String body;
  if (index == 0) body = "";
  body += String((const char*)data).substring(0, len);
  if (index + len == total) {
    DynamicJsonDocument doc(512);
    if (deserializeJson(doc, body) == DeserializationError::Ok) {
      if (doc.containsKey("hdr"))  aprsHeader = doc["hdr"].as<String>();
      if (doc.containsKey("text")) aprsText   = doc["text"].as<String>();
      if (doc.containsKey("mode")) aprsUse9600 = (doc["mode"].as<int>() == 9600);
    }
    triggerAprs = true;
  }
});
```

Проверка на старте (видно в Serial при каждом включении):

```cpp
// в setup()
if (!aprs::selfTest()) Serial.println("[APRS] SELF-TEST FAILED — проверьте сборку");
```

Ожидаемый вывод:

```
[APRS] crc(x25)                OK
[APRS] ax25 frame              OK
[APRS] hdlc bitstuff           OK
[APRS] nrzi                    OK
[APRS] g3ruh scrambler         OK
[APRS] self-test PASSED
```

Если хоть одна строка `FAIL` — кадр/CRC/скремблер собраны неверно, в эфир идти
бессмысленно.

---

## 5. Меню (по желанию)

Добавить пункт `APRS` рядом с `SSTV/AFSK/G3RUH`:

```
APRS
 ├─ Отправить статус  (aprsSend(aprsHeader, ">SSTV LoRa32", false))
 ├─ Режим: 1200 / 9600
 └─ Позывной: <правка> (сохраняется в Preferences)
```

Позывной обязателен по правилам APRS; без него пакет формально невалиден.

---

## 6. Проверка в эфире (10 минут)

**AFSK 1200**

1. Приёмник/HT в NFM, полоса 12.5 кГц, на 433.500 МГц.
2. Аудиовыход приёмника → вход звуковой карты ПК.
3. `direwolf -c direwolf.conf`, в конфиге:

```
ADEVICE  plughw:1,0
CHANNEL 0
MODEM 1200
AGWPORT 8000
KISSPORT 8001
```

4. Нажать «Отправить» на устройстве. Ожидаемо в консоли Direwolf:

```
[0] N0CALL-1>APRS:>SSTV LoRa32
```

**G3RUH 9600**

1. Нужен приёмник с выходом дискриминатора (data-порт), аудиовыход «после
   дискриминатора», без de-emphasis.
2. `MODEM 9600` в конфиге Direwolf.
3. Если пакет не декодируется, а 1200 декодируется — переставьте порядок
   NRZI/скремблер (см. `docs/02-rf-layer-corrections.md`, §7).

**Если не декодируется ни 1200, ни 9600**

Проверяйте по порядку:
1. `RegOpMode` = `0x0B` (бит LF) — иначе чип вообще не на 433 МГц.
2. Есть ли несущая: SDR/частотомер должен показать 433.500 МГц при передаче.
3. Несущая есть, но короче 1 мс — в continuous-режиме FIFO пуст, и модем может
   остановить передачу. Тогда перед передачей положите в FIFO 8–16 нулевых
   байт (`writeRegister(0x00, 0x00)`), при `RegFdev = 0` они не мешают.
4. Успевает ли PLL: тест из `02-rf-layer-corrections.md` §5.
5. Совпадает ли полярность тонов (mark = 1200 Гц). Если Direwolf видит
   «инвертированный» поток — проверьте порядок бит в `hdlcBits()` (LSB-first).

---

## 7. Правовое предупреждение

Передача на 433.5 МГц в России и большинстве стран требует любительской
лицензии (или разрешённого маломощного устройства с сертификатом). SSTV/FSK на
этой частоте — радиолюбительская передача. Перед включением передатчика:

* позывной в кадре/в начале сеанса — обязателен;
* мощность — минимально достаточная (в коде `PaConfig = 0x8F`, ~+17 дБм;
  для 433 МГц это уже на границе безлицензионных 10 мВт в ряде стран);
* в меню стоит показать предупреждение при первом включении TX.

Рекомендуется добавить в меню `Settings → Compliance` с текстом
«Передача только при наличии лицензии».
