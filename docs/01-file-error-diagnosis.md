# 01. Диагностика «File error!» при передаче из веб-интерфейса

> Короткий вывод: сообщение «File error!» почти всегда ставит сама прошивка, а не
> декодер, и в 60–70 % случаев причина — путь/имя файла, в остальных — прогрессивный
> JPEG, нехватка кучи или устаревший статус на экране. Ниже — как за один прошив
> определить точную причину, а не угадывать.

---

## 1. Где именно рождается строка

Типичная цепочка в `main.cpp`:

```
веб: POST /api/transmit  ->  triggerTx = true; txFileIndex = N
loop(): if (triggerTx) { triggerTx = false; transmitFile(files[txFileIndex]); }
transmitFile(): loadJPEG(path) == false  ->  lastStatus = "File error!"  ->  OLED
```

Отсюда два важных следствия:

1. **Одна и та же строка** появляется при трёх разных отказах: файл не открылся,
   декодер вернул 0, не хватило памяти. Пока они не разделены — диагноз невозможен.
2. **`lastStatus` не сбрасывается.** Если передача сорвалась один раз (например,
   при пустом индексе), надпись останется на экране и при следующих запусках,
   которые вообще не доходят до загрузки. Это самая частая «ложная» диагностика.

Первое, что нужно сделать: заменить одну строку на код ошибки, который виден
**без Serial Monitor** — прямо на OLED.

```cpp
// Вместо lastStatus = "File error!";
lastStatus = String("E") + errCode + " " + shortName;
// E1 пустое имя, E2 нет файла, E3 не открылся, E4 декодер,
// E5 память, E6 прогрессивный JPEG, E7 нулевой размер
```

и обнулять `lastStatus` в начале каждой попытки передачи.

---

## 2. Причины по убыванию вероятности

| # | Причина | Признак в логе | Как проверить за 10 секунд |
|---|---------|----------------|----------------------------|
| 1 | Несовпадение пути: в списке `IMG_001.JPG`, а открывается `/IMG_001.JPG` (или наоборот) | `exists=0`, `open=0`, но файл в списке есть | Напечатать путь в кавычках и `SD.exists()` для обоих вариантов |
| 2 | **Прогрессивный JPEG (SOF2)** — телефон, скриншот, Telegram, «Сохранить для Web» | `size>0`, `open=1`, `decode=0` | Просканировать маркеры (код ниже) или открыть на ПК `jpeginfo -c` |
| 3 | Не хватает кучи/фрагментация: RGB565 160×120 = 38 400 Б, плюс Wi-Fi AP + AsyncTCP | `maxblk` < 45 000 перед декодированием | Передать из меню (без веб) сразу после включения — если работает, дело в куче |
| 4 | Переполнение стека `loopTask` (8 КБ) на рекурсии Хаффмана | зависание/`Guru Meditation`, редко «File error» | `uxTaskGetStackHighWaterMark(NULL)` < 1 500 Б |
| 5 | Пустой/устаревший `txFileIndex` (−1 или 0 при пустом списке) | `index=-1`, `count=0` | Печатать `index` и `count` до открытия файла |
| 6 | Файл удалён/переименован после сканирования, карта извлечена | `exists=0`, `open=0` | Повторное сканирование перед передачей |
| 7 | Обрыв загрузки: файл 0 байт или обрезан | `size=0` / нет `FFD8` | Печатать размер и первые 4 байта |
| 8 | Реентерантность: `isTransmitting` уже true, статус остался от прошлой попытки | нет новых строк в логе | Метка времени в каждом сообщении |
| 9 | Кириллица/пробелы/`#` в имени после загрузки из браузера | `open=0` при `exists=0` и «странных» байтах | Печатать путь побайтово (`%02X`) |
| 10 | SD не перемонтирована после Wi-Fi/OTA, шина HSPI сбита | `SD.cardSize()=0` | Печатать результат `SD.begin()` при каждом монтировании |

Отдельно про железо: на T3 V1.6.1 **`SD_SCK` = GPIO14 = `LORA_RST`**. Любой обмен
с картой дёргает ножку сброса SX1278, поэтому после работы с SD радио надо
инициализировать заново перед передачей. Это не даёт «File error», но даёт
«файл загрузился, а в эфире тишина» — и это следующая ошибка, которую вы поймаете.

---

## 3. Код: полная диагностика за один прошив

Вставить в `main.cpp` **до** `loadJPEG()`.

### 3.1. Хелперы

```cpp
// ==== BEGIN DIAG ====
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

static void diagHeap(const char* tag) {
  Serial.printf("[DIAG] %-16s heap=%6u maxblk=%6u stack_hwm=%5u uptime=%lus\n",
                tag,
                (unsigned)ESP.getFreeHeap(),
                (unsigned)ESP.getMaxAllocHeap(),
                (unsigned)uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t),
                (unsigned long)(millis() / 1000));
}

// Приводит имя к каноническому виду "/NAME.EXT" (без двойных слэшей).
static String normPath(const char* name) {
  String p(name ? name : "");
  p.trim();
  if (p.length() == 0) return p;
  if (p[0] != '/') p = "/" + p;
  while (p.indexOf("//") >= 0) p.replace("//", "/");
  return p;
}

// Возвращает тип JPEG по маркерам: baseline / progressive / not JPEG.
// Работает независимо от версии JPEGDecoder и не декодирует пиксели.
static const char* jpegKind(const char* path) {
  File f = SD.open(path, FILE_READ);
  if (!f) return "no file";
  uint8_t b[2];
  if (f.read(b, 2) != 2) { f.close(); return "too short"; }
  if (b[0] == 0x89 && b[1] == 0x50) { f.close(); return "PNG, not JPEG"; }
  if (!(b[0] == 0xFF && b[1] == 0xD8)) { f.close(); return "not JPEG"; }
  const char* kind = "no SOF found";
  while (f.available()) {
    uint8_t m = 0;
    if (f.read(&m, 1) != 1) break;
    if (m != 0xFF) continue;
    do { if (f.read(&m, 1) != 1) { f.close(); return kind; } } while (m == 0xFF);
    if (m == 0xD8 || m == 0xD9 || m == 0x01 || (m >= 0xD0 && m <= 0xD7)) continue;
    uint8_t L[2];
    if (f.read(L, 2) != 2) break;
    const uint16_t len = (uint16_t)(((uint16_t)L[0] << 8) | L[1]);
    if (len < 2) break;
    if (m == 0xC0) kind = "baseline (SOF0)";
    else if (m == 0xC1) kind = "extended sequential (SOF1)";
    else if (m == 0xC2) kind = "PROGRESSIVE (SOF2): decoder returns 0";
    else if (m >= 0xC3 && m <= 0xCF && m != 0xC4 && m != 0xC8 && m != 0xCC)
      kind = "unsupported SOF";
    if (m == 0xDA) break;                 // начались данные — SOF уже был
    f.seek(f.position() + (len - 2));
  }
  f.close();
  return kind;
}
// ==== END DIAG ====
```

### 3.2. Инструментованная загрузка

```cpp
static bool loadJPEG(const String& rawName) {
  const String tail = rawName.length() > 16 ? rawName.substring(rawName.length() - 16) : rawName;
  lastStatus = "E1 пустое имя";
  diagHeap("tx start");

  if (rawName.length() == 0) { Serial.println("[JPEG] E1: empty name"); return false; }

  const String path = normPath(rawName.c_str());
  Serial.printf("[JPEG] path='%s' len=%u\n", path.c_str(), (unsigned)path.length());

  // 1. Существует ли файл в том виде, в каком его ждёт SD.open()
  const bool exist = SD.exists(path);
  Serial.printf("[JPEG] SD.exists(%s)=%d\n", path.c_str(), (int)exist);

  // 2. Открывается ли
  File f = SD.open(path, FILE_READ);
  const size_t fsize = f ? f.size() : 0;
  Serial.printf("[JPEG] open=%d size=%u\n", (int)(bool)f, (unsigned)fsize);
  if (!f) {
    lastStatus = "E3 " + tail;
    Serial.println("[JPEG] E3: open() failed — проверьте регистр имён/путь");
    return false;
  }
  uint8_t head[4] = {0};
  f.read(head, 4);
  f.close();
  Serial.printf("[JPEG] head=%02X %02X %02X %02X\n", head[0], head[1], head[2], head[3]);

  if (fsize == 0) { lastStatus = "E7 размер 0"; Serial.println("[JPEG] E7: zero size"); return false; }
  if (!(head[0] == 0xFF && head[1] == 0xD8)) {
    lastStatus = "E2 не JPEG";
    Serial.printf("[JPEG] E2: тип '%s'\n", jpegKind(path.c_str()));
    return false;
  }

  // 3. Тип JPEG — самая частая причина отказа декодера
  const char* kind = jpegKind(path.c_str());
  Serial.printf("[JPEG] kind=%s\n", kind);
  if (strstr(kind, "PROGRESSIVE")) {
    lastStatus = "E6 progressive";
    Serial.println("[JPEG] E6: пересохраните как baseline (SOF0)");
    return false;
  }

  // 4. Память
  diagHeap("before decode");
  const uint32_t maxblk = ESP.getMaxAllocHeap();
  if (maxblk < 45000) {
    lastStatus = "E5 память";
    Serial.printf("[JPEG] E5: maxblk=%u < 45000\n", (unsigned)maxblk);
    return false;
  }

  // 5. Декодирование с замером
  const uint32_t t0 = millis();
  const int rc = JpegDec.decodeSdFile(path.c_str());   // bodmer/JPEGDecoder 1.8.x
  const uint32_t dt = millis() - t0;
  diagHeap("after decode");
  Serial.printf("[JPEG] decode rc=%d dt=%ums w=%d h=%d comp=%d\n",
                rc, (unsigned)dt, JpegDec.width, JpegDec.height, JpegDec.components);

  if (rc == 0 || JpegDec.width == 0) {
    lastStatus = "E4 декодер";
    Serial.println("[JPEG] E4: декодер вернул 0 — см. kind/размер");
    return false;
  }
  lastStatus = "OK";
  return true;
}
```

Если в вашей версии библиотеки вход другой (`JpegDec.open(...)` + `JpegDec.decode()`
или `decodeArray`), меняется **одна строка** `rc = ...`; вся диагностика остаётся.

### 3.3. Что печатать перед запуском из веба

```cpp
// в обработчике POST /api/transmit
Serial.printf("[WEB] transmit: index=%d count=%u isTx=%d heap=%u\n",
              txFileIndex, (unsigned)fileCount, (int)isTransmitting,
              (unsigned)ESP.getFreeHeap());
```

Это сразу отделяет «неверный индекс» (п. 5) от «файл не открывается» (п. 1).

---

## 4. Как читать лог

| Лог | Диагноз | Действие |
|-----|---------|----------|
| `SD.exists=0`, `open=0` | путь не тот | хранить канонический `/NAME` в массиве файлов; не собирать путь в трёх местах |
| `open=1 size=0` | обрыв загрузки | в upload-обработчике проверять `size>0` и закрывать файл по завершении |
| `kind=PROGRESSIVE` | SOF2 | пересохранить baseline; в веб-интерфейсе показывать предупреждение |
| `maxblk < 45000` | куча | передавать сразу после включения / освободить веб-буферы / вынести TX в отдельную задачу |
| `decode rc=0`, `kind=baseline`, память есть | битый файл или 4:2:2/4:4:4 | открыть файл на ПК, пересохранить 4:2:0 |
| строк в логе нет вообще | `triggerTx` не доходит до `loop()` или задача зависла | проверить, что `loop()` не блокируется веб-обработчиком |
| `stack_hwm < 1500` | стек | вынести TX в задачу с 16 КБ стека (§5) |

---

## 5. Два исправления, которые стоит внести сразу

### 5.1. Один канонический путь

Путь должен собираться **в одном месте** — при сканировании:

```cpp
files[fileCount] = "/" + String(entry.name());   // и больше нигде не добавлять '/'
```

### 5.2. Передача в отдельной задаче с большим стеком

Флаги в `loop()` решают проблему watchdog, но не проблему стека (8 КБ у `loopTask`)
и не проблему фрагментации. Отдельная задача с 16 КБ и приоритетом 1 — надёжнее:

```cpp
static void txTask(void*) {
  for (;;) {
    if (triggerTx && !isTransmitting) {
      triggerTx = false;
      const int idx = txFileIndex;
      if (idx >= 0 && idx < (int)fileCount) {
        isTransmitting = true;
        transmitFile(files[idx]);
        isTransmitting = false;
      } else {
        lastStatus = "E1 индекс";
        Serial.printf("[TX] bad index %d of %u\n", idx, (unsigned)fileCount);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// в setup(), после инициализации SD:
xTaskCreatePinnedToCore(txTask, "tx", 16384, nullptr, 1, nullptr, 1);
```

Замечание: OLED и общие переменные после этого трогаются из двух задач — либо
обновите дисплей в `loop()`, либо закройте общие поля мьютексом.

---

## 6. Порядок действий (15 минут)

1. Вшить код из §3, передать файл из меню (не из веба) — фиксируем строки лога.
2. Передать тот же файл из веба — сравнить `heap/maxblk` и `path`.
3. Если `kind=PROGRESSIVE` — пересохранить картинку baseline и повторить.
4. Если `open=1`, `decode=0`, `baseline`, памяти хватает — проверить файл на ПК
   (`jpeginfo -c`, `identify -verbose | grep Interlace`).
5. Убедиться, что после успешной загрузки радио переинициализировано (GPIO14),
   иначе «передача есть, сигнала нет».
