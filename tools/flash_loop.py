#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Ждёт перевода платы в загрузочный режим и заливает прошивку.

Почему не обычный `pio run -t upload`:
  * на этой плате GPIO0 не подключён к DTR, поэтому автосброс в загрузчик
    невозможен — режим задаётся только вручную (IO0 на GND + RST);
  * pyserial по умолчанию открывает порт с поднятыми DTR/RTS, что удерживает
    ESP32 в сбросе, поэтому здесь порт всегда открывается с опущенными линиями
    и прошивка идёт с --before no_reset.

Использование:
    python tools/flash_loop.py COM6 900
Пока скрипт работает — замкните IO0 на GND, нажмите RST, отпустите RST и IO0.
"""
import os
import sys
import time

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM6"
TIMEOUT = int(sys.argv[2]) if len(sys.argv) > 2 else 900
BAUD = sys.argv[3] if len(sys.argv) > 3 else "115200"

ESP_TOOL = os.path.join(os.path.expanduser("~"), ".platformio", "packages", "tool-esptoolpy")
if os.path.isdir(ESP_TOOL) and ESP_TOOL not in sys.path:
    sys.path.insert(0, ESP_TOOL)

import serial
import esptool

HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(os.path.dirname(HERE), "firmware", ".pio", "build", "ttgo-lora32-v1")

IMAGES = [
    ("0x1000", os.path.join(BUILD, "bootloader.bin")),
    ("0x8000", os.path.join(BUILD, "partitions.bin")),
    ("0x10000", os.path.join(BUILD, "firmware.bin")),
]
for _, path in IMAGES:
    if not os.path.isfile(path):
        raise SystemExit("missing image: " + path)

_ports = []


def _open_quiet(*_args, **_kwargs):
    """Порт с опущенными DTR/RTS — плата не удерживается в сбросе."""
    s = serial.Serial(PORT, int(BAUD), timeout=0.3)
    s.dtr = False
    s.rts = False
    _ports.append(s)
    return s


def _close_ports():
    for s in _ports:
        try:
            if s.is_open:
                s.close()
        except Exception:  # noqa: BLE001
            pass
    _ports.clear()


serial.serial_for_url = _open_quiet

ARGS = [
    "--chip", "esp32",
    "--port", PORT,
    "--baud", BAUD,
    "--before", "no_reset",
    "--after", "hard_reset",
    "write_flash", "-z",
    "0x1000", IMAGES[0][1],
    "0x8000", IMAGES[1][1],
    "0x10000", IMAGES[2][1],
]

deadline = time.time() + TIMEOUT
attempt = 0
print("waiting for bootloader on %s (%.0f s)..." % (PORT, TIMEOUT), flush=True)

while time.time() < deadline:
    attempt += 1
    print("=== attempt %d %s ===" % (attempt, time.strftime("%H:%M:%S")), flush=True)
    try:
        esptool.main(ARGS)
        print("FLASH_OK", flush=True)
        sys.exit(0)
    except SystemExit as exc:
        if exc.code == 0:
            print("FLASH_OK", flush=True)
            sys.exit(0)
    except Exception as exc:  # noqa: BLE001
        print("attempt failed:", exc, flush=True)
    finally:
        _close_ports()
    time.sleep(2)

print("FLASH_TIMEOUT", flush=True)
sys.exit(1)
