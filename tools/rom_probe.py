#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Перебирает комбинации DTR/RTS и проверяет, отвечает ли ROM-загрузчик ESP32.

Запуск: python tools/rom_probe.py COM6
"""
import sys
import time
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM6"


def probe(name, seq):
    p = serial.Serial(PORT, 115200, timeout=0.12)
    p.dtr = False
    p.rts = False
    time.sleep(0.25)
    p.reset_input_buffer()
    for (d, r, delay) in seq:
        p.dtr = d
        p.rts = r
        time.sleep(delay)
    time.sleep(0.15)
    p.write(b"\xc0" * 40)
    time.sleep(0.35)
    rom = p.read(64)
    p.write(b"i\n")
    time.sleep(0.25)
    app = p.read(64)
    rom_s = rom.hex()[:24] if rom else "NONE"
    app_s = app[:24].decode("utf-8", "replace").replace("\r", " ").replace("\n", " ")
    print("%-32s rom=%-26s app=%s" % (name, rom_s, app_s or "-"))
    p.close()
    time.sleep(0.3)


probe("hold DTR=1, pulse RTS", [(1, 0, 0.05), (1, 1, 0.12), (1, 0, 0.15)])
probe("hold RTS=1, pulse DTR", [(0, 1, 0.05), (1, 1, 0.12), (0, 1, 0.15)])
probe("RTS=1, DTR=1, release DTR", [(0, 1, 0.05), (1, 1, 0.12), (0, 1, 0.15)])
probe("DTR=1, RTS=1, release RTS", [(1, 0, 0.05), (1, 1, 0.12), (1, 0, 0.15)])
probe("DTR=0, RTS=1, release RTS", [(0, 0, 0.05), (0, 1, 0.12), (0, 0, 0.15)])
