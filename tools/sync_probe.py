#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Ищет последовательность линий DTR/RTS, после которой ROM-загрузчик ESP32
отвечает на sync-пакет esptool.

Запуск: python tools/sync_probe.py COM6
"""
import sys
import time
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM6"

# sync-пакет ROM: C0 00 08 24 00 00 00 00 00 07 07 12 20 + 0x55 * 24
SYNC = bytes([0xC0, 0x00, 0x08, 0x24, 0x00, 0x00, 0x00, 0x00,
              0x00, 0x07, 0x07, 0x12, 0x20] + [0x55] * 24)


def sync_test(name, pre):
    p = serial.Serial(PORT, 115200, timeout=0.2)
    p.dtr = False
    p.rts = False
    time.sleep(0.3)
    p.reset_input_buffer()
    for d, r, delay in pre:
        p.dtr = d
        p.rts = r
        time.sleep(delay)
    time.sleep(0.2)
    p.reset_input_buffer()
    p.write(SYNC)
    time.sleep(0.5)
    resp = p.read(64)
    print("%-34s -> %s" % (name, resp.hex()[:40] if resp else "NONE"))
    p.close()
    time.sleep(0.4)


sync_test("control (no lines touched)", [])
sync_test("DTR=1 + RTS reset", [(1, 0, 0.05), (1, 1, 0.15), (1, 0, 0.15)])
sync_test("RTS=1 + DTR reset", [(0, 1, 0.05), (1, 1, 0.15), (0, 1, 0.15)])
sync_test("both 1, release DTR", [(0, 1, 0.05), (1, 1, 0.15), (0, 1, 0.15)])
sync_test("both 1, release RTS", [(1, 0, 0.05), (1, 1, 0.15), (1, 0, 0.15)])
sync_test("both 1, release both", [(0, 0, 0.05), (1, 1, 0.15), (0, 0, 0.15)])
