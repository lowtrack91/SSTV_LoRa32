#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Определяет, какая линия (DTR/RTS) управляет EN и GPIO0, по появлению
загрузочного лога ESP32 на COM-порту.

Запуск: python tools/line_probe.py COM6
"""
import sys
import time
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM6"


def read_for(port, seconds):
    end = time.time() + seconds
    data = b""
    while time.time() < end:
        data += port.read(256)
    return data.decode("utf-8", "replace")


def main():
    port = serial.Serial(PORT, 115200, timeout=0.15)
    port.dtr = False
    port.rts = False
    time.sleep(0.4)
    port.reset_input_buffer()

    print("baseline (no lines):", "BOOT" if "boot:0x" in read_for(port, 0.8) else "quiet")

    def pulse(name, dtr, rts_reset=True):
        port.dtr = dtr
        port.rts = True
        time.sleep(0.15)
        port.rts = False
        time.sleep(0.35)
        log = read_for(port, 0.9)
        mode = ""
        for ln in log.splitlines():
            if ln.startswith("rst:") or ln.startswith("boot:"):
                mode = ln.strip()
        booted = "boot:0x" in log
        print(f"{name}: {'BOOT ' + mode if booted else 'SILENT (download mode?)'}")
        return booted

    pulse("RTS-only pulse (DTR=0)", False)
    pulse("RTS pulse with DTR=0", False)
    pulse("RTS pulse with DTR=1", True)
    port.dtr = False
    port.close()


if __name__ == "__main__":
    main()
