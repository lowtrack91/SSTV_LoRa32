#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""esptool с перепутанными DTR/RTS.

На этом USB-адаптере DTR управляет EN, а RTS — GPIO0 (обратно стандартной
схеме esptool). Скрипт подменяет местами две низкоуровневые операции и
передаёт остальные аргументы в esptool без изменений.

Пример:
  python tools/flash_swapped.py --chip esp32 --port COM6 --baud 115200 \
      write_flash -z 0x1000 bootloader.bin 0x8000 partitions.bin 0x10000 firmware.bin
"""
import os
import sys

# esptool лежит в пакетах PlatformIO, а не в venv
_esp_tool = os.path.join(os.path.expanduser("~"), ".platformio", "packages", "tool-esptoolpy")
if os.path.isdir(_esp_tool):
    sys.path.insert(0, _esp_tool)

import esptool
from esptool.reset import ResetStrategy

_dtr, _rts = ResetStrategy._setDTR, ResetStrategy._setRTS
ResetStrategy._setDTR = lambda self, state: _rts(self, state)
ResetStrategy._setRTS = lambda self, state: _dtr(self, state)

if __name__ == "__main__":
    sys.exit(esptool.main(sys.argv[1:]))
