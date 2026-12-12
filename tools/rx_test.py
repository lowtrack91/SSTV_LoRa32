#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Сквозная проверка: запись с входа ПК + передача платы + декод SSTV.

    python tools/rx_test.py --port COM5 --mode r36 --seconds 45 --device 1

1. запускает запись с микрофонного входа;
2. через 2 с отправляет в Serial команды выбора протокола и передачу (o, 5, j);
3. ждёт конец и декодирует WAV в PNG (tools/sstv_codec.py).

Запускать интерпретатором из tools/.venv-audio.
"""
import argparse
import pathlib
import subprocess
import sys
import threading
import time
import wave

import numpy as np
import serial
import sounddevice as sd

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import sstv_codec  # noqa: E402


def record(path, device, seconds, on_start, tx_delay=1.5):
    fs = 44100
    frames = []

    def cb(indata, _n, _t, _status):
        frames.append(indata.copy())

    with sd.InputStream(device=device, channels=1, samplerate=fs, dtype="float32",
                        blocksize=1024, callback=cb):
        t0 = time.time()
        on_start()
        while time.time() - t0 < seconds:
            sd.sleep(100)
        sd.stop()
    x = np.concatenate(frames)[:, 0] if frames else np.zeros(1, dtype=np.float32)
    pcm = np.clip(x, -1, 1)
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(fs)
        w.writeframes((pcm * 32767).astype("<i2").tobytes())
    return float(np.abs(x).max()), float(np.sqrt((x ** 2).mean()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM5")
    ap.add_argument("--device", type=int, default=1)
    ap.add_argument("--mode", default="r36", choices=["r36", "m1"])
    ap.add_argument("--seconds", type=float, default=45.0)
    ap.add_argument("--out", default="rx_take.wav")
    ap.add_argument("--png", default="rx_take.png")
    ap.add_argument("--no-tx", action="store_true")
    ap.add_argument("--tx-delay", type=float, default=1.5)
    args = ap.parse_args()

    cmd = b"o\n5\nj\n" if args.mode == "r36" else b"o\n1\nj\n"
    ser = None
    if not args.no_tx:
        ser = serial.Serial(args.port, 115200, timeout=1)
        ser.dtr = False
        ser.rts = False
        time.sleep(0.2)

    def on_start():
        time.sleep(args.tx_delay)
        if ser is not None:
            ser.write(cmd)
            print("tx commands sent", flush=True)

    peak, rms = record(args.out, args.device, args.seconds, on_start, args.tx_delay)
    if ser is not None:
        ser.close()
    print("recorded %s: peak %.3f rms %.4f" % (args.out, peak, rms))

    x, fs = sstv_codec.load_wav(args.out)
    if args.mode == "r36":
        ok = sstv_codec.decode_robot(x, fs, args.png)
    else:
        ok = sstv_codec.decode_martin(x, fs, args.png)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
