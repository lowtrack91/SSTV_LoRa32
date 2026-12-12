#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Ищет, с какого входа ПК слышно радио: пишет по очереди с каждого устройства
и одновременно даёт плате команду 'v' (лестница 1500–2300 Гц, 9 с).

    python tools/probe_audio_inputs.py --port COM5 --devices 1 5 9 13
"""
import argparse
import sys
import time

import numpy as np
import serial
import sounddevice as sd


def energy_band(x, fs, lo, hi):
    S = np.abs(np.fft.rfft(x))
    f = np.fft.rfftfreq(len(x), 1.0 / fs)
    return float(S[(f >= lo) & (f <= hi)].sum())


def probe(dev, port, seconds, start_delay, rate):
    fs = rate
    frames = []

    def cb(indata, _n, _t, status):
        frames.append(indata.copy())

    ser = serial.Serial(port, 115200, timeout=1)
    ser.dtr = False
    ser.rts = False
    time.sleep(0.2)

    with sd.InputStream(device=dev, channels=1, samplerate=fs, dtype="float32",
                        blocksize=1024, callback=cb):
        t0 = time.time()
        sent = False
        while time.time() - t0 < seconds:
            if not sent and time.time() - t0 >= start_delay:
                ser.write(b"v\n")
                sent = True
            sd.sleep(50)
        sd.stop()
    ser.close()

    x = np.concatenate(frames)[:, 0] if frames else np.zeros(1, dtype=np.float32)
    peak = float(np.max(np.abs(x)))
    band = energy_band(x, fs, 1500, 2300)
    band_lo = energy_band(x, fs, 200, 1200)
    print("dev %2d: peak %.4f  band1500-2300 %.0f  band200-1200 %.0f" %
          (dev, peak, band, band_lo), flush=True)
    return band


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM5")
    ap.add_argument("--devices", type=int, nargs="+", default=[1, 5, 9, 13])
    ap.add_argument("--seconds", type=float, default=12.0)
    ap.add_argument("--delay", type=float, default=2.0)
    ap.add_argument("--rate", type=int, default=44100)
    args = ap.parse_args()

    for dev in args.devices:
        try:
            name = sd.query_devices(dev)["name"]
        except Exception:  # noqa: BLE001
            continue
        print("--- %d: %s" % (dev, name), flush=True)
        try:
            probe(dev, args.port, args.seconds, args.delay, args.rate)
        except Exception as exc:  # noqa: BLE001
            print("   failed:", exc, flush=True)
        time.sleep(1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
