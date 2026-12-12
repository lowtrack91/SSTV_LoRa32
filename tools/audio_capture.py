#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Запись звука с микрофонного/линейного входа ПК в WAV (16 бит, моно).

    python tools/audio_capture.py --list
    python tools/audio_capture.py --seconds 40 --out take.wav
    python tools/audio_capture.py --seconds 40 --out take.wav --device 1 --gain 2.0

Запускать интерпретатором из tools/.venv-audio (там numpy + sounddevice).
"""
import argparse
import sys
import wave

import numpy as np
import sounddevice as sd


def list_devices():
    for i, d in enumerate(sd.query_devices()):
        if d["max_input_channels"] > 0:
            print("%2d  %-45s in=%d  %.0f Hz" % (i, d["name"], d["max_input_channels"],
                                                 d["default_samplerate"]))
    print("default input:", sd.default.device[0])


def main():
    ap = argparse.ArgumentParser(description="Запись звука в WAV")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--device", type=int, default=None)
    ap.add_argument("--rate", type=int, default=44100)
    ap.add_argument("--seconds", type=float, default=40.0)
    ap.add_argument("--gain", type=float, default=1.0)
    ap.add_argument("--out", default="capture.wav")
    args = ap.parse_args()

    if args.list:
        list_devices()
        return 0

    device = args.device if args.device is not None else sd.default.device[0]
    frames = []
    block = 1024

    def cb(indata, _frames, _time, status):
        if status:
            print("status:", status, file=sys.stderr)
        frames.append(indata.copy())

    with sd.InputStream(device=device, channels=1, samplerate=args.rate,
                        dtype="float32", blocksize=block, callback=cb):
        total = int(args.seconds * args.rate)
        got = 0
        print("recording %.1f s from device %s (%s)..." %
              (args.seconds, device, sd.query_devices(device)["name"]), flush=True)
        while got < total:
            sd.sleep(200)
            got = sum(len(f) for f in frames)
        sd.stop()

    data = np.concatenate(frames)[:total] if frames else np.zeros(0, dtype=np.float32)
    peak = float(np.max(np.abs(data))) if len(data) else 0.0
    rms = float(np.sqrt(np.mean(data ** 2))) if len(data) else 0.0
    print("samples: %d, peak %.3f, rms %.4f" % (len(data), peak, rms))

    pcm = np.clip(data * args.gain, -1.0, 1.0)
    pcm16 = (pcm * 32767.0).astype("<i2")
    with wave.open(args.out, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(args.rate)
        w.writeframes(pcm16.tobytes())
    print("written:", args.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
