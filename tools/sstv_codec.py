#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Кодек SSTV (Robot 36 / Martin 1) для проверки передатчика по звуку.

    python tools/sstv_codec.py gen  --mode r36 --image test.png --out r36.wav
    python tools/sstv_codec.py dec  --mode r36 --wav take.wav --out decoded.png
    python tools/sstv_codec.py selftest

Запускать интерпретатором из tools/.venv-audio.
"""
import argparse
import pathlib
import sys
import wave

import numpy as np
from PIL import Image

SYNC = 1200.0
BLACK = 1500.0
WHITE = 2300.0
PORCH = 1900.0


def load_wav(path):
    w = wave.open(path, "rb")
    n, fs = w.getnframes(), w.getframerate()
    ch = w.getnchannels()
    x = np.frombuffer(w.readframes(n), dtype="<i2").astype(np.float64) / 32768.0
    if ch > 1:
        x = x.reshape(-1, ch).mean(axis=1)
    w.close()
    return x, fs


def save_wav(path, x, fs):
    pcm = np.clip(x, -1.0, 1.0)
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(fs)
        w.writeframes((pcm * 32767).astype("<i2").tobytes())


def analytic_phase(x, fs):
    """Фаза аналитического сигнала (Гильберт через FFT)."""
    n = len(x)
    spec = np.fft.fft(x)
    h = np.zeros(n)
    h[0] = 1.0
    if n % 2 == 0:
        h[1:n // 2] = 2.0
        h[n // 2] = 1.0
    else:
        h[1:(n + 1) // 2] = 2.0
    return np.unwrap(np.angle(np.fft.ifft(spec * h)))


def freq_between(phase, fs, t0, t1):
    n = len(phase) - 1
    i0 = min(max(int(t0 * fs), 0), n)
    i1 = min(max(int(t1 * fs), i0 + 1), n)
    dt = (i1 - i0) / fs
    if dt <= 0:
        return 1500.0
    return (phase[i1] - phase[i0]) / (2 * np.pi * dt)


def find_syncs(x, fs, min_ms=4.0, max_ms=14.0, sync_ms=9.0):
    """Возвращает времена начала sync-импульсов 1200 Гц.

    Сглаживание сдвигает края маски симметрично, поэтому центр плато точен:
    начало импульса = центр - sync_ms/2.
    """
    phase = analytic_phase(x, fs)
    f = np.diff(phase) * fs / (2 * np.pi)
    # сглаживание ~0.5 мс
    k = max(1, int(0.0005 * fs))
    if k > 1 and len(f) > k:
        f = np.convolve(f, np.ones(k) / k, mode="same")
    mask = np.abs(f - SYNC) < 70.0
    edges = np.flatnonzero(np.diff(np.concatenate(([0], mask.view(np.int8), [0]))))
    starts, ends = edges[0::2], edges[1::2]
    out = []
    for a, b in zip(starts, ends):
        dur = (b - a) / fs
        if min_ms / 1000.0 <= dur <= max_ms / 1000.0:
            center = (a + b) / 2.0 / fs
            out.append(center - sync_ms / 2000.0)
    return np.array(out), phase


def value(f):
    return np.clip((f - BLACK) / (WHITE - BLACK) * 255.0, 0, 255)


def decode_robot(x, fs, out_png, lines=240):
    syncs, phase = find_syncs(x, fs)
    if len(syncs) < lines // 2:
        print("sync найдено %d — мало для %d строк" % (len(syncs), lines))
        return False
    syncs = syncs[-lines:] if len(syncs) > lines else syncs
    # уточняем длину строки по медианному интервалу
    if len(syncs) > 4:
        line_len = float(np.median(np.diff(syncs)))
    else:
        line_len = 0.150
    print("sync: %d, строка %.4f с" % (len(syncs), line_len))
    y_img = np.zeros((lines, 320))
    cr_img = np.zeros((lines, 320))
    cb_img = np.zeros((lines, 320))
    for k, s in enumerate(syncs):
        y0 = s + 0.009 + 0.003
        for i in range(320):
            t0 = y0 + i * 0.088 / 320
            y_img[k, i] = value(freq_between(phase, fs, t0, t0 + 0.088 / 320))
        m0 = y0 + 0.088
        c0 = m0 + 0.0045 + 0.0015
        for i in range(160):
            t0 = c0 + i * 0.044 / 160
            v = value(freq_between(phase, fs, t0, t0 + 0.044 / 160))
            if k % 2 == 0:
                cr_img[k, i * 2:i * 2 + 2] = v
            else:
                cb_img[k, i * 2:i * 2 + 2] = v
    # хрома общая для пары строк: Cr с чётной, Cb с нечётной
    for k in range(0, lines - 1, 2):
        cr_img[k + 1] = cr_img[k]
        cb_img[k] = cb_img[k + 1]
    r = y_img + 1.402 * (cr_img - 128)
    b = y_img + 1.773 * (cb_img - 128)
    g = (y_img - 0.299 * r - 0.114 * b) / 0.587
    rgb = np.stack([r, g, b], axis=-1)
    Image.fromarray(np.clip(rgb, 0, 255).astype(np.uint8)).save(out_png)
    print("written:", out_png)
    return True


def decode_martin(x, fs, out_png, lines=256):
    syncs, phase = find_syncs(x, fs, min_ms=3.0, max_ms=7.0, sync_ms=4.862)
    if len(syncs) < lines // 2:
        print("sync найдено %d — мало" % len(syncs))
        return False
    syncs = syncs[-lines:]
    img = np.zeros((lines, 320, 3))
    for k, s in enumerate(syncs):
        t = s + 0.004862 + 0.000572
        for ch in (1, 2, 0):          # G, B, R
            for i in range(320):
                t0 = t + i * 0.146432 / 320
                img[k, i, ch] = value(freq_between(phase, fs, t0, t0 + 0.146432 / 320))
            t += 0.146432 + 0.000572
    Image.fromarray(np.clip(img, 0, 255).astype(np.uint8)).save(out_png)
    print("written:", out_png)
    return True


# ---------------------------------------------------------------------------
# Генератор (для самопроверки без радио)
# ---------------------------------------------------------------------------
def tone(freq, dur, fs, phase):
    n = int(round(dur * fs))
    t = np.arange(n) / fs
    sig = np.sin(2 * np.pi * freq * t + phase)
    return sig, 2 * np.pi * freq * dur + phase


def synth(segments, fs=44100):
    """Непрерывная фаза по списку (частота, длительность) — без накопления ошибки."""
    durs = np.array([d for _, d in segments], dtype=np.float64)
    total = float(durs.sum())
    n = int(round(total * fs))
    t = np.arange(n) / fs
    bounds = np.concatenate(([0.0], np.cumsum(durs)))
    idx = np.clip(np.searchsorted(bounds, t, side="right") - 1, 0, len(segments) - 1)
    freqs = np.array([f for f, _ in segments], dtype=np.float64)[idx]
    phase = 2 * np.pi * np.cumsum(freqs) / fs
    return np.sin(phase)


def gen_robot(img, fs=44100):
    a = np.asarray(img.convert("RGB"), dtype=np.float64)
    h, w, _ = a.shape
    y = 0.299 * a[..., 0] + 0.587 * a[..., 1] + 0.114 * a[..., 2]
    cr = 128 + 0.713 * (a[..., 0] - y)
    cb = 128 + 0.564 * (a[..., 2] - y)
    segs = []
    for k in range(h):
        segs.append((SYNC, 0.009))
        segs.append((BLACK, 0.003))
        for i in range(320):
            v = y[k, int(i * w / 320)]
            segs.append((BLACK + v / 255 * 800, 0.088 / 320))
        segs.append((BLACK if k % 2 == 0 else WHITE, 0.0045))
        segs.append((PORCH, 0.0015))
        for i in range(160):
            v = (cr[k, int(i * w / 160)] if k % 2 == 0 else cb[k, int(i * w / 160)])
            segs.append((BLACK + v / 255 * 800, 0.044 / 160))
    return synth(segs, fs)


def test_pattern(w=320, h=240):
    img = np.zeros((h, w, 3), dtype=np.uint8)
    colors = [(255, 255, 255), (255, 255, 0), (0, 255, 255), (0, 255, 0),
              (255, 0, 255), (255, 0, 0), (0, 0, 255), (0, 0, 0)]
    for y in range(h):
        for x in range(w):
            if y < h * 2 // 3:
                img[y, x] = colors[min(x // (w // 8), 7)]
            else:
                g = int((x * 255) / (w - 1))
                img[y, x] = (g, g, g)
    return Image.fromarray(img)


def selftest():
    fs = 44100
    out_dir = pathlib.Path(__file__).resolve().parent.parent / "media" / "selftest"
    out_dir.mkdir(parents=True, exist_ok=True)
    img = test_pattern()
    print("генерация R36...")
    sig = gen_robot(img, fs)
    save_wav(str(out_dir / "selftest_r36.wav"), sig * 0.9, fs)
    print("декодирование...")
    ok = decode_robot(sig, fs, str(out_dir / "selftest_r36.png"))
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["gen", "dec", "selftest"])
    ap.add_argument("--mode", default="r36", choices=["r36", "m1"])
    ap.add_argument("--image")
    ap.add_argument("--wav")
    ap.add_argument("--out", default="out.png")
    args = ap.parse_args()
    if args.cmd == "selftest":
        return selftest()
    if args.cmd == "gen":
        img = Image.open(args.image)
        fs = 44100
        sig = gen_robot(img, fs) if args.mode == "r36" else None
        if sig is None:
            print("генерация Martin 1 не поддерживается")
            return 2
        save_wav(args.wav, sig * 0.9, fs)
        return 0
    x, fs = load_wav(args.wav)
    if args.mode == "r36":
        return 0 if decode_robot(x, fs, args.out) else 1
    return 0 if decode_martin(x, fs, args.out) else 1


if __name__ == "__main__":
    sys.exit(main())
