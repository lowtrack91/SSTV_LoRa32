#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Генерирует тестовые WAV: «Ода к радости» (Бетховен, общественное достояние).

Формат 8 кГц, 16 бит — прошивка проигрывает его без ресемплинга.

Запуск:
    python tools/make_test_wav.py            # моно, media/ode_to_joy.wav
    python tools/make_test_wav.py --stereo   # стерео, media/ode_to_joy_stereo.wav

Стерео-файл — проверка микширования «стерео -> моно»: в левом канале мелодия,
в правом та же мелодия октавой ниже. Если прошивка смешивает каналы, слышны
два голоса (мелодия + бас); если берёт только левый канал — один голос.
"""
import argparse
import math
import os
import struct
import wave

RATE = 8000
AMP = 9000.0

# ноты (Гц): C4, D4, E4, F4, G4
C, D, E, F, G = 261.63, 293.66, 329.63, 349.23, 392.00

# Ода к радости: (частота, длительность в долях)
MELODY = [
    (E, 1), (E, 1), (F, 1), (G, 1),
    (G, 1), (F, 1), (E, 1), (D, 1),
    (C, 1), (C, 1), (D, 1), (E, 1),
    (E, 1.5), (D, 0.5), (D, 2),
]

BEAT = 0.42  # секунд на долю


def note_samples(freq, seconds, amp=AMP):
    count = int(RATE * seconds)
    out = []
    for i in range(count):
        t = i / RATE
        # мягкая огибающая, чтобы не было щелчков
        env = 1.0
        fade = int(RATE * 0.02)
        if i < fade:
            env = i / fade
        elif i > count - fade:
            env = max(0.0, (count - i) / fade)
        out.append(int(amp * env * math.sin(2 * math.pi * freq * t)))
    return out


def melody_samples(transpose=1.0, amp=AMP):
    samples = []
    for freq, dur in MELODY:
        samples.extend(note_samples(freq * transpose, BEAT * dur, amp))
        samples.extend([0] * int(RATE * 0.02))  # пауза между нотами
    return samples


def write_wav(path, channels, frames):
    with wave.open(path, "wb") as w:
        w.setnchannels(channels)
        w.setsampwidth(2)
        w.setframerate(RATE)
        w.writeframes(b"".join(frames))
    print("written:", os.path.abspath(path))
    print("channels: %d, duration: %.1f s" % (channels, len(frames) / RATE))


def main():
    ap = argparse.ArgumentParser(description="Тестовые WAV для режима звука")
    ap.add_argument("--stereo", action="store_true",
                    help="стерео: мелодия + она же октавой ниже (проверка микширования)")
    args = ap.parse_args()

    base = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "media")
    os.makedirs(base, exist_ok=True)

    left = melody_samples()
    if args.stereo:
        # правый канал вдвое ниже и потише, чтобы микс не клиппился
        right = melody_samples(0.5, AMP * 0.7)
        n = max(len(left), len(right))
        left += [0] * (n - len(left))
        right += [0] * (n - len(right))
        frames = [struct.pack("<hh", l, r) for l, r in zip(left, right)]
        write_wav(os.path.join(base, "ode_to_joy_stereo.wav"), 2, frames)
    else:
        frames = [struct.pack("<h", s) for s in left]
        write_wav(os.path.join(base, "ode_to_joy.wav"), 1, frames)


if __name__ == "__main__":
    main()
