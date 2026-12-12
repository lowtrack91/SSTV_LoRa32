#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Собирает изображение из цифровых кадров маяка SSTV LoRa32.

Прошивка в цифровом режиме режет JPEG на кадры AX.25 UI с информационным полем

    !IMG <id16> <total> <idx> <base64 от 128 Б>

Приёмник (Direwolf или любой декодер AX.25) пишет принятые кадры в текстовый
файл; этот скрипт склеивает их по id и idx и восстанавливает JPEG.

    python tools/rx_beacon.py --log capture.txt --out picture.jpg
    python tools/rx_beacon.py --selftest

--selftest режет файл по тому же правилу, что прошивка, и проверяет, что
сборка возвращает байт-в-байт исходник (проверка формата без радио).
"""
import argparse
import base64
import collections
import os
import re
import sys

CHUNK = 128
HEADER_RE = re.compile(r"!IMG\s+([0-9A-Fa-f]{4})\s+(\d+)\s+(\d+)\s+([A-Za-z0-9+/=]+)")


def unwrap(text):
    """Direwolf может переносить длинные строки — склеиваем разрыв внутри base64."""
    return re.sub(r"(?<=[A-Za-z0-9+/=])\r?\n(?=\s*[A-Za-z0-9+/=])", "", text)


def parse_frames(text):
    """Возвращает {id: {idx: bytes}} по всем найденным кадрам."""
    frames = collections.defaultdict(dict)
    totals = {}
    for m in HEADER_RE.finditer(unwrap(text)):
        fid, total, idx, payload = m.group(1).upper(), int(m.group(2)), int(m.group(3)), m.group(4)
        try:
            data = base64.b64decode(payload, validate=True)
        except Exception:  # noqa: BLE001
            continue
        frames[fid][idx] = data
        totals[fid] = total
    out = {}
    for fid, chunks in frames.items():
        total = totals[fid]
        missing = [i for i in range(total) if i not in chunks]
        if missing:
            print("id %s: %d/%d кадров, нет: %s" % (fid, len(chunks), total, missing[:10]))
            continue
        out[fid] = b"".join(chunks[i] for i in range(total))
    return out


def build_frames(data, fid="3F2A", chunk=CHUNK):
    """То же разбиение, что в прошивке (doImageTx)."""
    total = (len(data) + chunk - 1) // chunk
    lines = []
    for idx in range(total):
        part = data[idx * chunk:(idx + 1) * chunk]
        b64 = base64.b64encode(part).decode("ascii")
        lines.append("!IMG %s %d %d %s" % (fid, total, idx, b64))
    return lines


def selftest(path):
    data = open(path, "rb").read()
    data = data[:8 * 1024]
    lines = build_frames(data)
    text = "\n".join(lines)
    # имитируем перенос строки внутри base64 (как это делает Direwolf)
    first = text.split("\n", 1)[0]
    cut = max(10, len(first) - 40)
    text = first[:cut] + "\n" + first[cut:] + "\n" + text.split("\n", 1)[1]
    got = parse_frames(text)
    if "3F2A" not in got:
        print("FAIL: кадры не собрались")
        return 1
    if got["3F2A"] != data:
        print("FAIL: байты не совпали (%d vs %d)" % (len(got["3F2A"]), len(data)))
        return 1
    print("OK: %d Б, %d кадров, сборка совпала" % (len(data), len(lines)))
    return 0


def main():
    ap = argparse.ArgumentParser(description="Приёмник цифрового маяка")
    ap.add_argument("--log", help="текстовый лог принятых кадров")
    ap.add_argument("--out", help="куда сохранить JPEG")
    ap.add_argument("--selftest", action="store_true", help="проверка формата без радио")
    ap.add_argument("--selftest-file", default=os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "..", "media", "ode_to_joy_stereo.wav"))
    args = ap.parse_args()

    if args.selftest:
        return selftest(args.selftest_file)
    if not args.log:
        ap.print_help()
        return 2

    text = open(args.log, "r", encoding="utf-8", errors="replace").read()
    images = parse_frames(text)
    if not images:
        print("кадры !IMG не найдены")
        return 1
    for i, (fid, data) in enumerate(images.items()):
        path = args.out or ("beacon_%s.jpg" % fid)
        if len(images) > 1:
            path = "%s_%s.jpg" % (os.path.splitext(path)[0], fid)
        with open(path, "wb") as f:
            f.write(data)
        kind = "JPEG" if data[:2] == b"\xff\xd8" else "не JPEG"
        print("id %s: %d Б, %s -> %s" % (fid, len(data), kind, path))
    return 0


if __name__ == "__main__":
    sys.exit(main())
