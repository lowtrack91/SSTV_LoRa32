#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Готовит JPEG для цифрового режима маяка (он же — быстрое SSTV-превью).

Цифровой маяк передаёт файл целиком в память, поэтому нужен небольшой JPEG:
160x120, качество 60 — обычно 4–8 КБ (предел прошивки 32 768 Б).

    python tools/make_beacon_jpg.py photo.jpg
    python tools/make_beacon_jpg.py *.jpg --outdir media/beacon --width 160
"""
import argparse
import os
import sys

try:
    from PIL import Image
except ImportError:
    print("Нужен Pillow:  python -m pip install pillow")
    sys.exit(2)

LIMIT = 32768


def convert(src, dst, width, quality):
    img = Image.open(src).convert("RGB")
    height = max(1, width * 3 // 4)
    img.thumbnail((width, height))
    img.save(dst, "JPEG", quality=quality, optimize=True)
    size = os.path.getsize(dst)
    return size, img.size


def main():
    ap = argparse.ArgumentParser(description="JPEG для цифрового маяка")
    ap.add_argument("files", nargs="+")
    ap.add_argument("--outdir", default="media/beacon")
    ap.add_argument("--width", type=int, default=160)
    ap.add_argument("--quality", type=int, default=60)
    args = ap.parse_args()

    os.makedirs(args.outdir, exist_ok=True)
    bad = 0
    for src in args.files:
        name = os.path.splitext(os.path.basename(src))[0] + ".jpg"
        dst = os.path.join(args.outdir, name)
        size, dim = convert(src, dst, args.width, args.quality)
        note = "ok" if size <= LIMIT else "СЛИШКОМ БОЛЬШОЙ — уменьшите --quality/--width"
        if size > LIMIT:
            bad += 1
        print("%s -> %s: %dx%d, %d Б (%s)" % (src, dst, dim[0], dim[1], size, note))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
