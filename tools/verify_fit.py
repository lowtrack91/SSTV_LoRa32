#!/usr/bin/env python3
"""Проверка вписывания JPEG в буфер 160x120 без обрезки (host-модель).

Повторяет логику firmware/src/main.cpp:
  pickJpegScale -> fit_size -> jpegOutput (nearest-neighbor).
Проверяет, что:
  * целевой кадр не больше 160x120;
  * нет незаполненных пикселей (дыр);
  * пропорции сохраняются с точностью до округления.
"""

import sys

MAX_W, MAX_H = 160, 120


def pick_scale(w: int, h: int) -> int:
    s = 1
    while s < 8 and (w // s > 640 or h // s > 480):
        s *= 2
    return s


def fit_size(w: int, h: int) -> tuple[int, int, int, int]:
    scale = pick_scale(w, h)
    dw, dh = w // scale, h // scale
    tw, th = MAX_W, dh * MAX_W // dw
    if th > MAX_H:
        th = MAX_H
        tw = dw * MAX_H // dh
    return scale, dw, dh, max(1, tw), max(1, th)


def fill_holes(dw: int, dh: int, tw: int, th: int) -> int:
    """Сколько целевых пикселей не получило ни одного исходного."""
    filled = [[False] * tw for _ in range(th)]
    for sy in range(dh):
        py0 = sy * th // dh
        py1 = max(py0 + 1, (sy + 1) * th // dh)
        for sx in range(dw):
            px0 = sx * tw // dw
            px1 = max(px0 + 1, (sx + 1) * tw // dw)
            for py in range(py0, min(py1, th)):
                row = filled[py]
                for px in range(px0, min(px1, tw)):
                    row[px] = True
    return sum(row.count(False) for row in filled)


def main() -> int:
    cases = [
        (4000, 3000), (4000, 2250), (3000, 4000), (160, 120),
        (100, 100), (1280, 720), (1920, 1080), (5000, 5000), (100, 300),
    ]
    ok = True
    for w, h in cases:
        scale, dw, dh, tw, th = fit_size(w, h)
        holes = fill_holes(dw, dh, tw, th)
        aspect_src = w / h
        aspect_dst = tw / th
        err = abs(aspect_dst - aspect_src) / aspect_src
        good = (1 <= tw <= MAX_W and 1 <= th <= MAX_H and holes == 0 and err <= 0.03)
        ok = ok and good
        print(f"{w}x{h}: scale {scale}, decode {dw}x{dh} -> {tw}x{th}, "
              f"holes={holes}, aspect error={err * 100:.2f}% "
              f"{'OK' if good else 'FAIL'}")
    print("OK" if ok else "FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
