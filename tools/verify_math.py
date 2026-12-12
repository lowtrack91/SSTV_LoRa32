#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Проверка числовой части проекта SSTV/FSK (SX1278, 32 МГц опора).

Запуск:  python tools/verify_math.py

Скрипт независимо от прошивки пересчитывает:
  * регистры FRF / BitRate / FDev для SX1278;
  * CRC-16/X.25 (контрольная точка 0x906E для "123456789");
  * кадр AX.25 UI, бит-стаффинг HDLC, NRZI, скремблер G3RUH (x^17+x^12+1);
  * тайминг Bell 202 (1200 бод, Fs = 16 кГц).

Полученные hex-векторы продублированы в aprs::selfTest() (src/aprs_ax25.h),
поэтому прошивка проверяет себя на старте теми же числами.
"""

FXOSC = 32_000_000
FRF_STEP = FXOSC / 2**19          # 61.03515625 Гц на 1 LSB
FDEV_STEP = FXOSC / 2**19

def frf_reg(hz):
    return int(round(hz / FRF_STEP))

def reg16(name, value, note=""):
    print(f"  {name:<12} 0x{value:04X}  ({value:>5})  {note}")

def ax25_addr(call, ssid=0, last=False, h=False):
    b = call.upper().ljust(6)[:6].encode("ascii")
    out = bytearray((c << 1) & 0xFE for c in b)
    ssid_byte = 0x60 | ((ssid & 0x0F) << 1)
    if last:
        ssid_byte |= 0x01
    if h:
        ssid_byte |= 0x80
    out.append(ssid_byte)
    return bytes(out)

def crc_x25(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return (~crc) & 0xFFFF

def hdlc_bits(frame, flags_before=3, flags_after=2):
    bits = []
    flag = [0, 1, 1, 1, 1, 1, 1, 0]          # 0x7E, младшим битом вперёд
    for _ in range(flags_before):
        bits += flag
    ones = 0
    for byte in frame:
        for i in range(8):
            bit = (byte >> i) & 1
            bits.append(bit)
            ones = ones + 1 if bit else 0
            if ones == 5:
                bits.append(0)
                ones = 0
    for _ in range(flags_after):
        bits += flag
    return bits

def nrzi(bits, prev=1):
    out = []
    for bit in bits:
        prev = prev if bit else 1 - prev
        out.append(prev)
    return out

def g3ruh_scramble(bits, state=0):
    out = []
    for bit in bits:
        fb = ((state >> 11) ^ (state >> 16)) & 1
        y = bit ^ fb
        state = ((state << 1) | y) & 0x1FFFF
        out.append(y)
    return out, state

def g3ruh_descramble(bits, state=0):
    out = []
    for bit in bits:
        fb = ((state >> 11) ^ (state >> 16)) & 1
        x = bit ^ fb
        state = ((state << 1) | bit) & 0x1FFFF
        out.append(x)
    return out

def build_ui(src, dst, digis, info, ctrl=0x03, pid=0xF0):
    body = bytearray()
    body += ax25_addr(dst, 0, last=False)
    body += ax25_addr(src[0], src[1], last=not digis)
    for i, (call, ssid) in enumerate(digis):
        body += ax25_addr(call, ssid, last=(i == len(digis) - 1), h=False)
    body += bytes([ctrl, pid])
    body += info
    fcs = crc_x25(body)
    return bytes(body) + bytes([fcs & 0xFF, fcs >> 8])

def main():
    print("=" * 74)
    print("1. SX1278, расчёт регистров (FXOSC = 32 МГц)")
    print("=" * 74)
    print(f"  шаг FRF/FDev = {FRF_STEP:.8f} Гц на LSB")
    for hz in (433_500_000, 144_800_000, 434_000_000):
        r = frf_reg(hz)
        print(f"  {hz/1e6:10.4f} МГц -> FRF = 0x{r:06X}  (проверка {r*FRF_STEP:.3f} Гц)")

    print("\n  Register 0x02/0x03 (BitRate):")
    for rate in (1200, 2400, 4800, 9600):
        r = int(round(FXOSC / rate))
        print(f"    {rate:5d} бод -> 0x{r:04X} = {r:5d}  (факт. {FXOSC/r:9.1f} бод)")

    print("\n  Register 0x04/0x05 (FDev):")
    for dev in (1200, 1900, 2400, 4800, 5000):
        r = int(round(dev / FDEV_STEP))
        print(f"    ±{dev:4d} Гц -> 0x{r:04X} = {r:3d}  (факт. {r*FDEV_STEP:8.1f} Гц)")

    print("\n  Значения из текущего промта (проверка):")
    for name, reg, real in (("0x0341", 0x0341, FXOSC / 0x0341),
                            ("0x0068", 0x0068, FXOSC / 0x0068)):
        print(f"    BitRate {name} -> {real:9.1f} бод")
    for name, reg in (("0x004B", 0x004B), ("0x012C", 0x012C)):
        print(f"    FDev {name} -> {reg * FDEV_STEP:9.1f} Гц")

    print()
    print("=" * 74)
    print("2. CRC-16/X.25")
    print("=" * 74)
    check = crc_x25(b"123456789")
    print(f'  CRC("123456789") = 0x{check:04X}  (эталон X.25 = 0x906E) '
          f'{"OK" if check == 0x906E else "FAIL"}')

    print()
    print("=" * 74)
    print("3. Кадр AX.25 UI: N0CALL-1>APRS,WIDE1-1  info=\">Test\"")
    print("=" * 74)
    src = ("N0CALL", 1)
    digis = [("WIDE1", 1)]
    frame = build_ui(src, "APRS", digis, b">Test")
    print("  кадр: " + " ".join(f"{b:02X}" for b in frame))
    print(f"  длина {len(frame)} байт, FCS = 0x{frame[-1] << 8 | frame[-2]:04X}")
    body = frame[:-2]
    print(f"  CRC тела = 0x{crc_x25(body):04X}")

    print("\n  Проверка стаффинга (не более 5 единиц подряд вне флагов):")
    bits = hdlc_bits(frame)
    run = mx = 0
    for b in bits:
        run = run + 1 if b else 0
        mx = max(mx, run)
    print(f"    бит всего {len(bits)}, макс. серия единиц = {mx} "
          f"({'OK' if mx <= 6 else 'FAIL - 6 допустимо только во флагах'})")

    print("\n  NRZI (первые 24 бита):")
    data_bits = hdlc_bits(frame)
    nz = nrzi(data_bits[:24])
    print("    " + "".join(str(b) for b in data_bits[:24]))
    print("    " + "".join(str(b) for b in nz))

    print("\n  G3RUH x^17+x^12+1: скремблирование и восстановление:")
    scram, st = g3ruh_scramble(data_bits[:64])
    desc = g3ruh_descramble(scram)
    print(f"    состояние после 64 бит = 0x{st:05X}, "
          f"восстановление {'OK' if desc == data_bits[:64] else 'FAIL'}")
    print(f"    первые байты скремблированного потока (LSB-first): "
          + " ".join(f"{sum(scram[i + k] << k for k in range(8)):02X}"
                     for i in range(0, 32, 8)))

    print()
    print("=" * 74)
    print("4. Тайминг Bell 202 / G3RUH")
    print("=" * 74)
    fs = 16000
    print(f"  AFSK 1200 бод при Fs={fs}: {fs/1200:.4f} сэмпла/бит "
          f"-> 3 бита = 40 сэмплов")
    print(f"  длительность бита: {1e6/1200:.1f} мкс, кадра 50 байт: "
          f"{50*10*(1e6/1200)/1000:.1f} мс (с флагами больше)")
    print(f"  9600 бод: {1e6/9600:.2f} мкс/бит, Fs={9600} Гц (1 сэмпл = 1 бит)")
    print(f"  допустимая ошибка PLL при 9600: ±{1e6/9600/4:.1f} мкс")

    print()
    print("=" * 74)
    print("5. Тестовые векторы для aprs::selfTest()")
    print("=" * 74)
    print(f'  kCrcVector   = 0x{check:04X}')
    print(f'  kFrameHex    = "{ " ".join(f"{b:02X}" for b in frame) }"')
    print(f'  kFrameFcs    = 0x{frame[-1] << 8 | frame[-2]:04X}')

    # --- те же действия, что в aprs::selfTest() ---
    nz_in = [1, 0, 1, 1, 0, 0, 1, 0, 1]
    print(f'  kNrziIn      = {{ {", ".join(map(str, nz_in))} }}')
    print(f'  kNrziOut     = {{ {", ".join(map(str, nrzi(nz_in)))} }}')
    scr, _ = g3ruh_scramble(hdlc_bits(frame)[:64])
    packed = bytes(sum(scr[i + k] << k for k in range(8)) for i in range(0, 32, 8))
    print(f'  kScr         = {{ {", ".join(f"0x{b:02X}" for b in packed)} }}')
    runs = 0
    mx = 0
    for b in hdlc_bits(frame):
        runs = runs + 1 if b else 0
        mx = max(mx, runs)
    print(f"  макс. серия единиц после стаффинга = {mx} (флаги дают 6)")


if __name__ == "__main__":
    main()
