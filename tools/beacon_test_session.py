#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Сессия проверки маяка на железе (ПК подключён к точке платы).

1. Заливает свежую прошивку по espota и ждёт ребут.
2. Грузит маленький тестовый JPEG на SD.
3. Цифровой маяк: mode=1 (AFSK 1200), «передать сейчас», снимает прогресс.
4. SSTV-маяк: mode=0, «передать сейчас», снимает прогресс.
5. Выключает маяк и возвращает настройки.

Каждый шаг пишется JSON-строкой в beacon-test.log.
"""
import json
import pathlib
import subprocess
import sys
import time

import requests

BASE = "http://192.168.4.1"
SSID = "SSTV_LoRa32"
ROOT = pathlib.Path(r"C:\DATA\Vibecoding\SSTV_LoRa32")
LOG = ROOT / "beacon-test.log"
JPG = ROOT / "media" / "beacon" / "test_photo.jpg"


def log(kind, **kw):
    rec = {"t": time.strftime("%H:%M:%S"), "kind": kind, **kw}
    line = json.dumps(rec, ensure_ascii=False)
    print(line, flush=True)
    with LOG.open("a", encoding="utf-8") as f:
        f.write(line + "\n")


def status(timeout=4):
    return requests.get(BASE + "/api/status", timeout=timeout).json()


def wait_board(timeout=60):
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            return status(timeout=3)
        except Exception:  # noqa: BLE001
            time.sleep(1)
    return None


def reconnect():
    subprocess.run(["netsh", "wlan", "connect", f"name={SSID}", f"ssid={SSID}"],
                   capture_output=True, text=True)


def espota():
    cmd = [sys.executable, "-m", "platformio", "run", "-d", str(ROOT / "firmware"),
           "-e", "ota", "-t", "upload"]
    log("espota_start")
    try:
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=300)
        out = (res.stdout or "") + (res.stderr or "")
        keep = [ln for ln in out.splitlines()
                if any(k in ln for k in ("Uploading", "Success", "Error", "Result"))]
        log("espota_done", code=res.returncode, lines=keep[-8:])
    except subprocess.TimeoutExpired:
        log("espota_timeout")


def wait_new_build(old_fw, timeout=180):
    deadline = time.time() + timeout
    tries = 0
    while time.time() < deadline:
        time.sleep(3)
        try:
            st = status(timeout=4)
        except Exception:  # noqa: BLE001
            tries += 1
            if tries % 3 == 0:
                reconnect()
            continue
        if st.get("fw") and st.get("fw") != old_fw and st.get("up", 99999) < 150:
            return st
    return None


def poll_tx(seconds, step=0.7):
    out = []
    deadline = time.time() + seconds
    while time.time() < deadline:
        time.sleep(step)
        try:
            st = status(timeout=3)
        except Exception:  # noqa: BLE001
            continue
        out.append({"busy": st.get("busy"), "job": st.get("job"),
                    "tx": st.get("tx"), "bcn": st.get("bcn")})
    return out


def device_log():
    st = status()
    return [ln for ln in (st.get("log") or [])
            if any(k in ln for k in ("[BCN]", "[IMG]", "[SSTV]", "[TX]", "[AUD]"))]


def main():
    force = "--flash" in sys.argv[1:]
    st = wait_board()
    if st is None:
        log("error", msg="board not reachable")
        return 2
    old_fw = st.get("fw")
    log("before", fw=old_fw, bcn=st.get("bcn"), quiet=st.get("quiet"), proto=st.get("proto"))
    if force or "bcn" not in st:
        espota()
        st = wait_new_build(old_fw)
        if st is None:
            log("error", msg="no new build after espota")
            return 3
        log("after_flash", fw=st.get("fw"), uptime=st.get("up"), bcn=st.get("bcn"))
    else:
        log("already_new")

    orig = {"quiet": st.get("quiet"), "proto": st.get("proto")}

    if not JPG.exists():
        log("error", msg=f"missing {JPG}")
        return 4
    with JPG.open("rb") as fh:
        r = requests.post(BASE + "/api/upload",
                          files={"file": ("beacon_test.jpg", fh, "image/jpeg")}, timeout=120)
    log("upload", code=r.status_code, text=r.text[:80])
    files = requests.get(BASE + "/api/files", timeout=10).json().get("files", [])
    log("files", sizes={f.get("name"): f.get("size") for f in files})

    requests.get(BASE + "/api/settings", params={"quiet": 0, "proto": 4}, timeout=10)
    log("prepared", note="quiet=0, proto=4 (Robot 36)")

    # --- 1. цифровой маяк ---------------------------------------------------
    r = requests.get(BASE + "/api/beacon",
                     params={"en": 1, "min": 5, "mode": 1,
                             "list": "/beacon_test.jpg", "now": 1}, timeout=10)
    log("bcn_digital_start", code=r.status_code, text=r.text[:80])
    samples = poll_tx(20)
    log("bcn_digital_tx", samples=samples)
    log("bcn_digital_log", lines=device_log())

    requests.get(BASE + "/api/beacon", params={"en": 0}, timeout=10)
    time.sleep(1)

    # --- 2. SSTV-маяк -------------------------------------------------------
    r = requests.get(BASE + "/api/beacon",
                     params={"en": 1, "min": 5, "mode": 0,
                             "list": "/beacon_test.jpg", "now": 1}, timeout=10)
    log("bcn_sstv_start", code=r.status_code, text=r.text[:80])
    samples = poll_tx(55)
    log("bcn_sstv_tx", samples=samples)
    log("bcn_sstv_log", lines=device_log())

    # --- 3. прибраться ------------------------------------------------------
    requests.get(BASE + "/api/beacon", params={"en": 0}, timeout=10)
    requests.get(BASE + "/api/settings", params=orig, timeout=10)
    log("restored", orig=orig)
    log("done")
    return 0


if __name__ == "__main__":
    sys.exit(main())
