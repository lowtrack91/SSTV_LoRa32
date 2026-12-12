#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Сессия проверки Robot 36/72: заливает сборку и передаёт тестовую картинку.

1. espota -> ждём новую сборку.
2. proto=4 (Robot 36), команда 'martin' -> передача тестовой картинки (~36 с).
3. proto=5 (Robot 72), команда 'martin' -> передача (~72 с).
4. Возвращает proto и quiet.

ПК должен быть подключён к точке платы. Лог: robot-test.log.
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
LOG = ROOT / "robot-test.log"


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
        log("espota_done", code=res.returncode, lines=keep[-6:])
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


def wait_job_done(limit):
    deadline = time.time() + limit
    last = None
    while time.time() < deadline:
        time.sleep(1)
        try:
            st = status(timeout=4)
        except Exception:  # noqa: BLE001
            continue
        if not st.get("busy"):
            time.sleep(1.5)
            return st
        last = st
    return last


def main():
    force = "--flash" in sys.argv[1:]
    st = wait_board()
    if st is None:
        log("error", msg="board not reachable")
        return 2
    old_fw = st.get("fw")
    log("before", fw=old_fw, proto=st.get("proto"), quiet=st.get("quiet"))
    if force or old_fw is None:
        espota()
        st = wait_new_build(old_fw)
        if st is None:
            log("error", msg="no new build")
            return 3
        log("after_flash", fw=st.get("fw"), uptime=st.get("up"))
    else:
        log("already_new")

    orig_proto = st.get("proto", 0)
    orig_quiet = st.get("quiet", 1)
    requests.get(BASE + "/api/settings", params={"quiet": 0}, timeout=10)

    for proto, name, limit in ((4, "Robot 36", 60), (5, "Robot 72", 95)):
        if "--r36" in sys.argv[1:] and proto != 4:
            continue
        requests.get(BASE + "/api/settings", params={"proto": proto}, timeout=10)
        r = requests.get(BASE + "/api/cmd", params={"c": "martin"}, timeout=10)
        log("start", proto=proto, mode=name, code=r.status_code, text=r.text[:80])
        time.sleep(1)
        st2 = wait_job_done(limit)
        try:
            tail = [ln for ln in (st2 or {}).get("log", []) if "[SSTV]" in ln][-6:]
        except Exception:  # noqa: BLE001
            tail = []
        log("done", mode=name, log_tail=tail)
        time.sleep(1)

    requests.get(BASE + "/api/settings",
                 params={"proto": orig_proto, "quiet": 1 if orig_quiet else 0}, timeout=10)
    log("restored", proto=orig_proto, quiet=orig_quiet)
    log("done")
    return 0


if __name__ == "__main__":
    sys.exit(main())
