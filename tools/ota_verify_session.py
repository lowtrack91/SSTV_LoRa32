#!/usr/bin/env python3
"""One AP session: flash over espota if needed, verify the new firmware, then
exercise the audio mode (upload the stereo test WAV, play it by name, poll progress).

Run only while the PC is connected to the board's SoftAP (192.168.4.1).
Writes JSON lines to ota-verify.log for later reading.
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
LOG = ROOT / "ota-verify.log"
FW = ROOT / "firmware" / ".pio" / "build" / "ota" / "firmware.bin"
WAV = ROOT / "media" / "ode_to_joy_stereo.wav"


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


def espota():
    cmd = [sys.executable, "-m", "platformio", "run", "-d", str(ROOT / "firmware"),
           "-e", "ota", "-t", "upload"]
    log("espota_start")
    try:
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=300)
        out = (res.stdout or "") + (res.stderr or "")
        keep = [ln for ln in out.splitlines()
                if any(k in ln for k in ("Uploading", "Success", "Error", "error",
                                         "invitation", "Authenticating", "Result"))]
        log("espota_done", code=res.returncode, lines=keep[-12:])
    except subprocess.TimeoutExpired:
        log("espota_timeout")


def reconnect():
    log("reconnect_ap")
    subprocess.run(["netsh", "wlan", "connect", f"name={SSID}", f"ssid={SSID}"],
                   capture_output=True, text=True)


def wait_new_build(timeout=180):
    deadline = time.time() + timeout
    tries = 0
    while time.time() < deadline:
        time.sleep(3)
        try:
            st = status(timeout=4)
        except Exception:  # noqa: BLE001
            tries += 1
            if tries % 4 == 0:
                reconnect()
            continue
        if st.get("fw") and st.get("up", 99999) < 150:
            return st
    return None


def main():
    st = wait_board()
    if st is None:
        log("error", msg="board not reachable")
        return 2

    log("before", fw=st.get("fw"), has_k=isinstance(st.get("tx"), dict) and "k" in st["tx"],
        uptime=st.get("up"), heap=st.get("heap"), sdfree=st.get("sdfree"),
        quiet=st.get("quiet"))

    if not st.get("fw"):
        espota()
        st = wait_new_build()
        if st is None:
            log("error", msg="board did not come back with the new build")
            return 4
        log("after_flash", fw=st.get("fw"), uptime=st.get("up"), heap=st.get("heap"),
            sdfree=st.get("sdfree"))
    else:
        log("already_new_build", note="skip flashing")

    files = requests.get(BASE + "/api/files", timeout=10).json()
    log("files_before", sizes={f.get("name"): f.get("size") for f in files.get("files", [])})

    try:
        with WAV.open("rb") as fh:
            r = requests.post(BASE + "/api/upload",
                              files={"file": (WAV.name, fh, "audio/wav")}, timeout=180)
        log("upload_response", code=r.status_code, text=r.text[:120])
    except Exception as exc:  # noqa: BLE001
        log("upload_exception", msg=str(exc))

    time.sleep(1)
    files = requests.get(BASE + "/api/files", timeout=10).json()
    sizes = {f.get("name"): f.get("size") for f in files.get("files", [])}
    log("files_after", sizes=sizes)
    stereo_ok = sizes.get("ode_to_joy_stereo.wav", 0) == WAV.stat().st_size
    log("stereo_uploaded", ok=stereo_ok, size=sizes.get("ode_to_joy_stereo.wav"))

    orig_quiet = st.get("quiet")
    requests.get(BASE + "/api/settings", params={"quiet": 0}, timeout=10)
    time.sleep(0.5)

    target = "/ode_to_joy_stereo.wav" if stereo_ok else "/ode_to_joy.wav"
    r = requests.get(BASE + "/api/txfile", params={"name": target}, timeout=10)
    log("play", target=target, code=r.status_code, text=r.text[:120])

    samples = []
    for _ in range(16):
        time.sleep(0.8)
        try:
            samples.append(status(timeout=4).get("tx", {}))
        except Exception:  # noqa: BLE001
            continue
    log("tx_progress", samples=samples)

    st2 = status()
    log("device_log", lines=[ln for ln in (st2.get("log") or [])
                             if any(k in ln for k in ("[AUD]", "[UP]", "[OTA]"))])

    requests.get(BASE + "/api/settings",
                 params={"quiet": 1 if orig_quiet else 0}, timeout=10)
    log("quiet_restored", value=orig_quiet)
    log("done")
    return 0


if __name__ == "__main__":
    sys.exit(main())
