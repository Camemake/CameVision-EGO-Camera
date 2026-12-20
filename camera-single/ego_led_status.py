#!/usr/bin/env python3
"""CameVision Ego status lamp on the main RGB LED.

D1 is common-anode. The LED class is active-low, so brightness 0 is dark
and brightness max is lit. Each color is a steady full channel. One process
owns status:red, status:green, and status:blue.

The lamp follows the parts a unit always has: cameras, IMUs, Wi-Fi, recording.
"""
from __future__ import annotations

import os
import signal
import subprocess
import threading
import time
from pathlib import Path

STATE = Path("/tmp/ego-led-state")
LEDS = (
    Path("/sys/class/leds/status:red"),
    Path("/sys/class/leds/status:green"),
    Path("/sys/class/leds/status:blue"),
)

# Steady colors. Channels are fully on or fully off.
WHITE = (1, 1, 1)
BLUE = (0, 0, 1)
RED = (1, 0, 0)
YELLOW = (1, 1, 0)
CYAN = (0, 1, 1)
GREEN = (0, 1, 0)
MAGENTA = (1, 0, 1)

HOLD = {
    "boot": WHITE,
    "usb-wait": BLUE,
    "no-camera": RED,
    "partial": YELLOW,
    "cyan": CYAN,
    "green": GREEN,
    "record": MAGENTA,
}
FLASH = Path("/tmp/ego-led-flash")
FLASH_COLORS = (
    ("red", RED),
    ("green", GREEN),
    ("blue", BLUE),
    ("yellow", YELLOW),
    ("cyan", CYAN),
    ("magenta", MAGENTA),
    ("white", WHITE),
)


def take_flash(lamp) -> bool:
    try:
        if not FLASH.is_file() or FLASH.read_text(encoding="utf-8").strip() != "go":
            return False
    except OSError:
        return False
    names = []
    for name, rgb in FLASH_COLORS:
        lamp.set(rgb)
        names.append(name)
        time.sleep(0.3)
    try:
        FLASH.write_text("done " + " ".join(names) + "\n", encoding="utf-8")
    except OSError:
        pass
    return True


class Sense:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.usb = False
        self.stereo = False
        self.fps = 0.0
        self.rec = False
        self.cams = 0
        self.imus = 0
        self.wifi = False
        self.grace = True

    def snapshot(self) -> dict:
        with self.lock:
            return {
                "usb": self.usb,
                "stereo": self.stereo,
                "fps": self.fps,
                "rec": self.rec,
                "cams": self.cams,
                "imus": self.imus,
                "wifi": self.wifi,
                "grace": self.grace,
            }


def _read(path: Path) -> str:
    try:
        return path.read_text(encoding="utf-8", errors="replace").strip()
    except OSError:
        return ""


def _run(args: list[str], timeout: float = 2.0) -> str:
    try:
        r = subprocess.run(args, capture_output=True, text=True, timeout=timeout)
    except (OSError, subprocess.TimeoutExpired):
        return ""
    return ((r.stdout or "") + (r.stderr or "")).strip()


def _http(port: int, path: str, timeout: float = 0.4) -> str:
    import socket

    try:
        s = socket.create_connection(("127.0.0.1", port), timeout)
    except OSError:
        return ""
    try:
        s.settimeout(timeout)
        s.sendall(f"GET {path} HTTP/1.0\r\nHost: 127.0.0.1\r\n\r\n".encode())
        buf = b""
        while b"\r\n\r\n" not in buf and len(buf) < 8000:
            chunk = s.recv(2000)
            if not chunk:
                break
            buf += chunk
        body = buf.split(b"\r\n\r\n", 1)[-1]
        while len(body) < 4000:
            try:
                chunk = s.recv(2000)
            except OSError:
                break
            if not chunk:
                break
            body += chunk
        return body.decode("utf-8", "replace")
    except OSError:
        return ""
    finally:
        s.close()


def _json_num(text: str, key: str) -> float:
    import json

    try:
        value = json.loads(text).get(key, 0)
        return float(value or 0)
    except (ValueError, TypeError):
        return 0.0


def _imus() -> int:
    n = 0
    root = Path("/sys/bus/iio/devices")
    if root.is_dir():
        for dev in root.glob("iio:device*"):
            if "lsm6dsv_accel" not in _read(dev / "name"):
                continue
            if _read(dev / "in_accel_z_raw"):
                n += 1
    if n >= 2:
        return n
    try:
        alive = int(Path("/tmp/ego-imu-count").read_text().strip() or "0")
    except (OSError, ValueError):
        alive = 0
    return max(n, alive)


def _cams() -> int:
    n = 0
    for node in ("3-0030", "6-0030"):
        name = _read(Path("/sys/bus/i2c/devices") / node / "name")
        if "sc233" in name:
            n += 1
    return n


def _wifi() -> bool:
    text = _run(["wpa_cli", "-i", "wlan0", "status"], 1.5)
    return "wpa_state=COMPLETED" in text


def _stereo() -> bool:
    text = _run(["ps"], 1.5)
    return "ego_stereo.py" in text


def sampler(sense: Sense, stop: threading.Event) -> None:
    stereo_since = 0.0
    while not stop.is_set():
        now = time.monotonic()
        stat = _http(8081, "/stat")
        fps = _json_num(stat, "color_fps") if stat else 0.0
        rec = _json_num(stat, "rec_on") >= 1.0 if stat else False
        stereo = _stereo()
        if stereo and stereo_since <= 0.0:
            stereo_since = now
        if not stereo:
            stereo_since = 0.0
        with sense.lock:
            sense.usb = _read(Path("/sys/class/udc/21500000.usb/state")) == "configured"
            sense.stereo = stereo
            sense.fps = fps
            sense.rec = rec
            sense.cams = _cams()
            sense.imus = _imus()
            sense.wifi = _wifi()
            sense.grace = stereo_since <= 0.0 or (now - stereo_since) < 4.0
        stop.wait(0.5)


def choose(s: dict) -> str:
    streaming = s["fps"] >= 2.0
    if s["rec"] and (streaming or s["stereo"]):
        return "record"
    if not streaming:
        if s["grace"] or not s["stereo"]:
            return "usb-wait" if s["usb"] else "boot"
        return "no-camera"
    need = 1 if s["cams"] <= 1 else 2
    if s["cams"] < need or s["imus"] < need:
        return "partial"
    if s["wifi"]:
        return "green"
    return "cyan"


class Lamp:
    def __init__(self) -> None:
        self.max = []
        self.files = []
        self.last = [-1, -1, -1]
        for led in LEDS:
            mx = _read(led / "max_brightness") or "1"
            try:
                self.max.append(max(1, int(mx)))
            except ValueError:
                self.max.append(1)
            try:
                (led / "trigger").write_text("none\n", encoding="utf-8")
            except OSError:
                pass
            self.files.append(led / "brightness")
        self.set((0, 0, 0))

    def set(self, rgb: tuple[int, int, int]) -> None:
        for i, on in enumerate(rgb):
            bit = 1 if on else 0
            if bit == self.last[i]:
                continue
            try:
                self.files[i].write_text(str(self.max[i] if bit else 0), encoding="utf-8")
            except OSError:
                continue
            self.last[i] = bit


def claim() -> bool:
    pidf = Path("/tmp/ego-led.pid")
    try:
        old = int(pidf.read_text(encoding="utf-8").strip())
    except (OSError, ValueError):
        old = 0
    if old and Path(f"/proc/{old}").is_dir():
        try:
            cmd = Path(f"/proc/{old}/cmdline").read_bytes()
        except OSError:
            cmd = b""
        if b"ego_led_status" in cmd and old != os.getpid():
            return False
    pidf.write_text(str(os.getpid()) + "\n", encoding="utf-8")
    return True


def daemonize() -> None:
    if os.fork() > 0:
        os._exit(0)
    os.setsid()
    if os.fork() > 0:
        os._exit(0)
    null = os.open("/dev/null", os.O_RDWR)
    os.dup2(null, 0)
    log = os.open("/tmp/ego-led.log", os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o644)
    os.dup2(log, 1)
    os.dup2(log, 2)
    if null > 2:
        os.close(null)
    if log > 2:
        os.close(log)


def _stop(_signum, _frame) -> None:
    raise SystemExit


def main() -> None:
    daemonize()
    if not claim():
        return
    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)
    try:
        Path("/sys/class/gpio/unexport").write_text("7\n", encoding="utf-8")
    except OSError:
        pass
    lamp = Lamp()
    sense = Sense()
    stop = threading.Event()
    threading.Thread(target=sampler, args=(sense, stop), daemon=True).start()
    shown = ""
    pending = ""
    pending_since = 0.0
    try:
        while True:
            if take_flash(lamp):
                shown = ""
                pending = ""
                continue
            mode = choose(sense.snapshot())
            now = time.monotonic()
            if mode != pending:
                pending = mode
                pending_since = now
            # Recording changes as soon as it is true. Other colors wait,
            # so a brief sensor glitch does not walk the lamp through hues.
            settled = mode == "record" or (now - pending_since) >= 1.5 or shown == ""
            if settled and mode != shown:
                lamp.set(HOLD[mode])
                STATE.write_text(mode + "\n", encoding="utf-8")
                shown = mode
            time.sleep(0.4)
    finally:
        stop.set()
        lamp.set((0, 0, 0))
        STATE.write_text("off\n", encoding="utf-8")


if __name__ == "__main__":
    os.chdir("/")
    main()
