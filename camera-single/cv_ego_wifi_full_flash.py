#!/usr/bin/env python3
"""Maskrom write of the CameVision Ego Single Sensor SC233HGS image.

Writes loader, env, idblock, U-Boot, the single-sensor boot image,
userdata, oem, and rootfs, then the single-sensor overlay.
"""
from __future__ import annotations

import hashlib
import os
import re
import subprocess
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
BOOT_NAME = "camevision_boot_single_sc233hgs.img"
BOOT_SHA256 = "23cd87173c5310d1c5fe749c804b0ce10f50342efa9c0dc615634e8b1c9e1910"


def image_dir() -> Path:
    cands = [
        HERE.parent / "restore" / "CameVision-EGO-SC233HGS-SINGLE",
        HERE,
        HERE.parent,
    ]
    for cand in cands:
        if (cand / BOOT_NAME).is_file():
            return cand
    raise SystemExit("missing " + BOOT_NAME)


IMG = image_dir()


def host_tool(name: str, env: str) -> str:
    got = os.environ.get(env)
    if got and Path(got).is_file():
        return got
    cands = []
    if len(HERE.parents) > 3:
        cands.append(HERE.parents[3] / "host" / name)
    for parent in (HERE, *list(HERE.parents)[:5]):
        cands.append(parent / "host" / name)
        cands.append(parent / "build" / "Camevision_EGO_V1.1" / "host" / name)
    for cand in cands:
        if cand.is_file():
            return str(cand)
    return name


UT = host_tool("upgrade_tool.exe" if os.name == "nt" else "upgrade_tool", "CAMEVISION_UPGRADE_TOOL")
ADB = host_tool("adb.exe" if os.name == "nt" else "adb", "CAMEVISION_ADB")

PARTS = (
    ("db", "", "rv1126b_spl_loader_k4a8g.bin"),
    ("wl", "0x0", "env.img"),
    ("wl", "0x40", "idblock.img"),
    ("wl", "0x440", "uboot.img"),
    ("wl", "0x2440", BOOT_NAME),
    ("wl", "0x7C40", "userdata.img"),
    ("wl", "0x207C40", "oem_noko.img"),
    ("wl", "0x607C40", "rootfs_bootstable.img"),
)


def emit(done: int, total: int) -> None:
    print(f"PROGRESS {int(done)} {int(total)}", flush=True)


def _last_percent(blob: str) -> int | None:
    nums = re.findall(r"(\d{1,3})\s*%", blob)
    if not nums:
        return None
    n = int(nums[-1])
    return n if n <= 100 else None


def run_stream(args: list[str], timeout: int, base: int, size: int, total: int) -> int:
    print(">", " ".join(args), flush=True)
    proc = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    seen = {"n": -1}

    def reader() -> None:
        assert proc.stdout is not None
        blob = ""
        while True:
            raw = proc.stdout.read(128)
            if not raw:
                break
            piece = raw.decode("utf-8", "replace")
            blob += piece
            sys.stdout.write(piece)
            sys.stdout.flush()
            pct = _last_percent(blob)
            if pct is None or pct <= seen["n"]:
                continue
            seen["n"] = pct
            emit(base + size * pct // 100, total)

    thread = threading.Thread(target=reader, daemon=True)
    thread.start()
    thread.join(timeout)
    if thread.is_alive():
        proc.kill()
        thread.join(5)
        raise SystemExit("timeout " + " ".join(args))
    return proc.wait()


def run(args: list[str], timeout: int = 30) -> str:
    print(">", " ".join(args), flush=True)
    result = subprocess.run(args, capture_output=True, timeout=timeout)
    text = ((result.stdout or b"") + (result.stderr or b"")).decode("utf-8", "replace")
    if text.strip():
        print(text, end="" if text.endswith("\n") else "\n", flush=True)
    return text


def boot_ok(path: Path) -> None:
    raw = path.read_bytes()
    digest = hashlib.sha256(raw).hexdigest()
    if digest != BOOT_SHA256:
        raise SystemExit(f"{path.name} is not the single-sensor boot image")
    if b"CameVision Ego Single SC233HGS" not in raw:
        raise SystemExit(f"{path.name} is not the single-sensor boot image")
    print(f"boot {path} sha256={digest}", flush=True)


def adb_serials() -> list[str]:
    text = subprocess.run([ADB, "devices"], capture_output=True, text=True, timeout=15).stdout or ""
    return [line.split()[0] for line in text.splitlines() if "\tdevice" in line]


def wait_adb(seconds: int = 240) -> str:
    told = False
    started = time.time()
    while time.time() - started < seconds:
        time.sleep(4)
        found = adb_serials()
        elapsed = int(time.time() - started)
        print(f"t={elapsed}s adb={found}", flush=True)
        if len(found) == 1:
            return found[0]
        if not told and elapsed >= 20:
            print("Unplug the USB cable and plug it back in. Waiting for ADB.", flush=True)
            told = True
    raise SystemExit("board did not enumerate ADB — release BOOT if it is held")


def module_names(serial: str) -> str:
    result = subprocess.run(
        [
            ADB,
            "-s",
            serial,
            "shell",
            "find /proc/device-tree -name rockchip,camera-module-name | while read n; do cat \"$n\"; echo; done",
        ],
        capture_output=True,
        text=True,
        timeout=20,
    )
    return (result.stdout or "").replace("\x00", "")


def model_name(serial: str) -> str:
    result = subprocess.run(
        [ADB, "-s", serial, "shell", "tr -d '\\0' < /proc/device-tree/model"],
        capture_output=True,
        text=True,
        timeout=20,
    )
    return (result.stdout or "").replace("\x00", "").strip()


def single_boot(serial: str) -> bool:
    names = module_names(serial).lower()
    model = model_name(serial)
    return "camevision ego single sc233hgs" in model.lower() and names.count("camevision-sc233hgs") == 1


def push_overlay(serial: str) -> None:
    overlay = IMG / "overlay"
    if not overlay.is_dir():
        raise SystemExit(f"missing {overlay}")
    if not (overlay / "ego_stereo.py").is_file():
        raise SystemExit("single overlay is missing ego_stereo.py")
    for dirpath, dirnames, filenames in os.walk(overlay):
        dirnames[:] = [name for name in dirnames if name != "__pycache__"]
        folder = Path(dirpath)
        rel = folder.relative_to(overlay).as_posix()
        remote = "/userdata" if rel == "." else "/userdata/" + rel
        subprocess.run([ADB, "-s", serial, "shell", "mkdir", "-p", remote], capture_output=True, timeout=20)
        for name in filenames:
            if name.endswith(".pyc") or name in ("wpa_camevision.conf", "wpa_supplicant.conf"):
                continue
            src = folder / name
            if src.stat().st_size <= 0:
                continue
            print(f"push {src.name} -> {remote}/{name}", flush=True)
            result = subprocess.run(
                [ADB, "-s", serial, "push", str(src), remote + "/" + name],
                capture_output=True,
                timeout=180,
            )
            if result.returncode != 0:
                raise SystemExit(f"push failed {src}")
    shell = (
        "sed -i 's/\\r$//' /userdata/camevision-stereo.sh /userdata/ego_stereo.py "
        "/userdata/ego-stereo-watch.sh /userdata/S99ego-stereo /userdata/S11hwclock "
        "/userdata/camevision-wifi.sh /userdata/camevision-aiq.sh /userdata/ego_health.py "
        "/userdata/ego_led_status.py /userdata/ego_cam_sync.py /userdata/ego_imu_hud.py; "
        "chmod 755 /userdata/camevision-stereo.sh /userdata/camevision-wifi.sh "
        "/userdata/camevision-aiq.sh /userdata/ego-stereo-watch.sh /userdata/S99ego-stereo "
        "/userdata/S11hwclock /userdata/camevision-uvc-start.sh /userdata/_lock_uvc_safe.sh; "
        "mount -o remount,rw / 2>/dev/null; "
        "cp -f /userdata/S99ego-stereo /etc/init.d/S99ego-stereo; "
        "cp -f /userdata/S11hwclock /etc/init.d/S11hwclock; "
        "chmod 755 /etc/init.d/S99ego-stereo /etc/init.d/S11hwclock; "
        "mount -o remount,ro / 2>/dev/null; "
        "sh /userdata/camevision-stereo.sh"
    )
    text = run([ADB, "-s", serial, "shell", shell], timeout=120)
    if "missing /userdata/ego_stereo.py" in text:
        raise SystemExit("overlay did not install ego_stereo.py")
    check = subprocess.run(
        [
            ADB,
            "-s",
            serial,
            "shell",
            "n=0; while [ $n -lt 40 ]; do "
            "wget -q -O - http://127.0.0.1:8081/stat >/tmp/single-stat 2>/dev/null && "
            "grep -q '\"single\": 1' /tmp/single-stat && echo SINGLE_PAGE && exit 0; "
            "n=$((n+1)); sleep 1; done; echo SINGLE_PAGE_WAIT; exit 1",
        ],
        capture_output=True,
        timeout=60,
    )
    text = ((check.stdout or b"") + (check.stderr or b"")).decode("utf-8", "replace")
    print(text, flush=True)
    if check.returncode != 0 or "SINGLE_PAGE" not in text or "SINGLE_PAGE_WAIT" in text:
        raise SystemExit("single page did not come up after the overlay")
    print("OVERLAY_OK", flush=True)


def main() -> int:
    files = []
    for _op, _addr, name in PARTS:
        path = IMG / name
        if not path.is_file() or path.stat().st_size <= 0:
            raise SystemExit(f"missing {path}")
        files.append(path)
        print(f"  {name:32s} {path.stat().st_size:12d}", flush=True)
    boot_ok(IMG / BOOT_NAME)
    total = sum(path.stat().st_size for path in files) + 32 * 1024 * 1024
    done = 0
    emit(done, total)
    info = run([UT, "ld"], timeout=30)
    if "Maskrom" not in info and "Loader" not in info:
        raise SystemExit("no Rockusb device")
    loaded = ("SerialNo=rockchip" in info) or ("SerialNo=0" in info)
    for op, addr, name in PARTS:
        path = IMG / name
        size = path.stat().st_size
        if op == "db":
            if "Maskrom" in info and not loaded:
                print("=== db loader ===", flush=True)
                code = run_stream([UT, "db", str(path)], 60, done, size, total)
                if code != 0:
                    raise SystemExit("db failed")
                done += size
                emit(done, total)
                time.sleep(2)
                info = run([UT, "ld"], timeout=30)
                if "SerialNo=rockchip" not in info and "SerialNo=0" not in info:
                    raise SystemExit("loader did not stay up")
            else:
                print("=== skip db ===", flush=True)
                done += size
                emit(done, total)
            continue
        print(f"=== wl {addr} {name} ({size} bytes) ===", flush=True)
        code = run_stream([UT, "wl", addr, str(path)], 900, done, size, total)
        if code != 0:
            raise SystemExit(f"write failed {name}")
        done += size
        emit(done, total)
    print("=== release boot ===", flush=True)
    run([UT, "rd"], timeout=30)
    serial = wait_adb()
    ready = False
    for _ in range(8):
        print("model", model_name(serial), flush=True)
        print("camera-module-name", " ".join(module_names(serial).split()), flush=True)
        if single_boot(serial):
            ready = True
            break
        time.sleep(2)
    if not ready:
        raise SystemExit("boot did not enumerate the single SC233HGS sensor")
    print("=== single overlay ===", flush=True)
    push_overlay(serial)
    emit(total, total)
    print("EGO_UP", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
