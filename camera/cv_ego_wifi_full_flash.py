#!/usr/bin/env python3
"""Maskrom write of the CameVision Ego package.

Writes loader, env, idblock, U-Boot, boot, userdata, oem, rootfs, then
the overlay once ADB is up.
"""
from __future__ import annotations

import hashlib
import os
import re
import threading
import shutil
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cv_ego_paths import (  # noqa: E402
    adb_exe,
    boot_img as find_boot_img,
    boot_ok,
    partition_img,
    release_02,
    repo_root,
    upgrade_tool,
    userdata_img,
)

UT = upgrade_tool()
ADB = adb_exe()
ROOT = repo_root()
REL02 = release_02()
LOADER = partition_img("loader") or (REL02 / "rv1126b_spl_loader_k4a8g.bin")


def boot_img() -> Path:
    p = find_boot_img()
    if p is None:
        raise SystemExit("missing camevision_boot_ego.img — run cv_ego_wifi_fix_dtb.py or pack the offline kit")
    raw = p.read_bytes()
    if not boot_ok(raw):
        raise SystemExit(
            f"{p} is not a CameVision IQ boot — run tools/cv_ego_wifi_fix_dtb.py"
        )
    print(f"boot {p} sha256={hashlib.sha256(raw).hexdigest()}", flush=True)
    return p


def staged_boot() -> Path:
    src = boot_img()
    dst = Path(os.environ.get("TEMP") or "/tmp") / "camevision_boot_ego.img"
    shutil.copy2(src, dst)
    raw = dst.read_bytes()
    if not boot_ok(raw):
        raise SystemExit("staged boot is not a CameVision IQ FIT")
    print(f"staged boot {dst} sha256={hashlib.sha256(raw).hexdigest()}", flush=True)
    return dst


def writes() -> tuple[tuple[str, Path], ...]:
    env = partition_img("env")
    idblock = partition_img("idblock")
    uboot = partition_img("uboot")
    userdata = userdata_img()
    oem = partition_img("oem")
    rootfs = partition_img("rootfs")
    missing = [
        name
        for name, path in (
            ("env", env),
            ("idblock", idblock),
            ("uboot", uboot),
            ("userdata", userdata),
            ("oem", oem),
            ("rootfs", rootfs),
        )
        if path is None
    ]
    if missing:
        raise SystemExit("missing CameVision images: " + ", ".join(missing))
    return (
        ("0x0", env),
        ("0x40", idblock),
        ("0x440", uboot),
        ("0x2440", staged_boot()),
        ("0x7C40", userdata),
        ("0x207C40", oem),
        ("0x607C40", rootfs),
    )



def emit(done: int, total: int) -> None:
    print(f"PROGRESS {int(done)} {int(total)}", flush=True)


def _last_percent(blob: str) -> int | None:
    nums = re.findall(r"(\d{1,3})\s*%", blob)
    if not nums:
        return None
    n = int(nums[-1])
    if n > 100:
        return None
    return n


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


def run(args: list[str], timeout: int = 180) -> subprocess.CompletedProcess:
    print(">", " ".join(args), flush=True)
    r = subprocess.run(args, capture_output=True, timeout=timeout)
    text = ((r.stdout or b"") + (r.stderr or b"")).decode("utf-8", "replace")
    if text.strip():
        print(text, end="" if text.endswith("\n") else "\n", flush=True)
    return r


def ld() -> str:
    r = run([UT, "ld"], timeout=30)
    return ((r.stdout or b"") + (r.stderr or b"")).decode("utf-8", "replace")


def main() -> int:
    if not LOADER.is_file():
        raise SystemExit(f"missing {LOADER}")
    parts = writes()
    for _, p in parts:
        if not p.is_file():
            raise SystemExit(f"missing {p}")
        print(f"  {p.name:28s} {p.stat().st_size:12d}", flush=True)

    loader_size = LOADER.stat().st_size
    total = loader_size + sum(p.stat().st_size for _, p in parts) + 32 * 1024 * 1024
    done = 0
    emit(done, total)

    info = ld()
    if "Maskrom" not in info and "Loader" not in info:
        raise SystemExit("no Rockusb device")

    loaded = ("SerialNo=rockchip" in info) or ("SerialNo=0" in info)
    if "Maskrom" in info and not loaded:
        print("=== db loader once ===", flush=True)
        code = run_stream([UT, "db", str(LOADER)], 60, done, loader_size, total)
        if code != 0:
            raise SystemExit("db failed")
        done += loader_size
        emit(done, total)
        time.sleep(2)
        info = ld()
        print(info, flush=True)
        if "SerialNo=rockchip" not in info and "SerialNo=0" not in info:
            raise SystemExit("loader did not stay up")
    else:
        print("=== skip db ===", flush=True)
        done += loader_size
        emit(done, total)

    for lba, path in parts:
        size = path.stat().st_size
        print(f"=== wl {lba} {path.name} ({size} bytes) ===", flush=True)
        code = run_stream([UT, "wl", lba, str(path)], 900, done, size, total)
        if code != 0:
            raise SystemExit(f"write failed {path.name}")
        done += size
        emit(done, total)

    print("=== RELEASE BOOT NOW — waiting 8s ===", flush=True)
    time.sleep(8)
    print("=== rd ===", flush=True)
    run([UT, "rd"], timeout=30)

    t0 = time.time()
    serial = None
    told = False
    restarted = False
    saw_connecting = False
    while time.time() - t0 < 240:
        time.sleep(4)
        listing = subprocess.run([ADB, "devices"], capture_output=True, text=True).stdout or ""
        rock = subprocess.run([UT, "ld"], capture_output=True, text=True).stdout or ""
        elapsed = int(time.time() - t0)
        print(f"t={elapsed}s adb={listing.strip()!r}", flush=True)
        if "Maskrom" in rock:
            print(rock, flush=True)
        ready = []
        connecting = []
        for line in listing.splitlines():
            parts = line.split()
            if len(parts) < 2:
                continue
            if parts[1] == "device":
                ready.append(parts[0])
            elif parts[1] == "connecting":
                connecting.append(parts[0])
        if len(ready) == 1:
            serial = ready[0]
            break
        if connecting:
            saw_connecting = True
            if not restarted and elapsed >= 12:
                print(f"ADB {connecting[0]} is connecting, restarting ADB", flush=True)
                subprocess.run([ADB, "kill-server"], capture_output=True, timeout=15)
                restarted = True
                continue
            if not told and elapsed >= 20:
                print("Unplug the USB cable and plug it back in. Waiting for ADB.", flush=True)
                told = True
    if not serial:
        if saw_connecting:
            raise SystemExit("ADB stayed on connecting")
        raise SystemExit("board did not enumerate ADB — release BOOT if it is held")

    model = subprocess.run(
        [ADB, "-s", serial, "shell", "cat /proc/device-tree/model; echo"],
        capture_output=True,
        text=True,
        timeout=20,
    ).stdout
    print("serial", serial, flush=True)
    print("model", model.strip(), flush=True)
    if "CameVision" not in model:
        raise SystemExit("DTB model is not CameVision")
    serial = force_camevision_dtb(serial)
    print("=== overlay (stereo + Wi-Fi STA + pylib) ===", flush=True)
    sys.path.insert(0, str(ROOT / "tools"))
    import cv_ego_overlay_deploy

    cv_ego_overlay_deploy.deploy(serial)
    emit(total, total)
    print("EGO_UP", flush=True)
    return 0


def _two_sensors(names: str) -> bool:
    text = (names or "").replace("\x00", "")
    return text.count("camevision-sc233hgs") >= 2 or text.count("camevision-ar0235") >= 2


def _module_names(serial: str) -> str:
    r = subprocess.run(
        [
            ADB,
            "-s",
            serial,
            "shell",
            "for n in "
            "/proc/device-tree/i2c@21120000/sc233hgs@30/rockchip,camera-module-name "
            "/proc/device-tree/i2c-gpio-cam1/sc233hgs@30/rockchip,camera-module-name "
            "/proc/device-tree/i2c@21120000/ar0235@36/rockchip,camera-module-name "
            "/proc/device-tree/i2c-gpio-cam1/ar0235@36/rockchip,camera-module-name; "
            "do if [ -e \"$n\" ]; then cat \"$n\"; fi; echo; done",
        ],
        capture_output=True,
        text=True,
        timeout=20,
    )
    return r.stdout or ""


def _adb_serials() -> list[str]:
    listing = subprocess.run([ADB, "devices"], capture_output=True, text=True).stdout or ""
    return [ln.split()[0] for ln in listing.splitlines() if "\tdevice" in ln]


def _model(serial: str) -> str:
    try:
        proc = subprocess.run(
            [ADB, "-s", serial, "shell", "cat /proc/device-tree/model; echo"],
            capture_output=True,
            text=True,
            timeout=15,
        )
    except Exception:
        return ""
    return (proc.stdout or "").replace("\x00", "").strip()


def _chip_serial(serial: str) -> str:
    try:
        proc = subprocess.run(
            [
                ADB,
                "-s",
                serial,
                "shell",
                "tr -d '\\000\\n' < /proc/device-tree/serial-number; echo",
            ],
            capture_output=True,
            text=True,
            timeout=15,
        )
    except Exception:
        return ""
    text = (proc.stdout or "").replace("\x00", "").strip()
    return text.split()[0] if text else ""


def wait_adb(serial: str, chip: str = "", seconds: int = 240) -> str:
    """Return the board that came back, even when its USB serial changed.

    The first boot can publish a random USB serial. The reboot then
    publishes the chip serial. Waiting for the random value misses it.
    """
    t0 = time.time()
    told = False
    restarted = False
    while time.time() - t0 < seconds:
        time.sleep(3)
        found = _adb_serials()
        elapsed = int(time.time() - t0)
        print(f"t={elapsed}s adb={found}", flush=True)
        if not found and not told and elapsed >= 15:
            raw = subprocess.run([ADB, "devices"], capture_output=True, text=True).stdout or ""
            if "connecting" in raw:
                print("ADB is connecting. Unplug the USB cable and plug it back in.", flush=True)
            else:
                print("Unplug the USB cable and plug it back in. Waiting for ADB.", flush=True)
            told = True
        if not found and not restarted and elapsed >= 30:
            subprocess.run([ADB, "kill-server"], capture_output=True, timeout=15)
            restarted = True
            continue
        chosen = ""
        if chip and chip in found:
            chosen = chip
        elif serial in found:
            chosen = serial
        elif len(found) == 1:
            chosen = found[0]
        else:
            for cand in found:
                if chip and _chip_serial(cand) == chip:
                    chosen = cand
                    break
        if not chosen:
            continue
        if "CameVision" not in _model(chosen):
            continue
        live = _chip_serial(chosen)
        if chip and live and live != chip:
            print(f"skip {chosen} board {live}", flush=True)
            continue
        if chosen != serial:
            print(f"USB serial {serial} -> {chosen} board {live or chip}", flush=True)
        return chosen
    raise SystemExit("board did not return after boot rewrite")


def ensure_camevision_dtb(serial: str) -> str:
    return force_camevision_dtb(serial)


def force_camevision_dtb(serial: str) -> str:
    chip = _chip_serial(serial)
    if chip and chip != serial:
        print(f"USB serial {serial} is not board {chip}", flush=True)
    names = _module_names(serial).replace("\x00", "")
    print("camera-module-name", " ".join(names.split()), flush=True)
    if _two_sensors(names) and "CameVision" in _model(serial):
        print("boot already CameVision, skip rewrite", flush=True)
        return serial
    img = boot_img()
    remote = "/userdata/camevision_boot_ego.img"
    print(f"=== forcing CameVision boot over ADB from {img} ===", flush=True)
    r = subprocess.run([ADB, "-s", serial, "push", str(img), remote], capture_output=True, timeout=180)
    if r.returncode != 0:
        raise SystemExit("failed to push CameVision boot")
    r = subprocess.run(
        [
            ADB,
            "-s",
            serial,
            "shell",
            f"dd if={remote} of=/dev/mmcblk0p4 bs=1M conv=fsync; sync; echo DD_OK",
        ],
        capture_output=True,
        timeout=180,
    )
    text = ((r.stdout or b"") + (r.stderr or b"")).decode("utf-8", "replace")
    print(text, flush=True)
    if "DD_OK" not in text:
        raise SystemExit("boot rewrite dd failed")
    subprocess.run([ADB, "-s", serial, "reboot"], capture_output=True, timeout=20)
    serial = wait_adb(serial, chip)
    names = _module_names(serial)
    print("camera-module-name after force", names.replace("\n", " ").strip(), flush=True)
    if not _two_sensors(names):
        raise SystemExit("boot rewrite did not switch camera-module-name to CameVision")
    return serial


if __name__ == "__main__":
    raise SystemExit(main())
