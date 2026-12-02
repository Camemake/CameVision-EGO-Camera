#!/usr/bin/python3
"""Mount the microSD so the filesystem covers the card."""
from __future__ import annotations

import os
import subprocess
import time
from pathlib import Path

DEV = "/dev/mmcblk1"
MP = Path("/mnt/sdcard")
HOST = "21d60000.mmc"
DRIVER = Path("/sys/bus/platform/drivers/dwmmc_rockchip")
# The 16 GB card once came back as 3904512 sectors (1.86 GiB). That reading
# is a failed decode. Do not format it.
SHORT_SECTORS = 3904512


def _text(path: str) -> str:
    try:
        return Path(path).read_text(encoding="utf-8", errors="replace").strip()
    except OSError:
        return ""


def present() -> bool:
    return os.path.exists(DEV) or os.path.exists("/sys/block/mmcblk1")


def card_bytes() -> int:
    try:
        return int(_text("/sys/block/mmcblk1/size") or "0") * 512
    except ValueError:
        return 0


def card_name() -> str:
    root = Path("/sys/bus/mmc/devices")
    if not root.is_dir():
        return ""
    for node in sorted(root.glob("mmc1:*")):
        name = _text(str(node / "name"))
        if name:
            return name
    return ""


def _sector() -> tuple[bool, str]:
    if not os.path.exists(DEV):
        return False, "no device"
    fd = -1
    try:
        fd = os.open(DEV, os.O_RDONLY)
        data = os.read(fd, 512)
    except OSError as exc:
        return False, str(exc)
    finally:
        if fd >= 0:
            try:
                os.close(fd)
            except OSError:
                pass
    if len(data) != 512:
        return False, "short read %d" % len(data)
    return True, ""


def detect() -> str:
    for line in _text("/sys/kernel/debug/gpio").splitlines():
        if "gpio-107" in line and "cd" in line:
            if " lo" in line:
                return "inserted"
            if " hi" in line:
                return "empty"
    return ""


def kernel_line() -> str:
    try:
        out = subprocess.check_output(["dmesg"], stderr=subprocess.DEVNULL, timeout=2)
    except (OSError, subprocess.SubprocessError):
        return ""
    last = ""
    for line in out.decode("utf-8", "replace").splitlines():
        if "mmc1:" not in line and "mmcblk1" not in line:
            continue
        text = line.split("] ", 1)[-1].strip()
        if text.startswith("Bus speed") or text.startswith("mmc_host"):
            continue
        last = text
    return last


def _rebind_once() -> str:
    """One clean host probe, the same path boot uses. Not a retry loop."""
    if not DRIVER.is_dir():
        return "sd host driver missing"
    try:
        (DRIVER / "unbind").write_text(HOST + "\n", encoding="utf-8")
    except OSError as exc:
        return "unbind " + str(exc)
    time.sleep(1.0)
    try:
        (DRIVER / "bind").write_text(HOST + "\n", encoding="utf-8")
    except OSError as exc:
        return "bind " + str(exc)
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline and not os.path.exists(DEV):
        time.sleep(0.1)
    time.sleep(0.3)
    return "rebind"


def _partitions() -> list[str]:
    rows = []
    for line in _text("/proc/partitions").splitlines():
        parts = line.split()
        if len(parts) >= 4 and parts[3].startswith("mmcblk1p"):
            try:
                rows.append((int(parts[2]), "/dev/" + parts[3]))
            except ValueError:
                continue
    rows.sort(reverse=True)
    return [dev for _blocks, dev in rows]


def _mount_dev() -> str:
    for line in _text("/proc/mounts").splitlines():
        bits = line.split()
        if len(bits) >= 2 and bits[1] == str(MP):
            return bits[0]
    return ""


def _usage() -> dict:
    if not os.path.ismount(str(MP)):
        return {"fs_bytes": 0, "free_bytes": 0, "used_bytes": 0}
    st = os.statvfs(str(MP))
    total = int(st.f_blocks) * int(st.f_frsize)
    free = int(st.f_bavail) * int(st.f_frsize)
    return {"fs_bytes": total, "free_bytes": free, "used_bytes": max(0, total - free)}


def _blkid(dev: str) -> str:
    try:
        out = subprocess.check_output(
            ["blkid", "-o", "export", dev], stderr=subprocess.DEVNULL, timeout=3
        )
    except (OSError, subprocess.SubprocessError):
        return ""
    for line in out.decode("utf-8", "replace").splitlines():
        if line.startswith("TYPE="):
            return line.split("=", 1)[1].strip()
    return ""


def _mount(dev: str) -> str:
    MP.mkdir(parents=True, exist_ok=True)
    for kind in ("vfat", "exfat", "ext4", "ext3", "ext2", "ntfs", ""):
        cmd = ["mount"]
        if kind:
            cmd += ["-t", kind]
        cmd += ["-o", "rw", dev, str(MP)]
        if subprocess.call(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) == 0:
            return kind or "auto"
        if os.path.ismount(str(MP)):
            return kind or "auto"
    return ""


def _umount() -> None:
    subprocess.call(["umount", str(MP)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def _short_read() -> bool:
    return card_bytes() == SHORT_SECTORS * 512


def _format_full() -> bool:
    if _short_read():
        return False
    _umount()
    tool = "mkfs.vfat"
    if subprocess.call(["sh", "-c", "command -v %s" % tool], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) != 0:
        return False
    return subprocess.call([tool, "-F", "32", "-n", "EGO", DEV], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) == 0


def _full(card: int, fs: int) -> bool:
    return bool(card) and fs >= int(card * 0.90)


def _pack(device: str, fstype: str, extra: str = "") -> dict:
    use = _usage()
    card = card_bytes()
    info = {
        "present": True,
        "name": card_name(),
        "card_bytes": card,
        "device": device,
        "fstype": fstype,
        "mount": str(MP) if os.path.ismount(str(MP)) else "",
        "full": _full(card, int(use.get("fs_bytes") or 0)),
        "detect": detect(),
        "error": extra,
    }
    info.update(use)
    return info


def _missing(note: str) -> dict:
    seen = detect()
    if seen == "inserted":
        detail = "switch closed, no disk"
    elif seen == "empty":
        detail = "slot empty"
    else:
        detail = note
    return {
        "present": seen == "inserted",
        "name": "",
        "card_bytes": 0,
        "device": "",
        "fstype": "",
        "mount": "",
        "fs_bytes": 0,
        "free_bytes": 0,
        "used_bytes": 0,
        "full": False,
        "detect": seen,
        "error": detail,
    }


def ensure(recover: bool = True, format: bool = True) -> dict:
    """Mount the card. A blank card becomes one FAT volume the size of the card.

    Boot passes format=False. A health check must not replace the volume.
    """
    if not present():
        note = _rebind_once() if recover else "no block device"
        if not present():
            return _missing(note)
    have = _mount_dev()
    if have:
        return _pack(have, _blkid(have) or "mounted")
    ok, err = _sector()
    if not ok:
        return {
            "present": True,
            "name": card_name(),
            "card_bytes": card_bytes(),
            "device": DEV,
            "fstype": "",
            "mount": "",
            "fs_bytes": 0,
            "free_bytes": 0,
            "used_bytes": 0,
            "full": False,
            "detect": detect(),
            "error": (err or "sector read failed") + (("; " + kernel_line()) if kernel_line() else ""),
        }
    devices = _partitions() or [DEV]
    if DEV not in devices:
        devices.append(DEV)
    for dev in devices:
        kind = _mount(dev)
        if not kind:
            continue
        info = _pack(dev, _blkid(dev) or kind)
        empty = int(info["used_bytes"]) < 8 * 1024 * 1024
        if _short_read():
            info["full"] = False
            info["error"] = "slot reported 1.86 GiB, card is 16 GB"
            return info
        if info["full"] or not empty or not format:
            return info
        # An empty volume that does not cover the card is replaced by one
        # FAT filesystem on the whole device.
        _umount()
        if _format_full() and _mount(DEV):
            done = _pack(DEV, "vfat")
            done["error"] = "formatted the whole card"
            return done
        kind = _mount(dev)
        if kind:
            return _pack(dev, _blkid(dev) or kind, "card is larger than the filesystem")
        break
    known = _blkid(DEV)
    for dev in _partitions():
        known = known or _blkid(dev)
    if _short_read():
        return _pack(DEV, known, "slot reported 1.86 GiB, card is 16 GB")
    if format and not known and _format_full() and _mount(DEV):
        done = _pack(DEV, "vfat")
        done["error"] = "formatted the whole card"
        return done
    if known:
        return _pack("", known, "filesystem %s did not mount" % known)
    return _pack("", "", "no mountable filesystem")
