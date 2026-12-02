#!/usr/bin/env python3
"""Bake IQ / 3A / stereo into the images Maskrom writes.

After this, first boot starts ISP and depth from the flashed partitions.
The host overlay remains a verify/repair step.
"""
from __future__ import annotations

import shutil
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cv_ego_make_ext2 import make_ext2  # noqa: E402
from cv_ego_paths import known_good, release_02, repo_root  # noqa: E402

ROOT = repo_root()
REL = release_02()
HOOK = b"""#!/bin/sh
[ "$1" = "start" ] || [ -z "$1" ] || exit 0
if [ -x /userdata/camevision-stereo.sh ]; then
	chmod 755 /userdata/camevision-stereo.sh /userdata/camevision-aiq.sh 2>/dev/null
	setsid /bin/sh -c 'sleep 8; exec /userdata/camevision-stereo.sh' \\
		</dev/null >/userdata/ego-stereo-boot.log 2>&1 &
fi
exit 0
"""


def _copy(src: Path, dst: Path) -> None:
    dst.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(src, dst)


def _sc233_file(*cands: Path) -> Path | None:
    for p in cands:
        if p.is_file() and p.stat().st_size > 0:
            return p
    return None


def _assert_sc233_1920(src: Path) -> None:
    text = src.read_text(encoding="utf-8", errors="replace")
    if "CAM_W, CAM_H = 1920, 1200" not in text:
        raise SystemExit(f"{src} is not SC233 1920×1200")
    if "1600, 1400" in text or "1400, 1600" in text:
        raise SystemExit(f"{src} contains AM 1600×1400 — refusing to bake into SC233")


def stage_overlay(stg: Path) -> None:
    if stg.exists():
        shutil.rmtree(stg)
    stg.mkdir(parents=True)
    tools = ROOT / "tools"
    ov = REL / "overlay"
    stereo = _sc233_file(ov / "ego_stereo.py")
    if stereo is None:
        raise SystemExit("missing SC233 overlay ego_stereo.py")
    _assert_sc233_1920(stereo)
    for name in (
        "camevision-aiq.sh",
        "camevision-stereo.sh",
        "camevision-wifi.sh",
        "ego_stereo.py",
        "ego_hdr_on.py",
        "ego_cam_sync.py",
        "ego_imu_hud.py",
        "ego_record.py",
        "ego_mp4.py",
        "ego_sd.py",
        "ego_led_status.py",
        "ego_health.py",
        "ego_phone_link.py",
        "ego_phone_gadget.sh",
        "ego_mtf.py",
        "ego_calib.html",
        "camemake-logo.png",
        "iso12233.png",
        "S99ego-stereo",
        "S11hwclock",
        "wpa_camevision.conf",
        "cv_ego_extract_pylib.py",
        "camevision-uvc-bridge.py",
        "camevision-uvc-start.sh",
        "_lock_uvc_safe.sh",
        "firmware-name",
        "ego-stereo-watch.sh",
        "ego_depth_rtsp.py",
        "libego_trig.so",
        "libego_wb.so",
    ):
        if name == "camevision-aiq.sh":
            src = _sc233_file(ov / name, tools / name)
        else:
            src = _sc233_file(tools / name, ov / name)
        if src is not None:
            if name == "ego_stereo.py":
                _assert_sc233_1920(src)
            _copy(src, stg / name)
    iq_dir = ov / "iqfiles" if (ov / "iqfiles").is_dir() else tools / "iqfiles"
    for iq in iq_dir.glob("sc233hgs_camevision-*.json"):
        _copy(iq, stg / "iqfiles" / iq.name)
    so = ROOT / "build" / "libego_stereo.so"
    if not so.is_file():
        so = REL / "overlay" / "libego_stereo.so"
    if so.is_file():
        _copy(so, stg / "libego_stereo.so")
    for folder in (ROOT / "build" / "wheels", ov / "wheels", REL / "wheels"):
        if not folder.is_dir():
            continue
        for w in folder.glob("*.whl"):
            try:
                if not w.is_file() or w.stat().st_size < 8_000_000:
                    continue
            except OSError:
                continue
            low = w.name.lower()
            if low.startswith("numpy-") or low.startswith("opencv_python_headless-4."):
                _copy(w, stg / "wheels" / w.name)
    for folder in (ov / "models", tools / "models"):
        if folder.is_dir() and any(folder.iterdir()):
            shutil.copytree(folder, stg / "models")
            break
    ov = REL / "overlay"
    for folder in ("swt6621-rt52", "swt6621_fw"):
        src = ov / folder
        if src.is_dir():
            shutil.copytree(src, stg / folder)
    for ko in (ov / "kmpp-rt52.ko",):
        if ko.is_file():
            _copy(ko, stg / "kmpp-rt52.ko")
            break


def patch_rootfs() -> Path:
    src = known_good() / "rootfs_bootstable.img"
    dest = REL / "rootfs_bootstable.img"
    raw = bytearray(src.read_bytes())
    mark = b'if [ -e "/oem/rockchip_test/auto_reboot.sh" ]'
    body = raw.find(mark)
    if body < 0:
        raise SystemExit("rootfs missing auto_reboot hook")
    start = raw.rfind(b"#!/bin/sh", 0, body)
    if start < 0:
        raise SystemExit("rootfs auto_reboot shebang missing")
    end = start
    while end < start + 8000 and raw[end] != 0:
        end += 1
    old = bytes(raw[start:end])
    if len(HOOK) > len(old):
        raise SystemExit(f"hook {len(HOOK)} larger than {len(old)}")
    raw[start:end] = HOOK + b"\n" * (len(old) - len(HOOK))
    dest.write_bytes(raw)
    print(f"patched rootfs hook {len(old)} -> {dest}", flush=True)
    return dest


def main() -> int:
    REL.mkdir(parents=True, exist_ok=True)
    stg = ROOT / "build" / "flash-userdata"
    stage_overlay(stg)
    userdata = REL / "userdata.img"
    make_ext2(stg, userdata, 160)
    if userdata.read_bytes()[0x438:0x43A] != b"\x53\xEF":
        raise SystemExit("baked userdata is not ext2")
    rootfs = REL / "rootfs_bootstable.img"
    if rootfs.is_file() and b"/userdata/camevision-stereo.sh" in rootfs.read_bytes():
        print("rootfs already starts the page", flush=True)
    else:
        patch_rootfs()
    print("BAKE_OK", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
