#!/usr/bin/env python3
"""Install the working Ego overlay over ADB: stereo page, Wi-Fi STA, pylib.

Does not flash partitions. USB stays ADB. Used after Maskrom and by
tools/cv_ego_flash.py. The only SC233HGS release is CameVision-EGO-SC233HGS.
"""
from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import time

from cv_ego_paths import adb_exe, boot_img, boot_ok, first_file, repo_root  # noqa: E402

ADB = adb_exe()
ROOT = repo_root()
_OV = ROOT / "restore" / "CameVision-EGO-SC233HGS" / "overlay"
OV = _OV
IQ_NAME = "sc233hgs_camevision-sc233hgs_default.json"


def serial() -> str:
    r = subprocess.run([ADB, "devices"], capture_output=True, text=True)
    for line in (r.stdout or "").splitlines():
        if "\tdevice" in line:
            return line.split()[0]
    raise SystemExit("no ADB")


def adb(s: str, *args: str, timeout: int = 60) -> subprocess.CompletedProcess:
    r = subprocess.run([ADB, "-s", s, *args], capture_output=True, timeout=timeout)
    text = ((r.stdout or b"") + (r.stderr or b"")).decode("utf-8", "replace")
    if text.strip():
        print(text, end="" if text.endswith("\n") else "\n", flush=True)
    if r.returncode != 0:
        raise SystemExit(f"adb {args} failed ({r.returncode})")
    return r


def flatten_content_dir(p: Path) -> Path:
    cur = p
    for _ in range(4):
        entries = [e for e in cur.iterdir() if not e.name.startswith(".")]
        files = [e for e in entries if e.is_file()]
        dirs = [e for e in entries if e.is_dir()]
        if files or len(dirs) != 1:
            return cur
        cur = dirs[0]
    return cur


def first_dir(*cands: Path) -> Path | None:
    for p in cands:
        if p.is_dir() and any(p.iterdir()):
            return flatten_content_dir(p)
    return None


def first_file(*cands: Path) -> Path | None:
    for p in cands:
        if p.is_file() and p.stat().st_size > 0:
            return p
    return None


def push(s: str, src: Path, dst: str, timeout: int = 30) -> None:
    print(f"push {src} -> {dst}", flush=True)
    adb(s, "push", str(src), dst, timeout=timeout)


def push_dir(s: str, src: Path, dst: str) -> None:
    adb(s, "shell", f"mkdir -p {dst}")
    print(f"push {src}/. -> {dst}", flush=True)
    adb(s, "push", str(src) + "/.", dst, timeout=180)


def _two_sensors(names: str) -> bool:
    text = (names or "").replace("\x00", "")
    return (
        text.count("camevision-sc233hgs") >= 2
        or text.count("camevision-ar0235") >= 2
        or text.count("camevision-ox05b1s") >= 2
    )


def _module_names(s: str) -> str:
    r = subprocess.run(
        [
            ADB,
            "-s",
            s,
            "shell",
            "for n in "
            "/proc/device-tree/i2c@21120000/sc233hgs@30/rockchip,camera-module-name "
            "/proc/device-tree/i2c-gpio-cam1/sc233hgs@30/rockchip,camera-module-name "
            "/proc/device-tree/i2c@21120000/ar0235@36/rockchip,camera-module-name "
            "/proc/device-tree/i2c-gpio-cam1/ar0235@36/rockchip,camera-module-name "
            "/proc/device-tree/i2c@21120000/ox05b1s@36/rockchip,camera-module-name "
            "/proc/device-tree/i2c-gpio-cam1/ox05b1s@36/rockchip,camera-module-name; "
            "do if [ -e \"$n\" ]; then cat \"$n\"; fi; echo; done",
        ],
        capture_output=True,
        text=True,
        timeout=20,
    )
    return r.stdout or ""


def ensure_camevision_dtb(s: str) -> str:
    names = _module_names(s)
    print("camera-module-name", names.replace("\n", " ").strip(), flush=True)
    if _two_sensors(names):
        return s
    img = boot_img()
    if img is None or not boot_ok(img.read_bytes()):
        raise SystemExit("DTB is not CameVision and no good boot FIT is in this package")
    print(f"=== DTB not CameVision — rewriting boot from {img} ===", flush=True)
    adb(s, "push", str(img), "/userdata/camevision_boot_ego.img", timeout=180)
    adb(
        s,
        "shell",
        "dd if=/userdata/camevision_boot_ego.img of=/dev/mmcblk0p4 bs=1M conv=fsync; sync; echo DD_OK",
        timeout=180,
    )
    subprocess.run([ADB, "-s", s, "reboot"], capture_output=True, timeout=20)
    t0 = time.time()
    while time.time() - t0 < 120:
        time.sleep(3)
        listing = subprocess.run([ADB, "devices"], capture_output=True, text=True).stdout
        if s not in listing or "device" not in listing:
            continue
        model = subprocess.run(
            [ADB, "-s", s, "shell", "cat /proc/device-tree/model; echo"],
            capture_output=True,
            text=True,
            timeout=15,
        ).stdout
        if "CameVision" in (model or ""):
            break
    else:
        raise SystemExit("board did not return after boot rewrite")
    names = _module_names(s)
    print("camera-module-name after rewrite", names.replace("\n", " ").strip(), flush=True)
    if not _two_sensors(names):
        raise SystemExit("boot rewrite did not switch camera-module-name to CameVision")
    return s


def assert_sc233_1920(src: Path) -> None:
    text = src.read_text(encoding="utf-8", errors="replace")
    if "1600, 1400" in text or "1400, 1600" in text:
        raise SystemExit(f"refusing {src}: AM 1600×1400 — this overlay is SC233 1920×1200")
    if "CAM_W, CAM_H = 1920, 1200" not in text and "SIZES = ((1920, 1200)" not in text:
        if src.name in ("ego_stereo.py", "camevision-uvc-bridge.py"):
            raise SystemExit(f"refusing {src}: not SC233 1920×1200")


def _ar_overlay() -> Path | None:
    for cand in (
        ROOT / "sensors" / "ar0235-stereo" / "restore" / "CameVision-EGO-AR0235" / "overlay",
        ROOT / "restore" / "CameVision-EGO-AR0235" / "overlay",
    ):
        if (cand / "ego_stereo.py").is_file():
            return cand
    return None


def deploy_ar0235(s: str) -> None:
    """Copy the Two AR0235 live page, calibration page, and focus files. USB stays ADB."""
    ov = _ar_overlay()
    stereo_cands = [Path(__file__).resolve().parent / "ego_stereo_ar0235.py", ROOT / "tools" / "ego_stereo_ar0235.py"]
    if ov is not None:
        stereo_cands.insert(0, ov / "ego_stereo.py")
    stereo = first_file(*stereo_cands)
    if stereo is None:
        raise SystemExit("missing AR0235 ego_stereo.py")
    text = stereo.read_text(encoding="utf-8", errors="replace")
    if "AR0235" not in text or "/focus/start" not in text:
        raise SystemExit(f"refusing {stereo}: not the AR0235 page with the focus test")
    def pick(name: str) -> Path | None:
        cands = [ROOT / "tools" / name, Path(__file__).resolve().parent / name]
        if ov is not None:
            cands.insert(0, ov / name)
        return first_file(*cands)

    calib = pick("ego_calib.html")
    mtf = pick("ego_mtf.py")
    chart = pick("iso12233.png")
    if calib is None or mtf is None or chart is None:
        raise SystemExit("missing AR0235 calibration page, ego_mtf.py, or iso12233.png")
    for src, dst in (
        (stereo, "/userdata/ego_stereo.py"),
        (calib, "/userdata/ego_calib.html"),
        (mtf, "/userdata/ego_mtf.py"),
        (chart, "/userdata/iso12233.png"),
    ):
        push(s, src, dst, timeout=60)
    adb(
        s,
        "shell",
        "sed -i 's/\\r$//' /userdata/ego_stereo.py /userdata/ego_calib.html /userdata/ego_mtf.py; "
        "kill $(ps | awk '/ego_stereo.py/ && !/awk/ {print $1}') 2>/dev/null; "
        "sleep 1; sh /userdata/camevision-stereo.sh",
        timeout=40,
    )
    check = subprocess.run(
        [
            ADB, "-s", s, "shell",
            "n=0; while [ $n -lt 30 ]; do "
            "st=$(wget -q -O - http://127.0.0.1:8081/stat 2>/dev/null || true); "
            "echo \"$st\"; "
            "echo \"$st\" | grep -q '\"sensor\":\"AR0235\"' && exit 0; "
            "n=$((n+1)); sleep 1; done; exit 1",
        ],
        capture_output=True,
        timeout=45,
    )
    out = ((check.stdout or b"") + (check.stderr or b"")).decode("utf-8", "replace")
    if out.strip():
        print(out, end="" if out.endswith("\n") else "\n", flush=True)
    if check.returncode != 0:
        raise SystemExit("AR0235 live page did not return after the overlay copy")
    print("OVERLAY_OK", flush=True)


def _ox_overlay() -> Path | None:
    for cand in (
        ROOT / "sensors" / "ox05b1s-stereo" / "restore" / "CameVision-EGO-OX05B1S" / "overlay",
        ROOT / "restore" / "CameVision-EGO-OX05B1S" / "overlay",
    ):
        if (cand / "ego_stereo.py").is_file():
            return cand
    return None


def deploy_ox05b1s(s: str) -> None:
    """Copy the Two OX05B1S live page, calibration page, and focus files. USB stays ADB."""
    ov = _ox_overlay()
    stereo_cands = [Path(__file__).resolve().parent / "ego_stereo_ox.py", ROOT / "tools" / "ego_stereo_ox.py"]
    if ov is not None:
        stereo_cands.insert(0, ov / "ego_stereo.py")
    stereo = first_file(*stereo_cands)
    if stereo is None:
        raise SystemExit("missing OX05B1S ego_stereo.py")
    text = stereo.read_text(encoding="utf-8", errors="replace")
    if "OX05B1S" not in text or "/focus/start" not in text:
        raise SystemExit(f"refusing {stereo}: not the OX05B1S page with the focus test")

    def pick(name: str) -> Path | None:
        cands = [ROOT / "tools" / name, Path(__file__).resolve().parent / name]
        if ov is not None:
            cands.insert(0, ov / name)
        return first_file(*cands)

    calib = pick("ego_calib.html")
    mtf = pick("ego_mtf.py")
    chart = pick("iso12233.png")
    if calib is None or mtf is None or chart is None:
        raise SystemExit("missing OX05B1S calibration page, ego_mtf.py, or iso12233.png")
    for src, dst in (
        (stereo, "/userdata/ego_stereo.py"),
        (calib, "/userdata/ego_calib.html"),
        (mtf, "/userdata/ego_mtf.py"),
        (chart, "/userdata/iso12233.png"),
    ):
        push(s, src, dst, timeout=60)
    adb(
        s,
        "shell",
        "sed -i 's/\\r$//' /userdata/ego_stereo.py /userdata/ego_calib.html /userdata/ego_mtf.py; "
        "kill $(ps | awk '/ego_stereo.py/ && !/awk/ {print $1}') 2>/dev/null; "
        "sleep 1; sh /userdata/camevision-stereo.sh",
        timeout=40,
    )
    check = subprocess.run(
        [
            ADB, "-s", s, "shell",
            "n=0; while [ $n -lt 30 ]; do "
            "st=$(wget -q -O - http://127.0.0.1:8081/stat 2>/dev/null || true); "
            "echo \"$st\"; "
            "echo \"$st\" | grep -q '\"sensor\":\"OX05B1S\"' && exit 0; "
            "n=$((n+1)); sleep 1; done; exit 1",
        ],
        capture_output=True,
        timeout=45,
    )
    out = ((check.stdout or b"") + (check.stderr or b"")).decode("utf-8", "replace")
    if out.strip():
        print(out, end="" if out.endswith("\n") else "\n", flush=True)
    if check.returncode != 0:
        raise SystemExit("OX05B1S live page did not return after the overlay copy")
    print("OVERLAY_OK", flush=True)


def deploy(s: str, pylib: bool = True) -> None:
    names = _module_names(s)
    if names.count("camevision-ar0235") >= 2:
        print("camera-module-name", names.replace("\n", " ").strip(), flush=True)
        deploy_ar0235(s)
        return
    if names.count("camevision-ox05b1s") >= 2:
        print("camera-module-name", names.replace("\n", " ").strip(), flush=True)
        deploy_ox05b1s(s)
        return
    s = ensure_camevision_dtb(s)
    stereo = first_file(ROOT / "tools" / "ego_stereo.py", OV / "ego_stereo.py")
    if not stereo.is_file():
        raise SystemExit("missing SC233 overlay ego_stereo.py")
    assert_sc233_1920(stereo)
    files = [
        (stereo, "/userdata/ego_stereo.py"),
        (ROOT / "tools" / "ego_cam_sync.py", "/userdata/ego_cam_sync.py"),
        (ROOT / "tools" / "ego_calib.html", "/userdata/ego_calib.html"),
        (ROOT / "tools" / "ego_imu_hud.py", "/userdata/ego_imu_hud.py"),
        (ROOT / "tools" / "ego_led_status.py", "/userdata/ego_led_status.py"),
        (ROOT / "tools" / "camemake-logo.png", "/userdata/camemake-logo.png"),
        (first_file(ROOT / "tools" / "camevision-stereo.sh", OV / "camevision-stereo.sh"), "/userdata/camevision-stereo.sh"),
        (first_file(OV / "camevision-aiq.sh", ROOT / "tools" / "camevision-aiq.sh"), "/userdata/camevision-aiq.sh"),
        (first_file(ROOT / "tools" / "ego_hdr_on.py", OV / "ego_hdr_on.py"), "/userdata/ego_hdr_on.py"),
        (ROOT / "tools" / "camevision-wifi.sh", "/userdata/camevision-wifi.sh"),
        (ROOT / "tools" / "wpa_camevision.conf", "/userdata/wpa_camevision.conf"),
        (ROOT / "tools" / "S99ego-stereo", "/userdata/S99ego-stereo"),
        (ROOT / "tools" / "S11hwclock", "/userdata/S11hwclock"),
        (ROOT / "tools" / "ego_health.py", "/userdata/ego_health.py"),
        (first_file(OV / "firmware-name"), "/userdata/firmware-name"),
        (ROOT / "tools" / "ego_record.py", "/userdata/ego_record.py"),
        (first_file(ROOT / "tools" / "ego-stereo-watch.sh", OV / "ego-stereo-watch.sh"), "/userdata/ego-stereo-watch.sh"),
        (first_file(ROOT / "tools" / "libego_trig.so", OV / "libego_trig.so"), "/userdata/libego_trig.so"),
        (first_file(ROOT / "tools" / "libego_wb.so", OV / "libego_wb.so"), "/userdata/libego_wb.so"),
        (first_file(ROOT / "tools" / "ego_depth_rtsp.py", OV / "ego_depth_rtsp.py"), "/userdata/ego_depth_rtsp.py"),
        (ROOT / "tools" / "ego_mp4.py", "/userdata/ego_mp4.py"),
        (ROOT / "tools" / "ego_sd.py", "/userdata/ego_sd.py"),
        (ROOT / "tools" / "ego_phone_link.py", "/userdata/ego_phone_link.py"),
        (ROOT / "tools" / "ego_phone_gadget.sh", "/userdata/ego_phone_gadget.sh"),
        (ROOT / "tools" / "ego_mtf.py", "/userdata/ego_mtf.py"),
        (ROOT / "tools" / "iso12233.png", "/userdata/iso12233.png"),
        (OV / "camevision-uvc-bridge.py", "/userdata/camevision-uvc-bridge.py"),
        (OV / "camevision-uvc-start.sh", "/userdata/camevision-uvc-start.sh"),
        (OV / "_lock_uvc_safe.sh", "/userdata/_lock_uvc_safe.sh"),
    ]
    for src, dst in files:
        if src is not None and src.is_file():
            push(s, src, dst)
    so = first_file(ROOT / "build" / "libego_stereo.so", OV / "libego_stereo.so")
    if so is not None and so.stat().st_size > 4000:
        push(s, so, "/userdata/libego_stereo.so")
    models = first_dir(OV / "models", ROOT / "tools" / "models")
    if models is not None:
        push_dir(s, models, "/userdata/models")
    kmpp = first_file(OV / "kmpp-rt52.ko")
    if kmpp is not None:
        push(s, kmpp, "/userdata/kmpp-rt52.ko", timeout=60)
    iq = first_file(
        OV / "iqfiles" / IQ_NAME,
        ROOT / "tools" / "iqfiles" / IQ_NAME,
    )
    if iq is None:
        raise SystemExit("missing SC233HGS IQ")
    adb(s, "shell", "mkdir -p /userdata/iqfiles")
    push(s, iq, "/userdata/iqfiles/" + IQ_NAME)
    sensor_json = os.environ.get("CAMEVISION_SENSOR_JSON", "")
    if sensor_json and Path(sensor_json).is_file():
        adb(s, "shell", "mkdir -p /userdata/camevision")
        push(s, Path(sensor_json), "/userdata/camevision/sensor.json")

    kos = first_dir(
        OV / "swt6621-rt52",
        ROOT / "build" / "live" / "swt6621-rt52",
    )
    fw = first_dir(
        OV / "swt6621_fw",
        ROOT / "build" / "live" / "swt6621_fw",
    )
    if kos is not None:
        push_dir(s, kos, "/userdata/swt6621-rt52")
    else:
        print("WARN Wi-Fi modules not in this package — imaging still installs", flush=True)
    if fw is not None:
        push_dir(s, fw, "/userdata/swt6621_fw")

    adb(
        s,
        "shell",
        "sed -i 's/\\r$//' /userdata/ego_stereo.py /userdata/ego_cam_sync.py "
        "/userdata/ego_calib.html /userdata/ego_imu_hud.py /userdata/ego_led_status.py "
        "/userdata/ego_hdr_on.py "
        "/userdata/camevision-stereo.sh /userdata/camevision-aiq.sh "
        "/userdata/camevision-wifi.sh "
        "/userdata/camevision-uvc-bridge.py /userdata/camevision-uvc-start.sh "
        "/userdata/_lock_uvc_safe.sh "
        "/userdata/wpa_camevision.conf /userdata/S99ego-stereo /userdata/S11hwclock "
        "/userdata/ego_health.py /userdata/ego_record.py /userdata/ego_mtf.py "
        "/userdata/ego_mp4.py /userdata/ego_sd.py /userdata/ego_phone_link.py /userdata/ego_phone_gadget.sh "
        "/userdata/ego-stereo-watch.sh /userdata/ego_depth_rtsp.py; "
        "chmod 755 /userdata/ego_phone_gadget.sh "
        "/userdata/camevision-stereo.sh /userdata/camevision-aiq.sh "
        "/userdata/camevision-wifi.sh /userdata/ego-stereo-watch.sh "
        "/userdata/camevision-uvc-start.sh /userdata/_lock_uvc_safe.sh "
        "/userdata/S99ego-stereo /userdata/S11hwclock; "
        "rm -f /userdata/uvc-webcam.on /userdata/camevision-am.on; "
        "mount -o remount,rw / 2>/dev/null; "
        "cp -f /userdata/S99ego-stereo /etc/init.d/S99ego-stereo; "
        "cp -f /userdata/S11hwclock /etc/init.d/S11hwclock; "
        "chmod 755 /etc/init.d/S99ego-stereo /etc/init.d/S11hwclock; "
        "mount -o remount,ro / 2>/dev/null; "
        "if [ -f /userdata/iqfiles/" + IQ_NAME + " ]; then "
        "mount -o remount,rw /oem 2>/dev/null; "
        "for d in /oem/usr/share/iqfiles /userdata/iqfiles /userdata/iqfiles-all; do "
        "[ -d \"$d\" ] || continue; "
        "find \"$d\" -maxdepth 1 -type f -name 'sc233hgs_*_default.json' "
        "! -name '" + IQ_NAME + "' -exec rm -f {} +; done; "
        "cp -f /userdata/iqfiles/" + IQ_NAME + " "
        "/oem/usr/share/iqfiles/" + IQ_NAME + "; "
        "ln -sfn " + IQ_NAME + " "
        "/oem/usr/share/iqfiles/sc233hgs_default_default.json; fi",
        timeout=30,
    )

    print("=== start IQ / 3A ===", flush=True)
    adb(s, "shell", "sh /userdata/camevision-aiq.sh", timeout=90)

    if pylib:
        wheels = first_dir(
            ROOT / "build" / "wheels",
            ROOT / "restore" / "CameVision-EGO-SC233HGS" / "wheels",
        )
        extract = first_file(
            ROOT / "tools" / "cv_ego_extract_pylib.py",
            OV / "cv_ego_extract_pylib.py",
        )
        if wheels is None or extract is None:
            raise SystemExit("no numpy/opencv wheels — depth will be broken")
        adb(s, "shell", "mkdir -p /userdata/wheels /userdata/pylib")
        for w in sorted(wheels.glob("*.whl")):
            name = w.name.lower()
            if w.stat().st_size < 8_000_000:
                continue
            if name.startswith("numpy-") or name.startswith("opencv_python_headless-4."):
                push(s, w, "/userdata/wheels/" + w.name, timeout=180)
        push(s, extract, "/userdata/cv_ego_extract_pylib.py")
        adb(
            s,
            "shell",
            "sed -i 's/\\r$//' /userdata/cv_ego_extract_pylib.py; "
            "python3 /userdata/cv_ego_extract_pylib.py",
            timeout=300,
        )
        adb(
            s,
            "shell",
            "PYTHONPATH=/userdata/pylib python3 -c 'import numpy,cv2'",
            timeout=30,
        )

    print("=== start live page ===", flush=True)
    adb(
        s,
        "shell",
        "kill $(ps | awk '/ego_stereo.py/ && !/awk/ {print $1}') 2>/dev/null; "
        "killall v4l2-ctl 2>/dev/null; sleep 1; sh /userdata/camevision-stereo.sh",
        timeout=90,
    )
    check = subprocess.run(
        [
            ADB,
            "-s",
            s,
            "shell",
            "n=0; while [ $n -lt 25 ]; do "
            "grep -q 'AWBGAIN    ON' /proc/rkisp-vir0 2>/dev/null && "
            "grep -q 'AWBGAIN    ON' /proc/rkisp-vir2 2>/dev/null && exit 0; "
            "n=$((n+1)); sleep 1; done; exit 1",
        ],
        capture_output=True,
        timeout=40,
    )
    if check.returncode != 0:
        raise SystemExit("ISP did not start after overlay — 3A did not attach")
    print("ISP on", flush=True)
    depth = subprocess.run(
        [
            ADB,
            "-s",
            s,
            "shell",
            "n=0; while [ $n -lt 45 ]; do "
            "st=$(wget -q -O - http://127.0.0.1:8081/stat 2>/dev/null || true); "
            "echo \"$st\"; "
            "if echo \"$st\" | grep -q ModuleNotFoundError; then n=$((n+1)); sleep 1; continue; fi; "
            "if ! echo \"$st\" | grep -Eq '\"kind\":\"(sgbm|bm)\"'; then n=$((n+1)); sleep 1; continue; fi; "
            "if echo \"$st\" | grep -Eq '\"hit\":[1-9]'; then echo DEPTH_OK; exit 0; fi; "
            "n=$((n+1)); sleep 1; done; exit 1",
        ],
        capture_output=True,
        timeout=60,
    )
    text = ((depth.stdout or b"") + (depth.stderr or b"")).decode("utf-8", "replace")
    if text.strip():
        print(text, end="" if text.endswith("\n") else "\n", flush=True)
    if depth.returncode != 0 or "DEPTH_OK" not in text:
        raise SystemExit("depth matcher did not start after overlay")
    print("DEPTH on", flush=True)
    print("OVERLAY_OK", flush=True)


def main() -> int:
    s = sys.argv[1] if len(sys.argv) > 1 else serial()
    print("serial", s, flush=True)
    deploy(s)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
