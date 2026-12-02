#!/usr/bin/env python3
"""CameVision Ego Maskrom package install.

Writes loader, env, idblock, U-Boot, boot, userdata, oem, rootfs, then
that model's overlay. Select SC233HGS or AM / MIRA220.

    python tools/cv_ego_flash.py --package camevision-ego
    python tools/cv_ego_flash.py --package camevision-ego-am
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cv_ego_packages import PKG_AM, package_by_id  # noqa: E402
from cv_ego_paths import boot_img, repo_root  # noqa: E402

ROOT = repo_root()
sys.path.insert(0, str(ROOT / "tools"))



def enter_loader() -> None:
    import subprocess
    import time

    from cv_ego_paths import adb_exe, upgrade_tool

    adb = adb_exe()
    ut = upgrade_tool()
    listing = subprocess.run([adb, "devices"], capture_output=True, text=True, timeout=15).stdout or ""
    serials = [ln.split()[0] for ln in listing.splitlines() if len(ln.split()) >= 2 and ln.split()[1] == "device"]
    if not serials:
        raise SystemExit("no ADB board")
    if len(serials) > 1:
        raise SystemExit("more than one ADB board: " + ", ".join(serials))
    serial = serials[0]
    print(f"=== ADB {serial} — reboot loader ===", flush=True)
    reboot = subprocess.run([adb, "-s", serial, "reboot", "loader"], capture_output=True, timeout=20)
    reply = ((reboot.stdout or b"") + (reboot.stderr or b"")).decode("utf-8", "replace").strip()
    if reply:
        print(reply, flush=True)
    print("If Loader does not appear, unplug the USB cable and plug it back in.", flush=True)
    t0 = time.time()
    told = False
    retried = False
    while time.time() - t0 < 180:
        time.sleep(2)
        try:
            r = subprocess.run([ut, "ld"], capture_output=True, timeout=8)
        except Exception:
            r = None
        info = ""
        if r is not None:
            info = ((r.stdout or b"") + (r.stderr or b"")).decode("utf-8", "replace")
        if "Loader" in info or "Maskrom" in info:
            print(info, flush=True)
            return
        if not retried:
            listing = subprocess.run([adb, "devices"], capture_output=True, text=True, timeout=15).stdout or ""
            back = serial in listing and "device" in listing
            if back:
                print("board is on ADB again, sending reboot loader once more", flush=True)
                subprocess.run([adb, "-s", serial, "reboot", "loader"], capture_output=True, timeout=20)
                retried = True
                continue
        elapsed = int(time.time() - t0)
        if not told and elapsed >= 12:
            print("Unplug the USB cable and plug it back in. Waiting for Loader.", flush=True)
            told = True
        print(f"waiting for Loader ({elapsed}s)", flush=True)
    raise SystemExit("board did not enter Loader")


def _apply_wifi_link(ssid: str, psk: str, depth_rtsp: bool) -> None:
    """Write the Wi-Fi link after the overlay. Depth webcam only if that link is present."""
    import subprocess

    from cv_ego_paths import adb_exe

    listing = subprocess.run([adb_exe(), "devices"], capture_output=True, text=True, timeout=15).stdout or ""
    serials = [ln.split()[0] for ln in listing.splitlines() if len(ln.split()) >= 2 and ln.split()[1] == "device"]
    if len(serials) != 1:
        print("wifi link not written: expected one ADB board", flush=True)
        return
    serial = serials[0]
    adb = adb_exe()
    safe = ssid.replace("\\", "\\\\").replace('"', '\\"')
    secret = psk.replace("\\", "\\\\").replace('"', '\\"')
    wpa = (
        "ctrl_interface=/var/run/wpa_supplicant\nupdate_config=0\nap_scan=1\n\n"
        "network={\n\tssid=\"%s\"\n\tpsk=\"%s\"\n\tkey_mgmt=WPA-PSK\n\tproto=RSN\n"
        "\tpairwise=CCMP\n\tgroup=CCMP\n\tpriority=10\n\tscan_ssid=1\n}\n"
    ) % (safe, secret)
    import shutil
    import tempfile

    # The password must not stay in the package folder.
    work = Path(tempfile.mkdtemp(prefix="cv-link-"))
    try:
        _push_wifi_link(adb, serial, work, wpa, ssid, psk, depth_rtsp)
    finally:
        shutil.rmtree(work, ignore_errors=True)
    print("wifi link written; depth webcam %s" % ("on" if depth_rtsp else "off"), flush=True)


def _push_wifi_link(adb: str, serial: str, work: Path, wpa: str, ssid: str, psk: str, depth_rtsp: bool) -> None:
    import json
    import subprocess

    conf = work / "wpa_link.conf"
    conf.write_text(wpa, encoding="utf-8", newline="\n")
    subprocess.run([adb, "-s", serial, "push", str(conf), "/userdata/wpa_camevision.conf"], timeout=30)
    script = (
        "import json\n"
        "p='/userdata/camevision/viewer.json'\n"
        "try:\n"
        "    d=json.load(open(p,encoding='utf-8'))\n"
        "except Exception:\n"
        "    d={}\n"
        "d['wifi_ssid']=" + json.dumps(ssid) + "\n"
        "d['wifi_psk']=" + json.dumps(psk) + "\n"
        "d['depth_rtsp']=" + ("True" if depth_rtsp else "False") + "\n"
        "json.dump(d, open(p,'w',encoding='utf-8'), ensure_ascii=False)\n"
        "print('depth_rtsp', d['depth_rtsp'])\n"
    )
    local = conf.with_name("apply_link.py")
    local.write_text(script, encoding="utf-8", newline="\n")
    subprocess.run([adb, "-s", serial, "shell", "mkdir -p /userdata/camevision"], timeout=15)
    subprocess.run([adb, "-s", serial, "push", str(local), "/tmp/cv-apply-link.py"], timeout=20)
    subprocess.run([adb, "-s", serial, "shell", "python3 /tmp/cv-apply-link.py"], timeout=20)
    subprocess.run([adb, "-s", serial, "shell", "sh /userdata/camevision-wifi.sh"], timeout=40)
    subprocess.run(
        [adb, "-s", serial, "shell", "ps | grep ego_stereo.py | grep -v grep | awk '{print $1}' | while read p; do kill \"$p\"; done"],
        timeout=15,
    )


def main() -> int:
    p = argparse.ArgumentParser(description="CameVision Ego Maskrom package install")
    p.add_argument(
        "--prebuilt",
        action="store_true",
        help="write existing boot/overlay images (offline installer default)",
    )
    p.add_argument(
        "--rebuild",
        action="store_true",
        help="rebuild the SC233HGS Ego boot FIT before write",
    )
    p.add_argument(
        "--package",
        default="camevision-ego",
        help="camevision-ego (SC233HGS) or camevision-ego-am (MIRA220)",
    )
    p.add_argument(
        "--from-adb",
        action="store_true",
        help="board is already on ADB: reboot loader, then write the same images",
    )
    p.add_argument(
        "--depth-rtsp",
        action="store_true",
        help="turn on the depth webcam after install; ignored unless --wifi-ssid is set",
    )
    p.add_argument("--wifi-ssid", default="", help="Wi-Fi name written after the overlay")
    p.add_argument("--wifi-psk", default="", help="Wi-Fi password written after the overlay")
    args = p.parse_args()
    from cv_ego_autostart import stop_previous_installs

    print("removing previous CameVision package", flush=True)
    stop_previous_installs()
    pkg = package_by_id(args.package)
    print(f"=== install {pkg['id']}  {pkg['name']}  sensor={pkg['sensor']} ===", flush=True)
    if not pkg["ready"]:
        raise SystemExit("package not ready: " + ", ".join(pkg["missing"]))
    if args.from_adb:
        enter_loader()
    if pkg["id"] == PKG_AM:
        import cv_ego_flash_am  # noqa: E402

        print("=== Maskrom write + AM / MIRA220 overlay ===", flush=True)
        return cv_ego_flash_am.main()

    import cv_ego_wifi_full_flash  # noqa: E402

    prebuilt = args.prebuilt or (not args.rebuild and boot_img() is not None)
    if not prebuilt:
        import cv_ego_wifi_fix_dtb  # noqa: E402
        import cv_pack_release02  # noqa: E402

        print("=== rebuild Ego Wi-Fi + RTC boot FIT ===", flush=True)
        rc = cv_ego_wifi_fix_dtb.main()
        if rc:
            return rc
        print("=== pack restore/CameVision-EGO-SC233HGS ===", flush=True)
        rc = cv_pack_release02.main()
        if rc:
            return rc
    elif boot_img() is None:
        raise SystemExit("missing camevision_boot_ego.img — run with --rebuild or pack the offline kit")
    else:
        print("=== using prebuilt SC233HGS boot FIT ===", flush=True)
    print("=== Maskrom write + SC233HGS overlay ===", flush=True)
    rc = cv_ego_wifi_full_flash.main()
    if rc == 0 and (args.wifi_ssid or "").strip():
        _apply_wifi_link(args.wifi_ssid.strip(), args.wifi_psk or "", bool(args.depth_rtsp))
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
