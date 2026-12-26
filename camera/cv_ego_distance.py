#!/usr/bin/env python3
"""Five millimetre distances from the stereo SC233HGS cameras.

This is the example reader. The live page leaves stereo measuring off.
A custom program can start stereo_measure_loop, or run
camera/cv_ego_stereo_depth.py, with this board's finished
charuco_calib.json. GET /stat then carries depth_points in millimetres.
This program prints those five points.
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import time
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
MARKS = (("1", 0.25, 0.25), ("2", 0.75, 0.25), ("3", 0.50, 0.50), ("4", 0.25, 0.75), ("5", 0.75, 0.75))


def adb_exe() -> str:
    env = os.environ.get("CAMEVISION_ADB")
    if env and Path(env).is_file():
        return env
    for cand in (
        HERE.parent / "host" / "adb.exe",
        Path(r"C:\Users\stefa\Desktop\Cursor packages\CameVision Ego\host\adb.exe"),
        Path(r"C:\Users\stefa\AppData\Local\Android\Sdk\platform-tools\adb.exe"),
    ):
        if cand.is_file():
            return str(cand)
    return "adb"


def ensure_forward() -> None:
    subprocess.run(
        [adb_exe(), "forward", "tcp:8081", "tcp:8081"],
        capture_output=True,
        timeout=10,
    )


def get_json(path: str) -> dict:
    with urllib.request.urlopen("http://127.0.0.1:8081" + path, timeout=4) as resp:
        return json.loads(resp.read().decode("utf-8"))


def main() -> int:
    parser = argparse.ArgumentParser(description="Read five stereo millimetre points")
    parser.add_argument("--seconds", type=float, default=8.0)
    args = parser.parse_args()
    ensure_forward()
    t0 = time.time()
    last = None
    while time.time() - t0 < float(args.seconds):
        stat = get_json("/stat")
        last = stat
        points = stat.get("depth_points") or []
        center = stat.get("depth_center_mm")
        kind = stat.get("depth_kind") or stat.get("kind") or ""
        bits = []
        for item in points:
            bits.append("%s=%s%s" % (item.get("id"), item.get("v"), item.get("u") or ""))
        print(
            "center=%s mm  %s  %s" % (center, " ".join(bits), kind),
            flush=True,
        )
        time.sleep(0.5)
    if not last or not last.get("depth_points"):
        print("no stereo millimetre points yet", flush=True)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
