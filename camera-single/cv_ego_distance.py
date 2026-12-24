#!/usr/bin/env python3
"""Five millimetre distances from the One SC233HGS depth page.

Open the live page on Depth, then run this program. It reads GET /stat and
prints the five fixed points. After a finished cobot calibration those
readings are millimetres from CAM0, the fisheye file, and IMU0.

The live page no longer draws these points. This example is the place to
read them.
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
    ):
        if cand.is_file():
            return str(cand)
    return "adb"


def ensure_forward() -> None:
    subprocess.run(
        [adb_exe(), "forward", "tcp:8081", "tcp:8081"],
        capture_output=True,
        text=True,
        timeout=20,
    )


def http_json(path: str, timeout: float = 4.0) -> dict:
    with urllib.request.urlopen("http://127.0.0.1:8081" + path, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def keep_depth() -> None:
    body = b"view=depth"
    req = urllib.request.Request("http://127.0.0.1:8081/cfg", data=body, method="POST")
    req.add_header("Content-Type", "application/x-www-form-urlencoded")
    with urllib.request.urlopen(req, timeout=4.0) as resp:
        resp.read()


def one_read() -> dict:
    stat = http_json("/stat")
    points = stat.get("depth_points")
    if not points:
        return {
            "ok": False,
            "err": "depth_points missing. Open Depth on the live page, then read again.",
            "kind": stat.get("kind"),
            "view_hint": "POST /cfg view=depth",
        }
    out = []
    for i, mark in enumerate(MARKS):
        src = points[i] if i < len(points) else {}
        out.append(
            {
                "id": src.get("id") or mark[0],
                "x": src.get("x", mark[1]),
                "y": src.get("y", mark[2]),
                "mm": src.get("v"),
                "unit": src.get("u") or stat.get("depth_point_unit") or "",
            }
        )
    return {
        "ok": True,
        "kind": stat.get("kind"),
        "unit": stat.get("depth_point_unit") or "",
        "center_mm": stat.get("depth_center_mm"),
        "points": out,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Read the five millimetre depth points.")
    parser.add_argument("--seconds", type=float, default=0.0, help="Keep reading for this many seconds. 0 reads once.")
    parser.add_argument("--out", default="", help="Write the latest JSON here.")
    args = parser.parse_args()
    ensure_forward()
    keep_depth()
    deadline = time.time() + max(0.0, args.seconds)
    latest = None
    while True:
        latest = one_read()
        print(json.dumps(latest, ensure_ascii=False), flush=True)
        if args.seconds <= 0 or time.time() >= deadline:
            break
        time.sleep(0.25)
    if args.out and latest is not None:
        Path(args.out).write_text(json.dumps(latest, indent=2), encoding="utf-8")
    return 0 if latest and latest.get("ok") else 1


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as exc:
        print(json.dumps({"ok": False, "err": str(exc)}), flush=True)
        raise SystemExit(1)
