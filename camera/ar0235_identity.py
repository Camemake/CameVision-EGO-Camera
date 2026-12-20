#!/usr/bin/env python3
"""Write this candidate's identity with the actual chip serial on boot."""
import json
import os
import re
from pathlib import Path

PRODUCT_CODE = "CV-EGO01-OS-AR"


def chip_serial(dt_serial, cpuinfo):
    match = re.search(r"^Serial\s*:\s*([0-9a-f]+)\s*$", cpuinfo, re.M | re.I)
    for candidate in (dt_serial.strip("\0 \r\n"), match[1] if match else ""):
        if re.fullmatch(r"[0-9a-f]{16}", candidate, re.I) and int(candidate, 16):
            return candidate.lower()
    raise ValueError("device tree and cpuinfo did not report a chip serial")


def main():
    dt = Path("/proc/device-tree/serial-number")
    serial = chip_serial(dt.read_text() if dt.is_file() else "",
                         Path("/proc/cpuinfo").read_text())
    board = Path("/userdata/camevision/board.json")
    board.parent.mkdir(parents=True, exist_ok=True)
    data = json.dumps({
        "product": "ego-dual",
        "configuration": "ar0235-stereo",
        "product_code": PRODUCT_CODE,
        "serial": serial,
        "test_image": "ar0235-raw30-candidate",
        "sensors": [{"model": "AR0235"}, {"model": "AR0235"}],
    }, indent=2) + "\n"
    if board.is_file() and board.read_text() == data:
        return
    temp = board.with_suffix(".tmp")
    temp.write_text(data)
    os.replace(temp, board)


if __name__ == "__main__":
    main()
