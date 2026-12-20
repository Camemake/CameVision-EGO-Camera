#!/usr/bin/env python3
"""Convert one full-range BT.601 NV12 hardware ISP output to a PNG."""
import argparse
from pathlib import Path

import cv2
import numpy as np


def decode_nv12(data, width, height):
    if width % 2 or height % 2 or len(data) != width * height * 3 // 2:
        raise ValueError(f"expected a tightly packed {width}x{height} NV12 frame")
    y = np.frombuffer(data, np.uint8, width * height).reshape(height, width)
    uv = np.frombuffer(data, np.uint8, offset=y.size).reshape(height // 2, width // 2, 2)
    u, v = cv2.resize(uv, (width, height), interpolation=cv2.INTER_LINEAR).astype(np.float32).transpose(2, 0, 1)
    u -= 128
    v -= 128
    bgr = np.stack((y + 1.772 * u, y - 0.344136 * u - 0.714136 * v, y + 1.402 * v), axis=-1)
    return np.clip(np.rint(bgr), 0, 255).astype(np.uint8), y, uv


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--display-srgb", action="store_true",
                        help="apply the sRGB display curve when ISP output gamma is disabled")
    args = parser.parse_args()
    bgr, y, uv = decode_nv12(args.input.read_bytes(), 1920, 1200)
    print("Y p1/p50/p99:", np.percentile(y, [1, 50, 99]))
    print("U/V p1/p50/p99:", np.percentile(uv.reshape(-1, 2), [1, 50, 99], axis=0).T)
    if args.display_srgb:
        x = np.arange(256) / 255
        curve = np.where(x < 0.0031308, 12.92 * x, 1.055 * x ** (1 / 2.4) - 0.055)
        bgr = np.rint(curve * 255).astype(np.uint8)[bgr]
    if not cv2.imwrite(str(args.output), bgr):
        raise SystemExit(f"cannot write {args.output}")
