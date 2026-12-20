#!/usr/bin/env python3
"""Demosaic a Rockchip CIF RAW10 frame without ISP processing."""
import argparse
from pathlib import Path

import cv2
import numpy as np


def decode(data, width, height, stride, packing):
    row_bytes = width * 2 if packing == "u16le" else width * 5 // 4
    if height < 2 or width < 4 or width % 4 or stride < row_bytes:
        raise ValueError("invalid width, height, or stride for RAW10")
    if len(data) != stride * height:
        raise ValueError(f"{len(data)} bytes; expected one {stride * height}-byte frame")
    rows = np.frombuffer(data, np.uint8).reshape(height, stride)[:, :row_bytes]
    if packing == "u16le":
        image = rows.copy().view("<u2")
        if np.any(image > 1023):
            raise ValueError("samples exceed ten bits; check CIF low alignment")
        return image
    # Rockchip CIF compact writes contiguous little-endian 10-bit samples,
    # not the 4 MSB bytes + 1 LSB byte used on the CSI-2 wire.
    b = rows.reshape(height, -1, 5).astype(np.uint16)
    return np.stack(((b[..., 0] | b[..., 1] << 8) & 1023,
                     (b[..., 1] >> 2 | b[..., 2] << 6) & 1023,
                     (b[..., 2] >> 4 | b[..., 3] << 4) & 1023,
                     b[..., 3] >> 6 | b[..., 4] << 2), axis=-1).reshape(height, width)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--packing", choices=("compact", "u16le"), required=True)
    parser.add_argument("--stride", type=int, required=True)
    parser.add_argument("--width", type=int, default=1920)
    parser.add_argument("--height", type=int, default=1200)
    parser.add_argument("--phase", choices=("RGGB", "GRBG", "GBRG", "BGGR"), required=True)
    parser.add_argument("--black-level", type=int, default=0,
                        help="subtract the sensor pedestal for display only")
    parser.add_argument("--gray-world", action="store_true",
                        help="estimate preview-only white balance from unclipped midtones")
    args = parser.parse_args()
    bayer = decode(args.input.read_bytes(), args.width, args.height, args.stride, args.packing)
    sites = [bayer[y::2, x::2] for y, x in ((0, 0), (0, 1), (1, 0), (1, 1))]
    print("Bayer site medians:", [float(np.median(site)) for site in sites])
    print("RAW min, p1, p50, p99, max:", np.percentile(bayer, [0, 1, 50, 99, 100]))
    if not 0 <= args.black_level < 1023:
        parser.error("black level must be in [0, 1022]")
    bgr16 = cv2.cvtColor(bayer, getattr(cv2, f"COLOR_Bayer{args.phase}2BGR"))
    linear = np.maximum(bgr16.astype(np.float32) - args.black_level, 0) / (1023 - args.black_level)
    if args.gray_world:
        lightness = linear.mean(axis=2)
        mask = (lightness > 0.015) & (lightness < 0.25) & (linear.max(axis=2) < 0.95)
        if mask.any():
            neutral = linear[mask].mean(axis=0)
            gains = np.clip(neutral[1] / np.maximum(neutral, 0.001), 0.25, 4)
            print("Preview BGR gains:", gains)
            linear = np.clip(linear * gains, 0, 1)
    srgb = np.where(linear < 0.0031308, 12.92 * linear, 1.055 * linear ** (1 / 2.4) - 0.055)
    if not cv2.imwrite(str(args.output), np.rint(srgb * 255).astype(np.uint8)):
        raise SystemExit(f"cannot write {args.output}")


if __name__ == "__main__":
    main()
