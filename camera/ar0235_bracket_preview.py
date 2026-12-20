#!/usr/bin/env python3
"""Merge a static AR0235 bracket after linear hardware ISP readback."""
import argparse
from pathlib import Path

import cv2
import numpy as np

from ar0235_isp_preview import decode_nv12
from ar0235_raw_preview import decode

W, H, STRIDE = 1920, 1200, 2560


def load_pair(directory, lines, eye):
    base = directory / f"ar0235-backlight-{lines}-{eye}"
    bayer = decode(base.with_suffix(".raw").read_bytes(), W, H, STRIDE, "compact")
    bgr, _, _ = decode_nv12(base.with_suffix(".nv12").read_bytes(), W, H)
    peak = np.maximum.reduce([bayer[y::2, x::2] for y in range(2) for x in range(2)])
    # Include adjacent Bayer cells affected by hardware demosaicing.
    peak = cv2.dilate(peak, np.ones((3, 3), np.uint8))
    peak = cv2.resize(peak, (W, H), interpolation=cv2.INTER_NEAREST)
    return bgr, peak


def confidence(bgr, raw_peak):
    # Fade into the shorter exposure before either the post-WB RGB or
    # the RAW neighborhood clips. Use one weight for all color channels.
    peak = bgr.max(axis=2).astype(np.float32)
    weight = np.minimum((248 - peak) / 48, (1016 - raw_peak.astype(np.float32)) / 96)
    weight = np.clip(weight, 0, 1)
    return (weight * weight * (3 - 2 * weight))[..., None]


def srgb(linear):
    linear = np.clip(linear, 0, 1)
    return np.rint(255 * np.where(linear < 0.0031308, 12.92 * linear,
                                 1.055 * linear ** (1 / 2.4) - 0.055)).astype(np.uint8)


def merge(frames, reference, line_offset=0.0):
    radiance = None
    clipped = None
    for lines, bgr, raw_peak in frames:
        scale = (reference + line_offset) / (lines + line_offset)
        sample = bgr.astype(np.float32) * (scale / 255.0)
        invalid = (bgr.max(axis=2) >= 254) | (raw_peak >= 1020)
        if radiance is None:
            radiance = sample
            clipped = invalid
        else:
            weight = confidence(bgr, raw_peak)
            radiance += weight * (sample - radiance)
            clipped &= invalid
        print(f"{lines:4d} lines: clipped pixels {np.mean(invalid):.4%}", flush=True)
    return radiance, clipped


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="directory with RAW and linear NV12 pairs")
    parser.add_argument("output_directory", type=Path)
    parser.add_argument("--exposures", type=int, nargs="+", required=True)
    parser.add_argument("--reference", type=int, default=800)
    parser.add_argument("--line-offset", type=float, default=0.0,
                        help="additional effective exposure in lines, measured from RAW ratios")
    parser.add_argument("--key", type=float, default=2.0, help="global display tone exposure")
    args = parser.parse_args()
    exposures = sorted(set(args.exposures))
    if (len(exposures) < 2 or not all(0 < n < 4870 for n in exposures)
            or args.reference not in exposures or not 0 < args.key <= 16
            or not 0 <= args.line_offset < 4870):
        parser.error("use in-frame exposures, one as reference, a nonnegative line offset, and 0 < key <= 16")
    for eye in (0, 1):
        print(f"CAM{eye}")
        frames = ((n, *load_pair(args.directory, n, eye)) for n in exposures)
        radiance, clipped = merge(frames, args.reference, args.line_offset)
        print(f"clipped in every exposure: {np.mean(clipped):.4%}")
        # A peak-channel shoulder compresses highlights without changing hue ratios.
        mapped = args.key * radiance / (1 + args.key * radiance.max(axis=2, keepdims=True))
        path = args.output_directory / f"AR0235-CAM{eye}-backlight-hdr.png"
        if not cv2.imwrite(str(path), srgb(mapped)):
            raise SystemExit(f"cannot write {path}")


if __name__ == "__main__":
    main()
