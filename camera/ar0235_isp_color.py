#!/usr/bin/env python3
"""Temporary ISP35 black level, white balance and output gamma via V4L2."""
import errno
import fcntl
import mmap
import os
import struct

from _vgrab import (VIDIOC_DQBUF, VIDIOC_QBUF, VIDIOC_QUERYBUF, VIDIOC_REQBUFS,
                    VIDIOC_STREAMOFF, VIDIOC_STREAMON)

# Verified on both nodes via VIDIOC_G_FMT. Field offsets below are generated
# by ar0235_isp_layout.py against Rockchip BSP db3b7443ed53c36e19543b6a7fbb99ac93c878ad.
META, MMAP = 14, 1
SIZE, BLS, AWB, GAMMA = 13065, 1 << 1, 1 << 5, 1 << 9
BLS_OFFSET, AWB_OFFSET, GAMMA_OFFSET = 1745, 1791, 6315
AWB_RED = (14, 22, 30)
AWB_BLUE = (12, 20, 28)


def build_params(red, blue, gamma=False, black=None, shadow_gain=1.0, digital_gain=1.0):
    if not all(0.5 <= gain <= 3 for gain in (red, blue)):
        raise ValueError("white balance outside supported test range (0.5–3×)")
    data = bytearray(SIZE)
    if black is not None and not 0 <= black <= 1023:
        raise ValueError("black-level register value must be in [0, 1023]")
    if not 1 <= shadow_gain <= 4 or (shadow_gain != 1 and not gamma):
        raise ValueError("shadow gain must be 1–4× and requires gamma")
    if not 1 <= digital_gain <= 4 or (digital_gain != 1 and not gamma):
        raise ValueError("digital gain must be 1–4× and requires gamma")
    mask = AWB | (GAMMA if gamma else 0) | (BLS if black is not None else 0)
    struct.pack_into("<QQQI", data, 0, mask, mask, mask, 0)
    if black is not None:
        struct.pack_into("<4H", data, BLS_OFFSET + 20, *([black] * 4))
        struct.pack_into("<I", data, BLS_OFFSET + 42, 0xFFFFF)  # preserve default OB ceiling
    struct.pack_into("<16H", data, AWB_OFFSET, *([256] * 16))
    # Gain sets 0–2 are the Bayer-stage gains. Keep the separate post gains
    # (offsets 0–7) at unity; otherwise the gains are applied twice.
    for channel, offsets in ((red, AWB_RED), (blue, AWB_BLUE)):
        for offset in offsets:
            struct.pack_into("<H", data, AWB_OFFSET + offset, round(channel * 256))
    if gamma:
        # With this ISP35 equal-segment mode (dense disabled), neutral ramps
        # use 32 intervals over the input range. Fill remaining UAPI slots.
        values = []
        for n in range(49):
            x = min(n * digital_gain / 32, 1)
            # Lift midtones while preserving black, white, and highlight ordering.
            x = shadow_gain * x / (1 + (shadow_gain - 1) * x)
            y = 12.92 * x if x < 0.0031308 else 1.055 * x ** (1 / 2.4) - 0.055
            values.append(round(y * 4095))
        struct.pack_into("<BBH49H", data, GAMMA_OFFSET, 1, 0, 0, *values)
    return data


def queue_params(stack, path, data):
    fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
    stack.callback(os.close, fd)
    fmt = bytearray(208)
    struct.pack_into("<I", fmt, 0, META)
    fcntl.ioctl(fd, 0xC0D05604, fmt)  # VIDIOC_G_FMT
    expected = struct.unpack_from("<I", fmt, 12)[0]
    if fmt[8:12] != b"RK1P" or expected != SIZE or len(data) != expected:
        raise RuntimeError(f"{path}: unsupported ISP params format {fmt[8:12]!r}/{expected}")
    req = bytearray(struct.pack("<IIIII", 2, META, MMAP, 0, 0))
    fcntl.ioctl(fd, VIDIOC_REQBUFS, req)
    count = struct.unpack_from("<I", req)[0]
    if not 1 <= count <= 8:
        raise RuntimeError(f"{path}: unexpected metadata buffer count {count}")
    buf = bytearray(88)
    struct.pack_into("<II", buf, 0, 0, META)
    struct.pack_into("<I", buf, 60, MMAP)
    fcntl.ioctl(fd, VIDIOC_QUERYBUF, buf)
    offset = struct.unpack_from("<I", buf, 64)[0]
    length = struct.unpack_from("<I", buf, 72)[0]
    if length < expected:
        raise RuntimeError(f"{path}: metadata buffer only {length} bytes")
    mapped = stack.enter_context(mmap.mmap(fd, length, offset=offset))
    mapped[:expected] = data
    struct.pack_into("<I", buf, 8, expected)
    fcntl.ioctl(fd, VIDIOC_QBUF, buf)
    fcntl.ioctl(fd, VIDIOC_STREAMON, struct.pack("<I", META))
    stack.callback(fcntl.ioctl, fd, VIDIOC_STREAMOFF, struct.pack("<I", META))

    def replace(payload, frame_id):
        """Recycle the metadata buffer only after the driver returns it."""
        dq = bytearray(88)
        struct.pack_into("<I", dq, 4, META)
        struct.pack_into("<I", dq, 60, MMAP)
        try:
            fcntl.ioctl(fd, VIDIOC_DQBUF, dq)
        except OSError as exc:
            if exc.errno == errno.EAGAIN:
                return False
            raise
        mapped[:expected] = payload
        struct.pack_into("<I", mapped, 24, frame_id)
        fcntl.ioctl(fd, VIDIOC_QBUF, buf)
        return True

    return replace
