#!/usr/bin/env python3
"""Verify AR0235 external trigger with both RAW receivers open."""
import argparse
import fcntl
import mmap
import os
import select
import signal
import struct
import subprocess
import time
from contextlib import ExitStack
from pathlib import Path
from statistics import median

from ar0235_raw_check import counters, i2c, interrupted
from _vgrab import Grabber

EYES = ((3, "/dev/video1", "rkcif-mipi-lvds"),
        (6, "/dev/video12", "rkcif-mipi-lvds2"))
RESET, GPIO_CTL, GPI, SLAVE = 0x301A, 0x30F8, 0x3026, 0x3CCA
MASK = 0xC


def gpio(stack):
    req = bytearray(364)
    struct.pack_into("<II", req, 0, 18, 19)
    struct.pack_into("<I", req, 256, 2)  # outputs, initially low
    req[324:335] = b"ar0235-test"
    struct.pack_into("<I", req, 356, 2)
    chip = os.open("/dev/gpiochip6", os.O_RDONLY)
    try:
        fcntl.ioctl(chip, 0xC16CB403, req)
    finally:
        os.close(chip)
    stack.callback(os.close, struct.unpack_from("<i", req, 360)[0])
    fd = os.open("/dev/mem", os.O_RDWR | os.O_SYNC)
    try:
        bank = stack.enter_context(mmap.mmap(fd, 0x1000, offset=0x21A00000))
    finally:
        os.close(fd)

    def drive(bits):
        # One masked write changes both GPIO6_C2 and GPIO6_C3 together.
        struct.pack_into("<I", bank, 4, (MASK << 16) | bits)

    stack.callback(drive, 0)
    return drive


def collect(caps, seconds, pixels=False):
    frames = [[], []]
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        ready, _, _ = select.select([c.fd for c in caps], [], [],
                                    max(0, deadline - time.monotonic()))
        for eye, cap in enumerate(caps):
            if cap.fd in ready:
                frame = cap.grab_data(timeout=0) if pixels else cap.grab(timeout=0)
                if frame:
                    frames[eye].append(frame)
    return frames


def restore(bus, saved):
    for reg in (SLAVE, GPIO_CTL, GPI, RESET):
        i2c(bus, reg, saved[reg])


def test(hz, pulses, pair_prefix, exposure):
    procs = [Path("/proc") / cif for _, _, cif in EYES]
    with ExitStack() as stack:
        caps, saved = [], []
        for bus, dev, _ in EYES:
            pm = Path(f"/sys/bus/i2c/devices/{bus}-0036/power/control")
            stack.callback(pm.write_text, pm.read_text())
            pm.write_text("on\n")
            if exposure is not None:
                # Set both eyes to the same integration time for the test pair.
                prior = i2c(bus, 0x3012)
                stack.callback(i2c, bus, 0x3012, prior)
            fmt = subprocess.check_output(
                ["v4l2-ctl", "-d", dev,
                 "--set-fmt-video=width=1920,height=1200,pixelformat=BA10",
                 "--get-fmt-video"], text=True)
            if "'BA10'" not in fmt or "1920/1200" not in fmt or "3072000" not in fmt:
                raise RuntimeError(f"unexpected RAW format:\n{fmt}")
            cap = Grabber(dev, 8, kernel_timestamps=True)
            stack.callback(cap.close)
            caps.append(cap)
            cap.start()
            if exposure is not None:
                i2c(bus, 0x3012, exposure)
                if i2c(bus, 0x3012) != exposure:
                    raise RuntimeError(f"bus {bus}: integration time did not latch")
            state = {reg: i2c(bus, reg) for reg in (RESET, GPIO_CTL, GPI, SLAVE)}
            saved.append(state)
            stack.callback(restore, bus, state)
        collect(caps, 0.25)
        baseline = [len(f) for f in collect(caps, 1)]
        print(f"baseline frames (1 s): {baseline}")
        if any(n < 28 for n in baseline):
            raise RuntimeError("free-running baseline failed")

        # Make both sensor inputs high impedance before enabling the SoC drivers.
        for (bus, _, _), state in zip(EYES, saved):
            i2c(bus, GPIO_CTL, state[GPIO_CTL] & ~0x11)
            i2c(bus, GPI, state[GPI] & ~0x0380)
            i2c(bus, RESET, state[RESET] | 0x0900)
        drive = gpio(stack)
        for bits, expected in ((0, [0, 0]), (4, [1, 0]), (8, [0, 1]), (0, [0, 0])):
            drive(bits)
            time.sleep(0.01)
            actual = [i2c(bus, GPI) & 1 for bus, _, _ in EYES]
            print(f"trigger line mask={bits:#x} sensor levels={actual}")
            if actual != expected:
                raise RuntimeError("physical trigger input mapping did not match")
        for bus, _, _ in EYES:
            i2c(bus, SLAVE, 1)
        collect(caps, 0.15)
        for bus, _, _ in EYES:
            i2c(bus, RESET, i2c(bus, RESET) & ~4)
            print(f"bus={bus} mode={i2c(bus, RESET):#06x} slave={i2c(bus, SLAVE):#06x}")
        collect(caps, 0.4)
        quiet = [len(f) for f in collect(caps, 1)]
        print(f"no-pulse frames (1 s): {quiet}")
        if any(quiet):
            raise RuntimeError("slave mode did not gate both eyes")

        before = [counters(p) for p in procs]
        matched, skew, edges, timestamps = [0, 0], [], [], [[], []]
        pair = None
        start = time.monotonic()
        for n in range(pulses):
            edge = time.monotonic()
            edges.append(edge)
            try:
                drive(MASK)
                time.sleep(0.001)
            finally:
                drive(0)
            save = pair_prefix is not None and n == pulses - 1
            frames = collect(caps, max(0, start + (n + 1) / hz - time.monotonic()), pixels=save)
            valid = [len(f) == 1 and f[0][2] == 3072000 and f[0][0] >= edge for f in frames]
            for eye, ok in enumerate(valid):
                matched[eye] += ok
                if ok:
                    timestamps[eye].append(frames[eye][0][0])
            if pulses <= 10 or n in (0, pulses - 1) or not all(valid):
                latency = [[round((f[0] - edge) * 1000, 3) for f in fs] for fs in frames]
                print(f"pulse {n+1}: frames={[len(f) for f in frames]} V4L2 latency_ms={latency}")
            if all(valid):
                skew.append(abs(frames[0][0][0] - frames[1][0][0]) * 1000)
                if save:
                    pair = [fs[0][3] for fs in frames]
        after = [counters(p) for p in procs]
        errors = [{k: b[k] - a[k] for k in a.keys() & b.keys() if k != "total"}
                  for a, b in zip(before, after)]
        quiet = [len(f) for f in collect(caps, 1)]
        pulse_hz = (pulses - 1) / (edges[-1] - edges[0])
        rates = [(len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 1 else 0
                 for ts in timestamps]
        print(f"measured pulse rate: {pulse_hz:.3f} Hz; V4L2 frame rates: "
              f"{[round(rate, 3) for rate in rates]} fps")
        print(f"matched pulses: {matched}/{pulses}; no-pulse frames afterward: {quiet}; CSI deltas: {errors}")
        if skew:
            print(f"V4L2 skew median/max: {median(skew):.3f}/{max(skew):.3f} ms; "
                  f"timestamp flags: {[hex(c.timestamp_flags) for c in caps]}")
        if matched != [pulses, pulses] or any(quiet) or any(v for eye in errors for v in eye.values()):
            raise RuntimeError("stereo trigger test did not pass")
        if pair is not None:
            for eye, data in enumerate(pair):
                path = Path(f"{pair_prefix}-{eye}.raw")
                path.write_bytes(data)
                print(f"saved triggered frame {path}")


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, interrupted)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hz", type=float, default=1)
    parser.add_argument("--pulses", type=int, default=10)
    parser.add_argument("--pair-prefix", type=Path, help="save a matched RAW frame from the last pulse")
    parser.add_argument("--exposure-lines", type=int)
    args = parser.parse_args()
    if not 1 <= args.hz <= 30 or not 2 <= args.pulses <= 20 * args.hz:
        parser.error("use 1–30 Hz and at least two pulses in at most 20 seconds")
    if args.exposure_lines is not None and not 1 <= args.exposure_lines < 4870:
        parser.error("integration time must fit the 4870-line RAW30 frame")
    test(args.hz, args.pulses, args.pair_prefix, args.exposure_lines)
