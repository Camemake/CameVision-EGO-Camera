#!/usr/bin/env python3
"""Bounded RV1126B CIF bring-up capture; run on the camera alongside _vgrab.py."""
import argparse
import re
import signal
import subprocess
import time
from pathlib import Path

from _vgrab import Grabber


def i2c(bus, reg, value=None, length=2):
    addr = [hex(reg >> 8), hex(reg & 255)]
    cmd = ["i2ctransfer", "-f", "-y", str(bus)]
    if value is None:
        result = subprocess.check_output(cmd + ["w2@0x36", *addr, f"r{length}"])
        return int.from_bytes(bytes(int(item, 16) for item in result.split()), "big")
    data = [hex(b) for b in value.to_bytes(length, "big")]
    subprocess.run(cmd + [f"w{2 + length}@0x36", *addr, *data], check=True)


def interval(cap, proc, seconds, stride, size, path=None, warmup=0.25):
    ready = time.monotonic() + warmup
    while time.monotonic() < ready:
        cap.grab(timeout=0.05)
    samples = []
    saved = None
    start = time.monotonic()
    before = counters(proc)
    while time.monotonic() - start < seconds:
        if path and saved is None:
            frame = cap.grab_data(timeout=0.1)
            if frame and frame[2] == size:
                saved = frame[3]
        else:
            frame = cap.grab(timeout=0.1)
        if frame:
            samples.append(frame[:3])
    elapsed = time.monotonic() - start
    after = counters(proc)
    span = samples[-1][0] - samples[0][0] if len(samples) > 1 else 0
    stats = {k: after[k] - before[k] for k in before.keys() & after.keys()}
    print(f"frames={len(samples)} wall={elapsed:.3f}s delivered={len(samples)/elapsed:.2f}fps "
          f"span={span:.3f}s between={((len(samples)-1)/span if span else 0):.2f}fps "
          f"stride={stride} bytes={size} {stats}", flush=True)
    if saved is not None:
        Path(path).write_bytes(saved)
        print(f"saved={path}", flush=True)


def counters(proc):
    return {key: int(val) for key, val in re.findall(
        r"^\s*(total|csi size err|err sot sync|err crc|err ecc2|err fs/fe not match):\s*(\d+)",
        proc.read_text(), re.M)}


def phy(addr, value=None):
    cmd = ["devmem", hex(addr), "32"]
    if value is None:
        return int(subprocess.check_output(cmd), 16)
    subprocess.run(cmd + [hex(value)], check=True)


def run(args):
    bus, dev, cif, base = (
        (3, "/dev/video1", "rkcif-mipi-lvds", 0x21c40000),
        (6, "/dev/video12", "rkcif-mipi-lvds2", 0x21c50000),
    )[args.eye]
    pm = Path(f"/sys/bus/i2c/devices/{bus}-0036/power/control")
    compact = Path(f"/sys/bus/platform/devices/{cif}/compact_test")
    align = compact.with_name("is_high_align")
    proc = Path("/proc") / cif
    fmt = ["v4l2-ctl", "-d", dev,
           f"--set-fmt-video=width=1920,height=1200,pixelformat={args.fourcc}", "--get-fmt-video"]
    pm_before, compact_before = pm.read_text().strip(), compact.read_text().strip()
    align_before = re.search(r"\]\s+(\d)", align.read_text())[1]
    settle_regs = [base + offset for offset in (0x160, 0x1e0, 0x260, 0x2e0, 0x360)]
    phase_reg = base + 0x38
    clock_reg = base + 0x128
    writes = dict(args.reg)
    if args.pattern:
        writes.update({0x3072: 128, 0x3074: 384, 0x3076: 640, 0x3078: 896, 0x3070: 1})
    cap = None
    prior = {}
    try:
        pm.write_text("on\n")
        for reg, value in writes.items():
            prior[reg] = i2c(bus, reg)
            i2c(bus, reg, value)
            actual = i2c(bus, reg)
            if actual != value:
                raise RuntimeError(f"register {reg:#06x} wrote {value:#06x}, read {actual:#06x}")
        if args.unpacked:
            compact.write_text("0\n")
            align.write_text("0\n")
        info = subprocess.check_output(fmt, text=True)
        if (re.search(r"Pixel Format\s*:\s*'(.{4})'", info)[1] != args.fourcc
                or not re.search(r"Width/Height\s*:\s*1920/1200\b", info)):
            raise RuntimeError(f"capture format did not match the request:\n{info}")
        stride = int(re.search(r"Bytes per Line\s*:\s*(\d+)", info)[1])
        size = int(re.search(r"Size Image\s*:\s*(\d+)", info)[1])
        cap = Grabber(dev, 6)
        cap.start()
        if args.frame_lines:
            # The sensor driver rewrites FLL at STREAMON. Apply the experiment
            # afterward or set it in sensor standby with the receiver open.
            prior[0x300a] = i2c(bus, 0x300a)
            if args.standby:
                mode = i2c(bus, 0x301a)
                i2c(bus, 0x301a, mode & ~4)
                try:
                    deadline = time.monotonic() + 0.3
                    while not i2c(bus, 0x303c) & 2:
                        if time.monotonic() >= deadline:
                            raise RuntimeError("sensor did not enter standby")
                    i2c(bus, 0x300a, args.frame_lines)
                finally:
                    i2c(bus, 0x301a, mode)
            else:
                i2c(bus, 0x300a, args.frame_lines)
            time.sleep(0.10)
            if i2c(bus, 0x300a) != args.frame_lines:
                raise RuntimeError("frame length did not latch")
        if args.exposure:
            prior[0x3012] = i2c(bus, 0x3012)
            i2c(bus, 0x3012, args.exposure)
            time.sleep(0.10)
            if i2c(bus, 0x3012) != args.exposure:
                raise RuntimeError("exposure did not latch")
        print(f"sensor fll={i2c(bus, 0x300a)} line={i2c(bus, 0x300c)} "
              f"cit={i2c(bus, 0x3012)} pedestal={i2c(bus, 0x301e)} "
              f"status={i2c(bus, 0x303c):#06x} serial={i2c(bus, 0x31ae):#06x}", flush=True)
        if args.settle or args.phase or args.rx_burst:
            old = [phy(addr) for addr in settle_regs]
            old_phase = phy(phase_reg)
            old_clock = phy(clock_reg)
            print("initial settle:", [hex(v) for v in old],
                  f"phase={old_phase:#04x} clock={old_clock:#04x}", flush=True)
            if any(val & 0x7f != 0x16 for val in old):
                raise RuntimeError("live PHY does not match the RV1126B 841 Mbps settle table")
            try:
                if args.rx_burst:
                    phy(clock_reg, old_clock & ~0x30)
                for code in args.settle or [0x16]:
                    for addr, val in zip(settle_regs, old):
                        phy(addr, (val & ~0x7f) | code)
                    for phase in args.phase or [(old_phase >> 4) & 7]:
                        phy(phase_reg, (old_phase & ~0x70) | (phase << 4))
                        print(f"eye={args.eye} settle={code:#04x} phase={phase}", end=" ", flush=True)
                        interval(cap, proc, args.seconds, stride, size,
                                 f"{args.output}-{code:02x}-{phase}.raw" if args.output else None)
            finally:
                for addr, val in zip(settle_regs, old):
                    phy(addr, val)
                phy(phase_reg, old_phase)
                if args.rx_burst:
                    phy(clock_reg, old_clock)
        else:
            print(f"eye={args.eye} regs={writes}", end=" ", flush=True)
            interval(cap, proc, args.seconds, stride, size, args.output)
    finally:
        if cap is not None:
            cap.close()
        for reg, val in reversed(list(prior.items())):
            i2c(bus, reg, val)
        if args.unpacked:
            if align_before != "2":
                align.write_text(align_before + "\n")
            compact.write_text(compact_before + "\n")
            subprocess.run(fmt[:4], check=True)
        pm.write_text(pm_before + "\n")


def interrupted(signum, _):
    raise SystemExit(128 + signum)


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, interrupted)
    number = lambda s: int(s, 0)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("eye", type=int, choices=(0, 1))
    parser.add_argument("--fourcc", choices=("BA10", "RG10"), default="BA10",
                        help="V4L2 Bayer format (BA10 for the corrected GRBG driver)")
    parser.add_argument("--seconds", type=float, default=2.2)
    parser.add_argument("--unpacked", action="store_true")
    parser.add_argument("--pattern", action="store_true")
    parser.add_argument("--output")
    parser.add_argument("--reg", action="append", default=[], type=lambda s: tuple(map(number, s.split("="))))
    parser.add_argument("--settle", action="append", default=[], type=number)
    parser.add_argument("--phase", action="append", default=[], type=int, choices=range(8))
    parser.add_argument("--rx-burst", action="store_true")
    parser.add_argument("--frame-lines", type=int)
    parser.add_argument("--standby", action="store_true", help="set frame length before enabling sensor output")
    parser.add_argument("--exposure", type=int, help="override coarse integration after STREAMON")
    args = parser.parse_args()
    if any(not 0 <= code <= 0x7f for code in args.settle):
        parser.error("settle code must be a seven-bit value")
    run(args)
