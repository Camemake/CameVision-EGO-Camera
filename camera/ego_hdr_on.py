#!/usr/bin/env python3
"""Enable SC233HGS Knee Point HDR on both Ego sensors. Does not touch rockit.

Must run after the sensors are streaming. Bad I2C reads are skipped — writing
torn exposure values at boot is what kills the image after reboot.
"""
import fcntl
import os
import time

I2C_SLAVE_FORCE = 0x0706
# Do not set 0x3282[3] (slave: pulse width = exposure) — fights 3A.
HDR_BIT = 0x02
HDR_SLAVE_PW = 0x08


def wr(bus: int, reg: int, val: int) -> None:
    fd = os.open("/dev/i2c-%d" % bus, os.O_RDWR)
    try:
        fcntl.ioctl(fd, I2C_SLAVE_FORCE, 0x30)
        os.write(fd, bytes([(reg >> 8) & 255, reg & 255, val & 255]))
    finally:
        os.close(fd)


def rd(bus: int, reg: int) -> int:
    fd = os.open("/dev/i2c-%d" % bus, os.O_RDWR)
    try:
        fcntl.ioctl(fd, I2C_SLAVE_FORCE, 0x30)
        os.write(fd, bytes([(reg >> 8) & 255, reg & 255]))
        return os.read(fd, 1)[0]
    finally:
        os.close(fd)


def u32(bus: int, regs: tuple[int, int, int, int]) -> int:
    v = 0
    for r in regs:
        v = (v << 8) | rd(bus, r)
    return v


def write_u32(bus: int, regs: tuple[int, int, int, int], val: int) -> None:
    for i, r in enumerate(regs):
        wr(bus, r, (val >> (8 * (3 - i))) & 255)


def sane_total(total: int) -> bool:
    return 256 <= total <= 0x20000


def enable(bus: int, name: str) -> None:
    total = 0
    hdr = 0xFF
    exp2 = 0
    for attempt in range(8):
        wr(bus, 0x3800, 0x00)
        time.sleep(0.02)
        hdr = rd(bus, 0x3282)
        total = u32(bus, (0x3E20, 0x3E00, 0x3E01, 0x3E02))
        exp2 = u32(bus, (0x3E38, 0x3E30, 0x3E31, 0x3E32))
        wr(bus, 0x3800, 0x10)
        wr(bus, 0x3800, 0x40)
        print("%s try%d 3282=0x%02x total=%d exp2=%d" % (name, attempt, hdr, total, exp2))
        if hdr != 0xFF and sane_total(total):
            break
        time.sleep(0.25)
    else:
        print("%s skip: I2C not ready (would corrupt exposure)" % name)
        return

    short = max(total // 8, 64)
    if short >= total:
        short = total // 2
    new_hdr = (hdr & ~HDR_SLAVE_PW) | HDR_BIT
    wr(bus, 0x3800, 0x00)
    wr(bus, 0x3282, new_hdr)
    write_u32(bus, (0x3E38, 0x3E30, 0x3E31, 0x3E32), short)
    wr(bus, 0x3800, 0x10)
    wr(bus, 0x3800, 0x40)
    time.sleep(0.05)
    wr(bus, 0x3800, 0x00)
    hdr = rd(bus, 0x3282)
    exp2 = u32(bus, (0x3E38, 0x3E30, 0x3E31, 0x3E32))
    total = u32(bus, (0x3E20, 0x3E00, 0x3E01, 0x3E02))
    wr(bus, 0x3800, 0x10)
    wr(bus, 0x3800, 0x40)
    print("%s after  3282=0x%02x total=%d exp2=%d" % (name, hdr, total, exp2))


enable(3, "cam0")
enable(6, "cam1")
