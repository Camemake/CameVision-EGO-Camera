#!/usr/bin/env python3
"""Continuous AR0235 trigger for the live viewer.

Both sensors leave free-run and expose on the shared GPIO6_C2/GPIO6_C3 pulse.
The pulse rate follows the page FPS selection.
"""
import fcntl
import mmap
import os
import struct
import subprocess
import threading
import time

BUSES = (3, 6)
RESET, GPIO_CTL, GPI, SLAVE = 0x301A, 0x30F8, 0x3026, 0x3CCA
MASK = 0xC


def i2c(bus, reg, value=None):
    addr = [hex(reg >> 8), hex(reg & 255)]
    cmd = ["i2ctransfer", "-f", "-y", str(bus)]
    if value is None:
        result = subprocess.check_output(cmd + ["w2@0x36", *addr, "r2"], text=True)
        return int.from_bytes(bytes(int(item, 16) for item in result.split()), "big")
    data = [hex(b) for b in int(value).to_bytes(2, "big")]
    subprocess.run(cmd + ["w4@0x36", *addr, *data], check=True)


class Trigger:
    def __init__(self):
        self.fps = 30.0
        self.pulses = 0
        self.armed = False
        self.sensor_on = False
        self.stop = threading.Event()
        self.thread = None
        self.saved = []
        self.handle = None
        self.bank = None
        self.mem = None

    def pulse_seq(self):
        return self.pulses

    def set_fps(self, fps):
        self.fps = float(fps)

    def rearm(self):
        if not self.armed:
            self.arm()
            return
        for bus in BUSES:
            i2c(bus, GPIO_CTL, i2c(bus, GPIO_CTL) & ~0x11)
            i2c(bus, GPI, i2c(bus, GPI) & ~0x0380)
            i2c(bus, RESET, i2c(bus, RESET) | 0x0900)
            i2c(bus, SLAVE, 1)
            i2c(bus, RESET, i2c(bus, RESET) | 4)
        self.sensor_on = True

    def _drive(self, bits):
        struct.pack_into("<I", self.bank, 4, (MASK << 16) | bits)

    def arm(self):
        if self.armed:
            return
        self.saved = []
        for bus in BUSES:
            state = {reg: i2c(bus, reg) for reg in (RESET, GPIO_CTL, GPI, SLAVE)}
            self.saved.append((bus, state))
            i2c(bus, GPIO_CTL, state[GPIO_CTL] & ~0x11)
            i2c(bus, GPI, state[GPI] & ~0x0380)
            i2c(bus, RESET, state[RESET] | 0x0900)
        req = bytearray(364)
        struct.pack_into("<II", req, 0, 18, 19)
        struct.pack_into("<I", req, 256, 2)
        req[324:335] = b"ar0235-live"
        struct.pack_into("<I", req, 356, 2)
        chip = os.open("/dev/gpiochip6", os.O_RDONLY)
        try:
            fcntl.ioctl(chip, 0xC16CB403, req)
        finally:
            os.close(chip)
        self.handle = struct.unpack_from("<i", req, 360)[0]
        self.mem = os.open("/dev/mem", os.O_RDWR | os.O_SYNC)
        self.bank = mmap.mmap(self.mem, 0x1000, offset=0x21A00000)
        self._drive(0)
        for bus in BUSES:
            i2c(bus, SLAVE, 1)
            i2c(bus, RESET, i2c(bus, RESET) | 4)
        self.sensor_on = True
        self.armed = True
        self.stop.clear()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while not self.stop.is_set():
            started = time.monotonic()
            self._drive(MASK)
            time.sleep(0.001)
            self._drive(0)
            self.pulses += 1
            period = 1.0 / max(1.0, self.fps)
            remain = period - (time.monotonic() - started)
            if remain > 0:
                self.stop.wait(remain)

    def close(self):
        self.stop.set()
        if self.thread is not None:
            self.thread.join(timeout=2)
        if self.bank is not None:
            self._drive(0)
            self.bank.close()
            self.bank = None
        if self.mem is not None:
            os.close(self.mem)
            self.mem = None
        if self.handle is not None:
            os.close(self.handle)
            self.handle = None
        for bus, state in self.saved:
            for reg in (SLAVE, GPIO_CTL, GPI, RESET):
                i2c(bus, reg, state[reg])
        self.saved = []
        self.armed = False
        self.sensor_on = False
