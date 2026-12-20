#!/usr/bin/env python3
"""AR0235 linear RAW30 through ISP35 single-frame readback."""
import argparse
import ctypes
import errno
import fcntl
import mmap
import os
import re
import select
import signal
import struct
import subprocess
import threading
import time
import zlib
from contextlib import ExitStack, contextmanager
from pathlib import Path

from _vgrab import (Grabber, VIDIOC_DQBUF, VIDIOC_QBUF, VIDIOC_QUERYBUF,
                    VIDIOC_REQBUFS, VIDIOC_STREAMOFF, VIDIOC_STREAMON)
from ar0235_isp_color import build_params, queue_params

WIDTH, HEIGHT, STRIDE = 1920, 1200, 2560
RAW_SIZE, NV12_SIZE = STRIDE * HEIGHT, WIDTH * HEIGHT * 3 // 2
ISP = "rkisp-isp-subdev"
LINK = f'"rkisp_rawrd2_s":0->"{ISP}":0'
OUTPUT, MMAP = 10, 1
TRIGGER, X1 = 0x401C56C0, 1 << 4
EYES = (
    ("/dev/media3", "/dev/video1", "/dev/video28", "/dev/video24", "/dev/video30", 0),
    ("/dev/media4", "/dev/video12", "/dev/video36", "/dev/video32", "/dev/video38", 2),
)
GAINS = ((1.55, 1.56), (1.55, 1.57))
EXPBUF = 0xC0405610
S_CTRL, CID_EXPOSURE, CID_GAIN, CID_VBLANK = 0xC008561C, 0x00980911, 0x009E0903, 0x009E0901
FPS_VTS = {15: 9740, 24: 6087, 30: 4870, 60: 2435}


def cmd(*args):
    return subprocess.check_output(args, text=True, timeout=4)


def format_node(node, option, fmt, stride, size):
    stride_arg = f",bytesperline={stride}" if fmt == "BA10" else ""
    desc = cmd("v4l2-ctl", "-d", node,
               f"--set-fmt-video{option}=width={WIDTH},height={HEIGHT},pixelformat={fmt}{stride_arg}",
               f"--get-fmt-video{option}")
    for pattern in (rf"'{fmt}'", rf"Width/Height\s*:\s*{WIDTH}/{HEIGHT}\b",
                    r"Number of planes\s*:\s*1\b", rf"Bytes per Line\s*:\s*{stride}\b",
                    rf"Size Image\s*:\s*{size}\b"):
        if not re.search(pattern, desc):
            raise RuntimeError(f"{node}: unexpected format:\n{desc}")


class RawOutput:
    def __init__(self, stack, path, first):
        self.fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
        stack.callback(os.close, self.fd)
        req = bytearray(struct.pack("<IIIII", 4, OUTPUT, MMAP, 0, 0))
        fcntl.ioctl(self.fd, VIDIOC_REQBUFS, req)
        count = struct.unpack_from("<I", req)[0]
        if not 3 <= count <= 4:
            raise RuntimeError(f"{path}: unexpected output queue size {count}")
        self.maps = []
        self.free = set(range(count))
        for i in range(count):
            buf, plane = self.buffer(i)
            fcntl.ioctl(self.fd, VIDIOC_QUERYBUF, buf)
            _, length, offset = struct.unpack_from("<III", plane)
            if length < RAW_SIZE:
                raise RuntimeError(f"{path}: short output mapping")
            self.maps.append(stack.enter_context(mmap.mmap(self.fd, length, offset=offset)))
        self.submit(first)
        fcntl.ioctl(self.fd, VIDIOC_STREAMON, struct.pack("<I", OUTPUT))
        stack.callback(fcntl.ioctl, self.fd, VIDIOC_STREAMOFF, struct.pack("<I", OUTPUT))

    @staticmethod
    def buffer(index):
        plane = ctypes.create_string_buffer(64)
        buf = bytearray(88)
        struct.pack_into("<II", buf, 0, index, OUTPUT)
        struct.pack_into("<IQI", buf, 60, MMAP, ctypes.addressof(plane), 1)
        return buf, plane

    def submit(self, pixels):
        if len(pixels) < RAW_SIZE or not self.free:
            raise RuntimeError("invalid RAW buffer size or readback queue stalled")
        index = self.free.pop()
        if isinstance(pixels, mmap.mmap):
            ctypes.memmove(ctypes.addressof(ctypes.c_char.from_buffer(self.maps[index])),
                           ctypes.addressof(ctypes.c_char.from_buffer(pixels)), RAW_SIZE)
        else:
            self.maps[index][:RAW_SIZE] = pixels
        buf, plane = self.buffer(index)
        struct.pack_into("<II", plane, 0, RAW_SIZE, len(self.maps[index]))
        fcntl.ioctl(self.fd, VIDIOC_QBUF, buf)

    def reap(self):
        while True:
            buf, plane = self.buffer(0)
            try:
                fcntl.ioctl(self.fd, VIDIOC_DQBUF, buf)
            except OSError as exc:
                if exc.errno == errno.EAGAIN:
                    return
                raise
            index = struct.unpack_from("<I", buf)[0]
            if index >= len(self.maps) or index in self.free:
                raise RuntimeError(f"unexpected RAW output buffer index {index}")
            self.free.add(index)


class LiveGrabber(Grabber):
    def export(self, stack):
        dma = []
        for i in range(len(self.maps)):
            exp = bytearray(64)
            struct.pack_into("<IIII", exp, 0, 9, i, 0, os.O_CLOEXEC)
            try:
                fcntl.ioctl(self.fd, EXPBUF, exp)
                fd = struct.unpack_from("<i", exp, 16)[0]
                stack.callback(os.close, fd)
            except OSError:
                fd = -1
            dma.append(fd)
        return dma

    @contextmanager
    def frame(self, timeout=1.5):
        if not select.select([self.fd], [], [], timeout)[0]:
            raise RuntimeError(f"{self.dev}: frame timed out")
        buf = self._mkbuf(0)
        fcntl.ioctl(self.fd, VIDIOC_DQBUF, buf)
        index = struct.unpack_from("<I", buf, 0)[0]
        try:
            timestamp = self._time(buf)
            length = struct.unpack_from("<I", self._plane, 0)[0]
            flags = struct.unpack_from("<I", buf, 12)[0]
            if flags & 0x40:
                raise RuntimeError(f"{self.dev}: V4L2 marked frame corrupt")
            yield timestamp, index, length, self.maps[index][0]
        finally:
            fcntl.ioctl(self.fd, VIDIOC_QBUF, self._mkbuf(index))


def sensor_subdev(eye):
    bus = (3, 6)[eye]
    root = Path(f"/sys/bus/i2c/devices/{bus}-0036")
    if "ar0235" not in (root / "name").read_text().lower():
        raise RuntimeError(f"CAM{eye}: AR0235 sensor not found")
    names = list((root / "video4linux").glob("v4l-subdev*"))
    if len(names) != 1:
        raise RuntimeError(f"CAM{eye}: expected one sensor subdevice")
    return f"/dev/{names[0].name}"


def capture(eye, stop, on_frame, shadow_gain=1.0, status=None, exposure=None,
            on_buffer=None, controls=None, applied=None):
    media, raw_capture, raw_input, nv12, params, vir = EYES[eye]
    mediactl = ("media-ctl", "-d", media)
    if any(cmd(*mediactl, "-e", entity).strip() != node for entity, node in (
        ("rkisp_rawrd2_s", raw_input), ("rkisp_mainpath", nv12), ("rkisp-input-params", params)
    )):
        raise RuntimeError(f"CAM{eye}: ISP device numbering does not match the AR0235 graph")
    topology = cmd(*mediactl, "-p")
    if not re.search(r'<- "rkisp_rawrd2_s":0 \[\]', topology):
        raise RuntimeError(f"CAM{eye}: ISP readback is already in use")
    subdev = cmd(*mediactl, "-e", ISP).strip()
    with ExitStack() as stack:
        cmd(*mediactl, "-l", LINK + "[1]")
        stack.callback(cmd, *mediactl, "-l", LINK + "[0]")
        for pad, busfmt in ((0, "SGRBG10_1X10"), (2, "YUYV8_2X8")):
            old = re.search(rf"\bpad{pad}: (?:Sink|Source)\s+\[fmt:(\S+/\d+x\d+).*?"
                            r"crop:\((\d+),(\d+)\)/(\d+x\d+)\]", topology, re.S)
            if old:
                fmt, x, y, size = old.groups()
                stack.callback(cmd, *mediactl, "-V", f'"{ISP}":{pad}[fmt:{fmt} crop:({x},{y})/{size}]')
            cmd(*mediactl, "-V", f'"{ISP}":{pad}[fmt:{busfmt}/{WIDTH}x{HEIGHT} crop:(0,0)/{WIDTH}x{HEIGHT}]')
        format_node(raw_capture, "", "BA10", STRIDE, RAW_SIZE)
        format_node(raw_input, "-out", "BA10", STRIDE, RAW_SIZE)
        format_node(nv12, "", "NV12", WIDTH, NV12_SIZE)
        crop = cmd("v4l2-ctl", "-d", nv12,
                   f"--set-selection=target=crop,top=0,left=0,width={WIDTH},height={HEIGHT}",
                   "--get-selection=target=crop")
        if f"Left 0, Top 0, Width {WIDTH}, Height {HEIGHT}," not in crop:
            raise RuntimeError(f"CAM{eye}: ISP mainpath did not accept full-frame crop")
        src = LiveGrabber(raw_capture, 4, kernel_timestamps=True)
        stack.callback(src.close)
        src.start()
        packed = controls() if controls else (exposure, None, 1.0, shadow_gain, 3670)
        lines, gain, digital, shadow = packed[:4]
        vblank = packed[4] if len(packed) > 4 else 3670
        if lines is not None:
            sensor = os.open(sensor_subdev(eye), os.O_RDWR | os.O_CLOEXEC)
            stack.callback(os.close, sensor)
            fcntl.ioctl(sensor, S_CTRL, bytearray(struct.pack("<Ii", CID_VBLANK, vblank)))
            fcntl.ioctl(sensor, S_CTRL, bytearray(struct.pack("<Ii", CID_EXPOSURE, lines)))
            if gain is not None:
                fcntl.ioctl(sensor, S_CTRL, bytearray(struct.pack("<Ii", CID_GAIN, gain)))
            # Discard queued frames captured before the programmed exposure.
            for _ in range(5):
                if src.grab(timeout=0.5) is None:
                    raise RuntimeError(f"CAM{eye}: sensor stopped during exposure settle")
        def metadata(digital, shadow):
            return build_params(*GAINS[eye], gamma=True, black=168,
                                digital_gain=digital, shadow_gain=shadow)
        replace_params = queue_params(stack, params, metadata(digital, shadow))
        with src.frame() as (src_time, _, length, pixels):
            if length != RAW_SIZE:
                raise RuntimeError(f"CAM{eye}: unexpected sensor frame size {length}")
            output = RawOutput(stack, raw_input, pixels)
        sink = LiveGrabber(nv12, 4)
        stack.callback(sink.close)
        sink.start()
        dma = sink.export(stack) if on_buffer else None
        sfd = os.open(subdev, os.O_RDWR | os.O_CLOEXEC)
        stack.callback(os.close, sfd)
        frame_id = 1
        while not stop.is_set():
            if controls:
                packed = controls()
                new_lines, new_gain, new_digital, new_shadow = packed[:4]
                new_vblank = packed[4] if len(packed) > 4 else vblank
                for cid, old, new in ((CID_VBLANK, vblank, new_vblank),
                                      (CID_EXPOSURE, lines, new_lines),
                                      (CID_GAIN, gain, new_gain)):
                    if new != old:
                        fcntl.ioctl(sensor, S_CTRL, bytearray(struct.pack("<Ii", cid, new)))
                lines, gain, vblank = new_lines, new_gain, new_vblank
                if (new_digital, new_shadow) != (digital, shadow):
                    if replace_params(metadata(new_digital, new_shadow), frame_id):
                        digital, shadow = new_digital, new_shadow
            timestamp = round(src_time * 1_000_000_000)
            fcntl.ioctl(sfd, TRIGGER, struct.pack("<QQIii", timestamp, timestamp, frame_id, 0, X1))
            with sink.frame() as (_, index, length, pixels):
                if length != NV12_SIZE:
                    raise RuntimeError(f"CAM{eye}: short ISP frame {frame_id}")
                output.reap()
                if applied:
                    applied(eye, (lines, gain, digital, shadow))
                if on_buffer:
                    on_buffer(eye, timestamp, pixels, dma[index], len(pixels))
                else:
                    on_frame(eye, timestamp, pixels[:length])
            if stop.is_set():
                break
            with src.frame() as (src_time, _, length, pixels):
                if length != RAW_SIZE:
                    raise RuntimeError(f"CAM{eye}: unexpected sensor frame size {length}")
                output.submit(pixels)
            frame_id = (frame_id + 1) & 0xFFFFFFFF
        if status is not None:
            status(eye, Path(f"/proc/rkisp-vir{vir}").read_text())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=5)
    parser.add_argument("--eye", type=int, choices=(0, 1))
    parser.add_argument("--shadow-gain", type=float, default=1.0)
    args = parser.parse_args()
    if not 0 < args.seconds <= 60:
        parser.error("--seconds must be in (0, 60]")
    stop = threading.Event()
    samples = [[], []]
    errors = []
    statuses = {}
    seen = [set(), set()]
    def frame(eye, timestamp, data):
        samples[eye].append(timestamp)
        seen[eye].add(zlib.crc32(data[::64]))
    def run(eye):
        try:
            capture(eye, stop, frame, args.shadow_gain, statuses.__setitem__)
        except Exception as exc:
            errors.append(f"CAM{eye}: {exc}")
            stop.set()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    eyes = (0, 1) if args.eye is None else (args.eye,)
    threads = [threading.Thread(target=run, args=(eye,)) for eye in eyes]
    for worker in threads:
        worker.start()
    stop.wait(args.seconds)
    stop.set()
    for worker in threads:
        worker.join()
    for eye in eyes:
        seq = samples[eye]
        span = (seq[-1] - seq[0]) / 1e9 if len(seq) > 1 else 0
        fps = (len(seq) - 1) / span if span > 0 else 0
        print(f"CAM{eye}: {len(seq)} unique input timestamps, {fps:.2f} fps, "
              f"{len(seen[eye])} distinct frame checksums")
        status = statuses.get(eye, "")
        for line in status.splitlines():
            if line.startswith(("Interrupt", "AWBGAIN", "GAMMA_OUT", "DEBAYER", "BLS")):
                print(line)
        if (len(seen[eye]) < 2 or not re.search(r"Interrupt\s+Cnt:[1-9]\d* ErrCnt:0\b", status)
                or not all(re.search(rf"^{key}\s+ON\b", status, re.M)
                           for key in ("AWBGAIN", "GAMMA_OUT", "DEBAYER", "BLS"))):
            errors.append(f"CAM{eye}: live capture verification failed")
    for error in errors:
        print(error, flush=True)
    return int(bool(errors))


if __name__ == "__main__":
    raise SystemExit(main())
