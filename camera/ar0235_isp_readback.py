#!/usr/bin/env python3
"""Send a real AR0235 compact RAW10 frame through the Rockchip hardware ISP."""
import argparse
import ctypes
import fcntl
import mmap
import os
import re
import signal
import struct
import subprocess
import time
from contextlib import ExitStack
from pathlib import Path

from ar0235_raw_check import interrupted
from ar0235_isp_color import build_params, queue_params
from _vgrab import (Grabber, VIDIOC_QBUF, VIDIOC_QUERYBUF, VIDIOC_REQBUFS,
                    VIDIOC_STREAMOFF, VIDIOC_STREAMON)

W, H, RAW_STRIDE = 1920, 1200, 2560
RAW_SIZE = RAW_STRIDE * H
OUTPUT, MMAP = 10, 1
# rk-isp2-config.h: RKISP_CMD_TRIGGER_READ_BACK, T_START_X1
TRIGGER, X1 = 0x401C56C0, 1 << 4
ISP = "rkisp-isp-subdev"
LINK = f'"rkisp_rawrd2_s":0->"{ISP}":0'


def command(*args):
    return subprocess.check_output(args, text=True)


def layout(info, fourcc, stride, size):
    if (f"'{fourcc}'" not in info
            or not re.search(r"Width/Height\s*:\s*1920/1200\b", info)
            or not re.search(r"Number of planes\s*:\s*1\b", info)
            or not re.search(rf"Bytes per Line\s*:\s*{stride}\b", info)
            or not re.search(rf"Size Image\s*:\s*{size}\b", info)):
        raise RuntimeError(f"unexpected {fourcc} layout:\n{info}")


def queue_raw(stack, path, raw):
    fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
    stack.callback(os.close, fd)
    req = bytearray(struct.pack("<IIIII", 4, OUTPUT, MMAP, 0, 0))
    fcntl.ioctl(fd, VIDIOC_REQBUFS, req)
    count = struct.unpack_from("<I", req)[0]
    if not 3 <= count <= 4:
        raise RuntimeError(f"unexpected input buffer count: {count}")
    for index in range(count):
        plane = ctypes.create_string_buffer(64)
        buf = bytearray(88)
        struct.pack_into("<II", buf, 0, index, OUTPUT)
        struct.pack_into("<IQI", buf, 60, MMAP, ctypes.addressof(plane), 1)
        fcntl.ioctl(fd, VIDIOC_QUERYBUF, buf)
        _, length, offset = struct.unpack_from("<III", plane)
        if length < len(raw):
            raise RuntimeError(f"input buffer only {length} bytes")
        mapped = stack.enter_context(mmap.mmap(fd, length, offset=offset))
        mapped[:len(raw)] = raw
        struct.pack_into("<I", plane, 0, len(raw))
        fcntl.ioctl(fd, VIDIOC_QBUF, buf)
    fcntl.ioctl(fd, VIDIOC_STREAMON, struct.pack("<I", OUTPUT))
    stack.callback(fcntl.ioctl, fd, VIDIOC_STREAMOFF, struct.pack("<I", OUTPUT))


def readback(eye, raw, output, white_balance=None, gamma=False, black=None, shadow_gain=1.0):
    media = f"/dev/media{3+eye}"
    src, dst = f"/dev/video{28+8*eye}", f"/dev/video{24+8*eye}"
    ctl = ("media-ctl", "-d", media)
    subdev = command(*ctl, "-e", ISP).strip()
    if command(*ctl, "-e", "rkisp_rawrd2_s").strip() != src:
        raise RuntimeError(f"{media}: unexpected linear RAW input")
    if command(*ctl, "-e", "rkisp_mainpath").strip() != dst:
        raise RuntimeError(f"{media}: unexpected ISP mainpath")
    topology = command(*ctl, "-p")
    if not re.search(r'<- "rkisp_rawrd2_s":0 \[\]', topology):
        raise RuntimeError("expected an inactive rawrd2 link before the test")
    with ExitStack() as stack:
        command(*ctl, "-l", LINK + "[1]")
        stack.callback(command, *ctl, "-l", LINK + "[0]")
        for pad in (0, 2):
            old = re.search(
                rf"\bpad{pad}: (?:Sink|Source)\s+\[fmt:(\S+/\d+x\d+).*?"
                r"crop:\((\d+),(\d+)\)/(\d+x\d+)\]", topology, re.S)
            if old:
                fmt, x, y, size = old.groups()
                stack.callback(command, *ctl, "-V", f'"{ISP}":{pad}[fmt:{fmt} crop:({x},{y})/{size}]')
        command(*ctl, "-V", f'"{ISP}":0[fmt:SGRBG10_1X10/{W}x{H} crop:(0,0)/{W}x{H}]')
        command(*ctl, "-V", f'"{ISP}":2[fmt:YUYV8_2X8/{W}x{H} crop:(0,0)/{W}x{H}]')
        raw_info = command("v4l2-ctl", "-d", src,
                           f"--set-fmt-video-out=width={W},height={H},pixelformat=BA10,bytesperline={RAW_STRIDE}",
                           "--get-fmt-video-out")
        layout(raw_info, "BA10", RAW_STRIDE, RAW_SIZE)
        cap_info = command("v4l2-ctl", "-d", dst,
                           f"--set-fmt-video=width={W},height={H},pixelformat=NV12",
                           "--get-fmt-video")
        out_size = W * H * 3 // 2
        layout(cap_info, "NV12", W, out_size)
        main_crop = command("v4l2-ctl", "-d", dst,
                            f"--set-selection=target=crop,top=0,left=0,width={W},height={H}",
                            "--get-selection=target=crop")
        if f"Left 0, Top 0, Width {W}, Height {H}," not in main_crop:
            raise RuntimeError(f"mainpath crop is not the full sensor frame: {main_crop}")
        print(raw_info + cap_info + main_crop, flush=True)
        if white_balance is not None:
            params_node = command(*ctl, "-e", "rkisp-input-params").strip()
            params = build_params(*white_balance, gamma=gamma, black=black, shadow_gain=shadow_gain)
            queue_params(stack, params_node, params)
        queue_raw(stack, src, raw)
        cap = Grabber(dst, 4)
        stack.callback(cap.close)
        cap.start()
        sfd = os.open(subdev, os.O_RDWR)
        stack.callback(os.close, sfd)
        for shot in range(1, 4):
            ts = time.monotonic_ns()
            fcntl.ioctl(sfd, TRIGGER, struct.pack("<QQIii", ts, ts, shot, 0, X1))
            result = cap.grab_data(timeout=1.5)
            if result is None:
                raise RuntimeError(f"CAM{eye}: no ISP frame after readback trigger {shot}")
            _, seq, length, data = result
            if length != out_size or len(data) != out_size:
                raise RuntimeError(f"CAM{eye}: ISP output has {length} bytes, expected {out_size}")
            print(f"CAM{eye}: hardware ISP frame {shot}, seq={seq}, bytes={length}")
        status = Path(f"/proc/rkisp-vir{2*eye}").read_text()
        print(status)
        if "Isp offline mode:frame1" not in status or not re.search(
                r"Interrupt\s+Cnt:[1-9]\d* ErrCnt:0\b", status):
            raise RuntimeError(f"CAM{eye}: ISP readback counters did not pass")
        for module, enabled in (("AWBGAIN", white_balance is not None),
                                ("GAMMA_OUT", gamma), ("BLS", black is not None)):
            if enabled and not re.search(rf"^{module}\s+ON\b", status, re.M):
                raise RuntimeError(f"CAM{eye}: requested ISP module {module} is not active")
        output.write_bytes(data)
        print(f"saved={output}")


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, interrupted)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("eye", type=int, choices=(0, 1))
    parser.add_argument("raw", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--wb", nargs=2, type=float, metavar=("RED", "BLUE"))
    parser.add_argument("--gamma-srgb", action="store_true")
    parser.add_argument("--shadow-gain", type=float, default=1.0,
                        help="lift shadows and midtones in the hardware sRGB curve (1–4×)")
    parser.add_argument("--black", type=int, help="fixed ISP black-level subtraction")
    args = parser.parse_args()
    raw = args.raw.read_bytes()
    if len(raw) != RAW_SIZE:
        parser.error(f"expected exactly {RAW_SIZE} bytes of compact GRBG10")
    if (args.gamma_srgb or args.black is not None) and args.wb is None:
        parser.error("--gamma-srgb and --black require --wb")
    if not 1 <= args.shadow_gain <= 4 or (args.shadow_gain != 1 and not args.gamma_srgb):
        parser.error("--shadow-gain must be 1–4× and requires --gamma-srgb")
    readback(args.eye, raw, args.output, args.wb, args.gamma_srgb, args.black, args.shadow_gain)
