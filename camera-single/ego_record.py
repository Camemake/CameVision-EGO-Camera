#!/usr/bin/env python3
"""CameVision Ego session recorder — streams to the Windows host.

Does not write sessions on the camera. USB stays ADB. Host listens on
127.0.0.1:8091, or pulls through `adb forward tcp:8092 tcp:8091`.

Live stereo keeps rkaiq 3A. Webpage Record and the phone both encode HEVC
1920×1200 at 30 fps, both eyes. The webpage take is saved on the PC.
"""
from __future__ import annotations

import errno
import fcntl
import hashlib
import json
import os
import queue
import socket
import struct
import subprocess
import threading
import time
import ctypes
from ctypes import CDLL, POINTER, byref, c_int, c_ubyte
from pathlib import Path

HOST = ("127.0.0.1", 8091)
ENC = "/oem/usr/bin/mpi_enc_test"
HEVC = "16777220"
H264 = "7"
SRC_W, SRC_H = 1920, 1200
W, H = 1920, 1200
CROP_X = 0
SRC_FRAME = SRC_W * SRC_H * 3 // 2
FRAME = W * H * 3 // 2
# Both eyes, one trigger, full frame. The live page arms the same rate.
TRIG_FPS = 30.0
FPS = 30
GOP = 30
BPS = 8_000_000
HOST_W, HOST_H, HOST_FPS, HOST_TRIG, HOST_GOP, HOST_BPS = W, H, FPS, TRIG_FPS, GOP, BPS
# video24/video32 enumerate a maximum of 30 fps.
LOCAL_W, LOCAL_H, LOCAL_FPS = 1920, 1200, 30
KMPP = "/userdata/kmpp-rt52.ko"
ENC_INI = "/tmp/ego_enc.ini"
# Full-range BT.709 — RKAIQ HD output. BT.601 made playback look extra yellow.
ENC_INI_TEXT = (
    "[prep]\n"
    "range = 2\n"
    "colorprim = 1\n"
    "colortrc = 1\n"
    "colorspace = 1\n"
)
F_SETPIPE_SZ = 1031

T_MANIFEST = 1
T_SYNC = 2
T_VLEFT = 3
T_VRIGHT = 4
T_TSLEFT = 5
T_TSRIGHT = 6
T_IMUL = 7
T_IMUR = 8
T_COMPLETE = 9
T_LOG = 10
T_SID = 11

IMUS = (
    ("imu_left", Path("/sys/bus/iio/devices/iio:device2"), Path("/sys/bus/iio/devices/iio:device1"), 0),
    ("imu_right", Path("/sys/bus/iio/devices/iio:device4"), Path("/sys/bus/iio/devices/iio:device3"), 1),
)

CAM_DEV = {"left": "/dev/video24", "right": "/dev/video32"}
CAM_KEY = {"left": "cam0", "right": "cam1"}


def _read_text(path: Path, default: str = "") -> str:
    try:
        return path.read_text(encoding="utf-8", errors="replace").strip()
    except Exception:
        return default


def device_serial() -> str:
    for p in (
        "/sys/class/android_usb/android0/iSerial",
        "/proc/device-tree/serial-number",
    ):
        s = _read_text(Path(p)).replace("\x00", "").strip()
        if s:
            return s.replace(" ", "_")
    return "ego"


def boot_count() -> int:
    p = Path("/userdata/boot_count")
    try:
        return int(_read_text(p, "0") or "0")
    except ValueError:
        return 0


def next_session_index() -> int:
    p = Path("/userdata/session_index")
    try:
        n = int(_read_text(p, "0") or "0") + 1
    except ValueError:
        n = 1
    p.write_text(str(n), encoding="ascii")
    return n


def _cams_free() -> bool:
    for pid in os.listdir("/proc"):
        if not pid.isdigit():
            continue
        try:
            cmd = Path("/proc/%s/cmdline" % pid).read_bytes()
        except OSError:
            continue
        if b"v4l2-ctl" in cmd:
            return False
    return True


def ensure_kmpp() -> str:
    if os.path.exists("/dev/mpp_service") or os.path.exists("/dev/vcodec"):
        return "ok"
    if os.path.isfile(KMPP):
        subprocess.call(["insmod", KMPP], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    if os.path.exists("/dev/mpp_service") or os.path.exists("/dev/vcodec"):
        return "loaded"
    return "missing"


def pack(kind: int, payload: bytes) -> bytes:
    return b"EGOR" + struct.pack(">BBHI", 1, kind, 0, len(payload)) + payload


def restore_host_geom() -> None:
    global W, H, CROP_X, FRAME, FPS, TRIG_FPS, GOP, BPS
    W, H = HOST_W, HOST_H
    CROP_X = (SRC_W - W) // 2
    FRAME = W * H * 3 // 2
    FPS = HOST_FPS
    TRIG_FPS = HOST_TRIG
    GOP = HOST_GOP
    BPS = HOST_BPS


_DIRTY_KEYS = (
    "dirty_writeback_centisecs",
    "dirty_expire_centisecs",
    "dirty_background_ratio",
    "dirty_ratio",
)


def _hold_writeback() -> dict:
    """Keep the card's writeback from starting in the middle of a take.
    The flusher wakes every 5s and stalls the cameras."""
    saved = {}
    for key in _DIRTY_KEYS:
        path = "/proc/sys/vm/" + key
        try:
            saved[key] = open(path, encoding="ascii").read().strip()
        except OSError:
            continue
    want = {
        "dirty_writeback_centisecs": "360000",
        "dirty_expire_centisecs": "360000",
        "dirty_background_ratio": "80",
        "dirty_ratio": "90",
    }
    for key, val in want.items():
        try:
            with open("/proc/sys/vm/" + key, "w", encoding="ascii") as fh:
                fh.write(val)
        except OSError:
            pass
    return saved


def _release_writeback(saved: dict) -> None:
    for key, val in (saved or {}).items():
        try:
            with open("/proc/sys/vm/" + key, "w", encoding="ascii") as fh:
                fh.write(str(val))
        except OSError:
            pass


def _fsync_path(path: str) -> None:
    try:
        fd = os.open(path, os.O_RDONLY)
    except OSError:
        return
    try:
        os.fsync(fd)
    except OSError:
        pass
    finally:
        os.close(fd)


def _durable_sync(root: Path) -> None:
    """Flush the session through to the card. The button stays on until this returns."""
    root = Path(root)
    if not root.exists():
        return
    for dirpath, _dirs, filenames in os.walk(root):
        for name in filenames:
            _fsync_path(os.path.join(dirpath, name))
        _fsync_path(dirpath)
    parent = root
    for _ in range(6):
        parent = parent.parent
        if str(parent) in ("/", ""):
            break
        _fsync_path(str(parent))
    try:
        os.sync()
    except OSError:
        pass


def _sync_rate(sync, fps: float, wide: bool = False) -> None:
    if sync is None or not hasattr(sync, "set_fps"):
        return
    sync.set_fps(float(fps))


_NV12 = None
_NV12_LOOP = None
_NV12_LOOP_TS = None
_NV12_PASS = None
_NV12_PAIR = None


def _load_nv12() -> None:
    global _NV12, _NV12_LOOP
    path = "/userdata/libego_stereo.so"
    if not os.path.exists(path):
        return
    try:
        lib = CDLL(path)
        fn = lib.ego_nv12_rot180_crop
        fn.argtypes = [POINTER(c_ubyte), c_int, c_int, POINTER(c_ubyte), c_int]
        fn.restype = None
        _NV12 = fn
        loop = lib.ego_nv12_prep_loop
        loop.argtypes = [c_int, c_int, c_int, c_int, c_int, POINTER(c_int), POINTER(c_int)]
        loop.restype = c_int
        _NV12_LOOP = loop
        try:
            ts = lib.ego_nv12_prep_loop_ts
            ts.argtypes = [c_int, c_int, c_int, c_int, c_int, POINTER(c_int), POINTER(c_int), c_int]
            ts.restype = c_int
            global _NV12_LOOP_TS
            _NV12_LOOP_TS = ts
        except Exception:
            pass
        try:
            ps = lib.ego_nv12_pass_loop
            ps.argtypes = [c_int, c_int, c_int, POINTER(c_int), POINTER(c_int), c_int]
            ps.restype = c_int
            global _NV12_PASS
            _NV12_PASS = ps
        except Exception:
            pass
        try:
            pair = lib.ego_nv12_pass_pair
            pair.argtypes = [
                c_int, c_int, c_int, c_int, c_int,
                POINTER(c_int), POINTER(c_int), POINTER(c_int), c_int, c_int,
            ]
            pair.restype = c_int
            global _NV12_PAIR
            _NV12_PAIR = pair
        except Exception:
            pass
    except Exception as exc:
        _NV12_LOOP = None
        print("nv12 loop off:", exc, flush=True)


def _u8(buf, n: int):
    if isinstance(buf, memoryview):
        buf = buf.obj
    return (c_ubyte * n).from_buffer(buf)


REC_ROT = 180
REC_IMU = 480
REC_HDR = False


def picture_state() -> dict:
    state = {"light": "auto"}
    try:
        text = open("/userdata/ego-light.conf", encoding="utf-8").read()
    except OSError:
        return state
    for line in text.splitlines():
        if "=" not in line:
            continue
        key, val = line.split("=", 1)
        key, val = key.strip(), val.strip()
        if key == "light" and val in ("auto", "50", "60"):
            state["light"] = val
        elif key == "lines":
            state["exposure_ms"] = round(float(val) * 2250.0 / 216000000.0 * 1000.0, 2)
        elif key in ("gain", "again", "dgain"):
            state[key] = round(float(val), 2)
        elif key == "iso":
            state["iso"] = int(float(val))
    return state


def apply_viewer() -> None:
    global W, H, CROP_X, FRAME, REC_ROT, REC_IMU, REC_HDR
    cfg = {}
    try:
        cfg = json.load(open("/userdata/camevision/viewer.json", encoding="utf-8"))
    except (OSError, ValueError):
        cfg = {}
    table = {"1920x1200": (1920, 1200), "1280x800": (1280, 800), "960x600": (960, 600)}
    w, h = table.get(str(cfg.get("res") or "1920x1200"), (1920, 1200))
    rot = cfg.get("rotate")
    try:
        rot = int(rot)
    except (TypeError, ValueError):
        rot = 180
    if rot == 360:
        rot = 0
    if rot not in (0, 90, 180, 270):
        rot = 180
    if rot in (90, 270):
        w, h = h, w
    W, H = w, h
    CROP_X = 0
    FRAME = W * H * 3 // 2
    REC_ROT = rot
    imu = int(cfg.get("imu_hz") or 480)
    REC_IMU = imu if imu in (120, 240, 480) else 480
    REC_HDR = bool(cfg.get("hdr"))
    if bool(cfg.get("swap")):
        CAM_DEV["left"], CAM_DEV["right"] = "/dev/video32", "/dev/video24"
        CAM_KEY["left"], CAM_KEY["right"] = "cam1", "cam0"
    else:
        CAM_DEV["left"], CAM_DEV["right"] = "/dev/video24", "/dev/video32"
        CAM_KEY["left"], CAM_KEY["right"] = "cam0", "cam1"


def prep_nv12(src, dst: bytearray) -> None:
    if REC_ROT == 180 and W == SRC_W and H == SRC_H and _NV12 is not None:
        _NV12(_u8(src, SRC_FRAME), SRC_W, SRC_H, _u8(dst, FRAME), W)
        return
    import numpy as np

    y = np.frombuffer(src, dtype=np.uint8, count=SRC_W * SRC_H).reshape(SRC_H, SRC_W)
    uv = np.frombuffer(src, dtype=np.uint8, offset=SRC_W * SRC_H, count=SRC_W * (SRC_H // 2)).reshape(SRC_H // 2, SRC_W)
    pairs = uv.reshape(SRC_H // 2, SRC_W // 2, 2)
    turns = {0: 0, 90: -1, 180: 2, 270: 1}
    k = turns.get(int(REC_ROT), 2)
    if k:
        y = np.rot90(y, k)
        pairs = np.rot90(pairs, k)
    tw, th = W, H
    if y.shape[1] != tw or y.shape[0] != th:
        import cv2
        y = cv2.resize(y, (tw, th), interpolation=cv2.INTER_AREA)
        pairs = cv2.resize(pairs, (tw // 2, th // 2), interpolation=cv2.INTER_AREA)
    uv_out = np.ascontiguousarray(pairs).reshape(th // 2, tw)
    yo = np.frombuffer(dst, dtype=np.uint8, count=tw * th).reshape(th, tw)
    uvo = np.frombuffer(dst, dtype=np.uint8, offset=tw * th, count=tw * (th // 2)).reshape(th // 2, tw)
    yo[:, :] = y
    uvo[:, :] = uv_out


_load_nv12()


class HwJpeg:
    """Hardware JPEG for the computer recording. Both eyes already keep 60 fps this way."""

    def __init__(self, side: str, w: int, h: int, q: int = 55, rotation: int = 0) -> None:
        self.side = side
        self.w = int(w)
        self.h = int(h)
        self.q = int(q)
        self.rotation = int(rotation)
        self.n = self.w * self.h * 3 // 2
        self.frames = 0
        self.bytes_out = 0
        self.cframes = c_int(0)
        self.cstop = c_int(0)
        self.infd = -1
        self._q: queue.Queue = queue.Queue()
        self._open = False

    def start(self) -> None:
        lib = ctypes.CDLL("/oem/usr/lib/librockchip_mpp.so", mode=ctypes.RTLD_GLOBAL)
        lib.mpp_create.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.POINTER(ctypes.c_void_p)]
        lib.mpp_create.restype = ctypes.c_int
        lib.mpp_init.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int]
        lib.mpp_init.restype = ctypes.c_int
        lib.mpp_enc_cfg_init.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
        lib.mpp_enc_cfg_init.restype = ctypes.c_int
        lib.mpp_enc_cfg_set_s32.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
        lib.mpp_buffer_group_get.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_int, ctypes.c_int, ctypes.c_char_p, ctypes.c_char_p]
        lib.mpp_buffer_group_get.restype = ctypes.c_int
        lib.mpp_buffer_get_with_tag.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_void_p), ctypes.c_size_t, ctypes.c_char_p, ctypes.c_char_p]
        lib.mpp_buffer_get_with_tag.restype = ctypes.c_int
        lib.mpp_buffer_get_ptr_with_caller.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
        lib.mpp_buffer_get_ptr_with_caller.restype = ctypes.c_void_p
        lib.mpp_frame_init.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
        lib.mpp_frame_init.restype = ctypes.c_int
        lib.mpp_frame_set_width.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
        lib.mpp_frame_set_height.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
        lib.mpp_frame_set_hor_stride.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
        lib.mpp_frame_set_ver_stride.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
        lib.mpp_frame_set_fmt.argtypes = [ctypes.c_void_p, ctypes.c_int]
        lib.mpp_frame_set_buffer.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
        lib.mpp_packet_init.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_void_p, ctypes.c_size_t]
        lib.mpp_packet_init.restype = ctypes.c_int
        lib.mpp_packet_set_length.argtypes = [ctypes.c_void_p, ctypes.c_size_t]
        lib.mpp_packet_get_pos.argtypes = [ctypes.c_void_p]
        lib.mpp_packet_get_pos.restype = ctypes.c_void_p
        lib.mpp_packet_get_length.argtypes = [ctypes.c_void_p]
        lib.mpp_packet_get_length.restype = ctypes.c_size_t
        ctx = ctypes.c_void_p()
        mpi = ctypes.c_void_p()
        if lib.mpp_create(ctypes.byref(ctx), ctypes.byref(mpi)) != 0 or not mpi.value:
            raise OSError("mpp_create")
        if lib.mpp_init(ctx, 1, 8) != 0:
            raise OSError("mpp_init jpeg")
        control = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p)(
            ctypes.cast(mpi.value + (8 + 13 * 8), ctypes.POINTER(ctypes.c_void_p))[0]
        )
        cfg = ctypes.c_void_p()
        if lib.mpp_enc_cfg_init(ctypes.byref(cfg)) != 0:
            raise OSError("mpp cfg")
        control(ctx, 0x00320002, cfg)
        keys = [
            ("prep:width", self.w),
            ("prep:height", self.h),
            ("prep:hor_stride", self.w),
            ("prep:ver_stride", self.h),
            ("prep:format", 0),
            ("codec:type", 8),
            ("jpeg:q_factor", self.q),
            ("jpeg:qf_min", 10),
            ("jpeg:qf_max", 95),
            ("rc:mode", 2),
        ]
        if self.rotation:
            keys.append(("prep:rotation", self.rotation))
        for name, val in keys:
            lib.mpp_enc_cfg_set_s32(cfg, name.encode(), int(val))
        if control(ctx, 0x00320001, cfg) != 0:
            raise OSError("mpp cfg set")
        grp = ctypes.c_void_p()
        buf = ctypes.c_void_p()
        if lib.mpp_buffer_group_get(ctypes.byref(grp), 4, 0, b"ego", self.side.encode()) != 0:
            raise OSError("mpp group")
        if lib.mpp_buffer_get_with_tag(grp, ctypes.byref(buf), self.n, b"ego", self.side.encode()) != 0:
            raise OSError("mpp buffer")
        ptr = lib.mpp_buffer_get_ptr_with_caller(buf, self.side.encode())
        if not ptr:
            raise OSError("mpp ptr")
        frame = ctypes.c_void_p()
        if lib.mpp_frame_init(ctypes.byref(frame)) != 0:
            raise OSError("mpp frame")
        lib.mpp_frame_set_width(frame, self.w)
        lib.mpp_frame_set_height(frame, self.h)
        lib.mpp_frame_set_hor_stride(frame, self.w)
        lib.mpp_frame_set_ver_stride(frame, self.h)
        lib.mpp_frame_set_fmt(frame, 0)
        lib.mpp_frame_set_buffer(frame, buf)
        hold = bytearray(max(self.n // 3, 262144))
        hold_p = (ctypes.c_uint8 * len(hold)).from_buffer(hold)
        packet = ctypes.c_void_p()
        if lib.mpp_packet_init(ctypes.byref(packet), ctypes.cast(hold_p, ctypes.c_void_p), len(hold)) != 0:
            raise OSError("mpp packet")
        self.lib = lib
        self.ctx = ctx
        self.ptr = ptr
        self.frame = frame
        self.own_buf = buf
        self.packet = packet
        self.base_packet = packet.value
        self.hold = hold
        self.hold_p = hold_p
        self.put = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p)(
            ctypes.cast(mpi.value + (8 + 4 * 8), ctypes.POINTER(ctypes.c_void_p))[0]
        )
        self.get = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p, ctypes.POINTER(ctypes.c_void_p))(
            ctypes.cast(mpi.value + (8 + 5 * 8), ctypes.POINTER(ctypes.c_void_p))[0]
        )
        lib.mpp_packet_deinit.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
        lib.mpp_packet_deinit.restype = ctypes.c_int
        self._info_cls = type(
            "MppBufInfo",
            (ctypes.Structure,),
            {"_fields_": [
                ("type", ctypes.c_int),
                ("size", ctypes.c_size_t),
                ("ptr", ctypes.c_void_p),
                ("hnd", ctypes.c_void_p),
                ("fd", ctypes.c_int),
                ("index", ctypes.c_int),
            ]},
        )
        self.buf_import = lib.mpp_buffer_import_with_tag
        self.buf_import.argtypes = [
            ctypes.c_void_p, ctypes.POINTER(self._info_cls), ctypes.POINTER(ctypes.c_void_p),
            ctypes.c_char_p, ctypes.c_char_p,
        ]
        self.buf_import.restype = ctypes.c_int
        self.buf_put = lib.mpp_buffer_put_with_caller
        self.buf_put.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
        self.buf_put.restype = ctypes.c_int
        self._pkt_ref = ctypes.byref(self.packet)
        self._open = True

    def _take_packet(self) -> bytes:
        pos = self.lib.mpp_packet_get_pos(self.packet)
        length = int(self.lib.mpp_packet_get_length(self.packet))
        if not pos or length < 4 or length > len(self.hold):
            jpg = b""
        else:
            jpg = ctypes.string_at(pos, length)
        if self.packet.value != self.base_packet:
            # MPP's encode_get_packet overwrites the pointer with a packet of its own. Free that one
            # and point back at our packet (its buffer is self.hold). Making a new one each time
            # leaked the old one: ~450 B per encode, ~95 MB/h at 2 x 30 fps (2026-11-29 soak).
            self.lib.mpp_packet_deinit(ctypes.byref(self.packet))
            self.packet.value = self.base_packet
        return jpg

    def encode(self, nv12: bytearray) -> bytes:
        n = self.n
        if not self._open or nv12 is None or len(nv12) < n:
            return b""
        holder = (ctypes.c_uint8 * n).from_buffer(nv12)
        ctypes.memmove(self.ptr, ctypes.addressof(holder), n)
        self.lib.mpp_frame_set_buffer(self.frame, self.own_buf)
        self.lib.mpp_packet_set_length(self.packet, 0)
        if self.put(self.ctx, self.frame) != 0 or self.get(self.ctx, self._pkt_ref) != 0:
            return b""
        return self._take_packet()

    def encode_fd(self, fd: int, size: int) -> bytes:
        """Encode the camera DMA buffer. The hardware reads it, so the grab thread does not copy the frame."""
        if not self._open or fd < 0 or size < self.n:
            return b""
        info = self._info_cls()
        info.type = 2
        info.size = int(size)
        info.fd = int(fd)
        imported = ctypes.c_void_p()
        rc = self.buf_import(None, ctypes.byref(info), ctypes.byref(imported), b"ego", self.side.encode())
        if rc != 0 or not imported.value:
            return b""
        try:
            self.lib.mpp_frame_set_buffer(self.frame, imported)
            self.lib.mpp_packet_set_length(self.packet, 0)
            if self.put(self.ctx, self.frame) != 0 or self.get(self.ctx, self._pkt_ref) != 0:
                return b""
            return self._take_packet()
        finally:
            self.lib.mpp_frame_set_buffer(self.frame, self.own_buf)
            self.buf_put(imported, self.side.encode())

    def pull(self) -> bytes:
        try:
            blob = self._q.get_nowait()
        except queue.Empty:
            return b""
        if blob:
            self.bytes_out += len(blob)
        return blob

    def close(self) -> None:
        self._open = False
        self.cstop.value = 1

    def finish(self) -> None:
        self.close()


class MppEnc:
    def __init__(self, side: str, codec: str) -> None:
        self.side = side
        self.codec = codec
        self.typ = HEVC if codec == "hevc" else H264
        self.proc: subprocess.Popen | None = None
        self.infd = -1
        self.out = None
        self.inf = "/tmp/ego_%s.nv12" % side
        self.outf = "/tmp/ego_%s.bit" % side
        self.frames = 0
        self.err = ""
        self.bytes_out = 0
        self._buf = bytearray(FRAME)
        self._scratch = bytearray(FRAME)
        self._have = threading.Event()
        self._wstop = threading.Event()
        self._wthr: threading.Thread | None = None
        self._pthr: threading.Thread | None = None
        self._outh = -1
        self._free: queue.Queue = queue.Queue()
        self._work: queue.Queue = queue.Queue(maxsize=6)
        self.cstop = c_int(0)
        self.cframes = c_int(0)
        self.rawf = ""
        self._use_writer = True
        for _ in range(8):
            self._free.put(bytearray(SRC_FRAME))

    def start(self) -> None:
        for p in (self.inf, self.outf):
            try:
                os.remove(p)
            except OSError:
                pass
        os.mkfifo(self.inf)
        os.mkfifo(self.outf)
        hold = os.open(self.outf, os.O_RDWR)
        try:
            fcntl.fcntl(hold, F_SETPIPE_SZ, 8 * 1024 * 1024)
        except OSError:
            pass
        self._outh = hold
        try:
            Path(ENC_INI).write_text(ENC_INI_TEXT, encoding="ascii")
        except OSError:
            pass
        env = os.environ.copy()
        env["PATH"] = "/oem/usr/bin:" + env.get("PATH", "")
        env["LD_LIBRARY_PATH"] = "/oem/usr/lib:/oem/lib:" + env.get("LD_LIBRARY_PATH", "")
        base = [
            ENC, "-i", self.inf, "-o", self.outf,
            "-w", str(W), "-h", str(H),
            "-hstride", str(W), "-vstride", str(H),
            "-f", "0", "-t", self.typ, "-n", "1000000",
            "-g", "1:%d:0" % GOP, "-fps", "%d:%d" % (FPS, FPS),
            "-rc", "1", "-bps", str(BPS), "-v", "q", "-speed", "1",
        ]
        extras = [
            ["-qc", "36:34:46:34:46", "-ini", ENC_INI],
            ["-ini", ENC_INI],
            [],
        ]
        self.proc = None
        last_err = "mpi_enc_test failed"
        log_path = "/tmp/ego_%s_enc.log" % self.side
        for extra in extras:
            if self.proc is not None:
                try:
                    self.proc.kill()
                    self.proc.wait(timeout=1)
                except Exception:
                    pass
            logf = open(log_path, "wb")
            self.proc = subprocess.Popen(
                base + extra, stdin=subprocess.DEVNULL, stdout=logf, stderr=subprocess.STDOUT, env=env
            )
            t0 = time.monotonic()
            fd = -1
            last_err = "encoder fifo not ready"
            while time.monotonic() - t0 < 4.0:
                if self.proc.poll() is not None:
                    last_err = "mpi_enc_test exited %s" % self.proc.returncode
                    fd = -1
                    break
                try:
                    fd = os.open(self.inf, os.O_WRONLY | os.O_NONBLOCK)
                    break
                except OSError:
                    time.sleep(0.05)
            if fd >= 0:
                break
        if fd < 0:
            try:
                os.close(hold)
            except OSError:
                pass
            self._outh = -1
            raise RuntimeError(last_err)
        fl = fcntl.fcntl(fd, fcntl.F_GETFL)
        fcntl.fcntl(fd, fcntl.F_SETFL, fl & ~os.O_NONBLOCK)
        try:
            fcntl.fcntl(fd, F_SETPIPE_SZ, 16 * 1024 * 1024)
        except OSError:
            pass
        self.infd = fd
        try:
            cores = {0} if self.side == "left" else {3}
            task = "/proc/%d/task" % self.proc.pid
            for tid in os.listdir(task):
                os.sched_setaffinity(int(tid), cores)
        except OSError:
            pass
        rdf = os.open(self.outf, os.O_RDONLY | os.O_NONBLOCK)
        for pipe_fd in (fd, rdf):
            try:
                fcntl.fcntl(pipe_fd, F_SETPIPE_SZ, 16 * 1024 * 1024)
            except OSError:
                pass
        try:
            in_sz = fcntl.fcntl(fd, 1032)
            out_sz = fcntl.fcntl(rdf, 1032)
            with open("/tmp/ego_pipe_sz.txt", "a", encoding="ascii") as fh:
                fh.write("%s in=%d out=%d\n" % (self.side, in_sz, out_sz))
        except OSError:
            pass
        self.out = os.fdopen(rdf, "rb", buffering=0)
        try:
            os.close(hold)
        except OSError:
            pass
        self._outh = -1
        self._have.clear()
        self._wstop.clear()
        self.cstop.value = 0
        self.cframes.value = 0
        if self._use_writer:
            while not self._work.empty():
                try:
                    self._free.put_nowait(self._work.get_nowait())
                except Exception:
                    break
            self._wthr = threading.Thread(target=self._writer, daemon=True)
            self._wthr.start()

    def start_prep(self, raw_path: str) -> None:
        self.rawf = raw_path
        self.keep_raw = False
        self.cstop.value = 0
        self.cframes.value = 0
        self._pthr = threading.Thread(target=self._prep, daemon=True)
        self._pthr.start()

    def start_prep_fd(self, fd: int) -> None:
        self.rawfd = int(fd)
        self.keep_raw = True
        self.cstop.value = 0
        self.cframes.value = 0
        self._pthr = threading.Thread(target=self._prep, daemon=True)
        self._pthr.start()

    def _prep(self) -> None:
        infd = -1
        own = True
        try:
            if getattr(self, "keep_raw", False):
                infd = int(getattr(self, "rawfd", -1))
                own = False
            else:
                infd = os.open(self.rawf, os.O_RDONLY)
            try:
                fcntl.fcntl(infd, F_SETPIPE_SZ, 16 * 1024 * 1024)
            except OSError:
                pass
            if _NV12_PASS is not None:
                rd, wr = os.pipe()
                try:
                    fcntl.fcntl(wr, F_SETPIPE_SZ, 1024 * 1024)
                except OSError:
                    pass
                threading.Thread(target=self._read_ts, args=(rd,), daemon=True).start()
                _NV12_PASS(infd, self.infd, SRC_FRAME, byref(self.cstop), byref(self.cframes), wr)
                try:
                    os.close(wr)
                except OSError:
                    pass
                return
            if _NV12_LOOP_TS is not None:
                rd, wr = os.pipe()
                try:
                    fcntl.fcntl(wr, F_SETPIPE_SZ, 1024 * 1024)
                except OSError:
                    pass
                threading.Thread(target=self._read_ts, args=(rd,), daemon=True).start()
                _NV12_LOOP_TS(
                    infd, self.infd, SRC_W, SRC_H, W,
                    byref(self.cstop), byref(self.cframes), wr,
                )
                try:
                    os.close(wr)
                except OSError:
                    pass
                return
            if _NV12_LOOP is not None:
                _NV12_LOOP(infd, self.infd, SRC_W, SRC_H, W, byref(self.cstop), byref(self.cframes))
                return
            src = bytearray(SRC_FRAME)
            dst = bytearray(FRAME)
            while not self.cstop.value:
                got = 0
                mv = memoryview(src)
                while got < SRC_FRAME and not self.cstop.value:
                    chunk = os.read(infd, SRC_FRAME - got)
                    if not chunk:
                        return
                    mv[got : got + len(chunk)] = chunk
                    got += len(chunk)
                prep_nv12(src, dst)
                off = 0
                view = memoryview(dst)
                while off < FRAME and not self.cstop.value:
                    n = os.write(self.infd, view[off:FRAME])
                    if n <= 0:
                        return
                    off += n
                self.cframes.value += 1
        except Exception as exc:
            self.err = str(exc)
        finally:
            if own and infd >= 0:
                try:
                    os.close(infd)
                except OSError:
                    pass

    def _writer(self) -> None:
        while not self._wstop.is_set():
            try:
                buf = self._work.get(timeout=0.05)
            except queue.Empty:
                continue
            if self.infd < 0:
                self._free.put(buf)
                break
            try:
                prep_nv12(buf, self._scratch)
            except Exception as exc:
                self.err = str(exc)
                self._free.put(buf)
                continue
            off = 0
            view = memoryview(self._scratch)
            while off < FRAME and not self._wstop.is_set():
                try:
                    n = os.write(self.infd, view[off:FRAME])
                except OSError as exc:
                    self.err = str(exc)
                    break
                if n <= 0:
                    break
                off += n
            self._free.put(buf)

    def push(self, nv12) -> bool:
        if self.infd < 0 or self._wstop.is_set():
            return False
        try:
            buf = self._free.get_nowait()
        except queue.Empty:
            return False
        view = memoryview(nv12)
        if len(view) < SRC_FRAME:
            self._free.put(buf)
            return False
        try:
            buf[:SRC_FRAME] = view[:SRC_FRAME]
        except Exception as exc:
            self.err = str(exc)
            self._free.put(buf)
            return False
        try:
            self._work.put_nowait(buf)
        except queue.Full:
            self._free.put(buf)
            return False
        self.frames += 1
        return True

    def pull(self) -> bytes:
        if self.out is None:
            return b""
        try:
            blob = self.out.read1(256 * 1024) if hasattr(self.out, "read1") else self.out.read(65536)
        except BlockingIOError:
            return b""
        except Exception:
            return b""
        if blob:
            self.bytes_out += len(blob)
        return blob

    def _read_ts(self, rd: int) -> None:
        try:
            while True:
                buf = b""
                while len(buf) < 8:
                    chunk = os.read(rd, 8 - len(buf))
                    if not chunk:
                        return
                    buf += chunk
                fn = getattr(self, "on_capture", None)
                if fn is not None:
                    fn(struct.unpack("<Q", buf)[0])
        except OSError:
            return
        finally:
            try:
                os.close(rd)
            except OSError:
                pass

    def finish(self) -> None:
        self.cstop.value = 1
        try:
            if self.infd >= 0:
                os.close(self.infd)
        except OSError:
            pass
        self.infd = -1
        cap = getattr(self, "cap", None)
        if cap is not None:
            try:
                cap.kill()
            except Exception:
                pass
            self.cap = None
        self._wstop.set()
        if self._pthr is not None:
            self._pthr.join(timeout=2.0)
            self._pthr = None
        if self._wthr is not None:
            self._wthr.join(timeout=2.0)
            self._wthr = None
        try:
            if self.infd >= 0:
                os.close(self.infd)
        except OSError:
            pass
        self.infd = -1
        if self.proc is not None:
            try:
                self.proc.wait(timeout=4)
            except Exception:
                self.proc.terminate()
                try:
                    self.proc.wait(timeout=1)
                except Exception:
                    self.proc.kill()
            self.proc = None

    def close(self) -> None:
        self.finish()
        hold = getattr(self, "_outh", -1)
        if isinstance(hold, int) and hold >= 0:
            try:
                os.close(hold)
            except OSError:
                pass
            self._outh = -1
        if self.out is not None:
            try:
                self.out.close()
            except Exception:
                pass
            self.out = None
        for p in (self.inf, self.outf):
            try:
                os.remove(p)
            except OSError:
                pass


class LocalSink:
    """Write the session tree on eMMC: episode/ + synced/."""

    def __init__(self, root: Path) -> None:
        self.root = root
        self.ep = root / "episode"
        self.sy = root / "synced"
        self.fl = self.ep / "frames_left"
        self.fr = self.ep / "frames_right"
        self.ep.mkdir(parents=True, exist_ok=True)
        self.sy.mkdir(parents=True, exist_ok=True)
        self.fl.mkdir(parents=True, exist_ok=True)
        self.fr.mkdir(parents=True, exist_ok=True)
        self.files = {
            T_TSLEFT: (self.ep / "cam_left.timestamps.jsonl").open("ab"),
            T_TSRIGHT: (self.ep / "cam_right.timestamps.jsonl").open("ab"),
            T_IMUL: (self.ep / "imu_left.jsonl").open("ab"),
            T_IMUR: (self.ep / "imu_right.jsonl").open("ab"),
            T_LOG: (self.ep / "session.log").open("ab"),
        }
        self.raw = {
            T_VLEFT: (self.ep / "cam_left.annexb").open("ab"),
            T_VRIGHT: (self.ep / "cam_right.annexb").open("ab"),
        }
        self.bytes_out = 0
        self._wq: queue.Queue = queue.Queue()
        self._write_done = threading.Event()
        self._writer = threading.Thread(target=self._write_loop, daemon=True)
        self._writer.start()

    def write(self, kind: int, payload: bytes) -> None:
        # Video must not wait. A blocked pump fills the encoder pipe and
        # the cameras stop for the rest of the take.
        if kind not in (T_VLEFT, T_VRIGHT) and self._wq.qsize() > 4000:
            return
        self._wq.put((kind, payload))

    def _write_loop(self) -> None:
        # Keep the card writes off the camera cores. The rotate needs them
        # to stay at 30 fps; sharing them drops the take to about 20.
        try:
            os.sched_setaffinity(0, {1})
        except OSError:
            pass
        while True:
            try:
                kind, payload = self._wq.get(timeout=0.05)
            except queue.Empty:
                if self._write_done.is_set():
                    return
                continue
            self._write_now(kind, payload)

    def _write_now(self, kind: int, payload: bytes) -> None:
        if kind in (T_VLEFT, T_VRIGHT):
            fh = self.raw[kind]
            fh.write(payload)
            self.bytes_out += len(payload)
            return
        if kind in self.files:
            self.files[kind].write(payload)
            self.bytes_out += len(payload)
            return
        if kind == T_MANIFEST:
            (self.ep / "manifest.json").write_text(
                json.dumps(json.loads(payload.decode()), indent=2) + "\n", encoding="utf-8"
            )
            return
        if kind == T_SYNC:
            (self.ep / "sync_point.json").write_text(
                json.dumps(json.loads(payload.decode()), indent=2) + "\n", encoding="utf-8"
            )

    def still(self, side: str, idx: int, jpeg: bytes) -> None:
        if not jpeg:
            return
        dest = (self.fl if side == "left" else self.fr) / ("%06d.jpg" % idx)
        dest.write_bytes(jpeg)

    def drain(self) -> None:
        writer = self._writer
        if writer is None:
            return
        self._write_done.set()
        writer.join(timeout=180)
        self._writer = None

    def close(self) -> None:
        self.drain()
        for fh in list(self.files.values()) + list(self.raw.values()):
            try:
                fh.flush()
                os.fsync(fh.fileno())
                fh.close()
            except Exception:
                pass

    def finish_sync(self) -> None:
        self.drain()
        def load(path: Path) -> list:
            rows = []
            if not path.is_file():
                return rows
            for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
                line = line.strip()
                if not line:
                    continue
                try:
                    rows.append(json.loads(line))
                except json.JSONDecodeError:
                    continue
            return rows

        left = load(self.ep / "cam_left.timestamps.jsonl")
        right = load(self.ep / "cam_right.timestamps.jsonl")
        rm = {int(r.get("trigger_index") or -1): r for r in right}
        matched = 0
        dt = []
        out = []
        for L in left:
            ti = int(L.get("trigger_index") or -1)
            R = rm.get(ti)
            rec = {
                "trigger_index": ti,
                "left_frame": L.get("frame_index"),
                "right_frame": None if R is None else R.get("frame_index"),
                "t_left": L.get("timestamp_or_counter"),
                "t_right": None if R is None else R.get("timestamp_or_counter"),
            }
            if R is not None:
                matched += 1
                rec["dt_us"] = int((int(R["timestamp_or_counter"]) - int(L["timestamp_or_counter"])) / 1000)
                dt.append(abs(rec["dt_us"]))
            out.append(rec)
        with (self.sy / "frame_map.jsonl").open("w", encoding="utf-8") as fh:
            for rec in out:
                fh.write(json.dumps(rec, separators=(",", ":")) + "\n")
        report = {
            "left_frames": len(left),
            "right_frames": len(right),
            "matched": matched,
            "unmatched": len(out) - matched,
            "dt_us_max": max(dt) if dt else 0,
            "dt_us_mean": int(sum(dt) / len(dt)) if dt else 0,
        }
        (self.sy / "sync_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    def file_list(self) -> list:
        rows = []
        for folder in (self.ep, self.sy):
            if not folder.is_dir():
                continue
            for p in sorted(folder.rglob("*")):
                if not p.is_file() or p.suffix == ".tmp":
                    continue
                h = hashlib.sha256()
                n = 0
                with p.open("rb") as fh:
                    while True:
                        chunk = fh.read(1 << 20)
                        if not chunk:
                            break
                        n += len(chunk)
                        h.update(chunk)
                rows.append({
                    "path": str(p.relative_to(self.root)).replace("\\", "/"),
                    "bytes": n,
                    "sha256": h.hexdigest(),
                })
        return rows


class Recorder:
    def __init__(self, shared: dict) -> None:
        self.shared = shared
        self.lock = threading.Lock()
        self.active = False
        self.sid = ""
        self.codec = "hevc"
        self.direct = False
        self.err = ""
        self.sock: socket.socket | None = None
        self.enc: dict[str, MppEnc] = {}
        self.t0 = 0.0
        self._pts_origin = 0
        self.n = {"cam0": 0, "cam1": 0}
        self.last_trig = {"cam0": -1, "cam1": -1}
        self.bytes_out = 0
        self._trig_base = 0
        self._imu_stop = threading.Event()
        self._send_stop = threading.Event()
        self._q: queue.Queue = queue.Queue()
        self._q_bytes = 0
        self._q_lock = threading.Lock()
        self._send_thr: threading.Thread | None = None
        self.local = False
        self._phone = False
        self._stream = False
        self._storage = "host"
        self.local_root: Path | None = None
        self._sink: LocalSink | None = None
        self._host_copy: Path | None = None
        self._stills_stop = threading.Event()
        self._pump_stop = threading.Event()
        self._pump_thrs: list[threading.Thread] = []
        self._cap_q = {"cam0": queue.Queue(), "cam1": queue.Queue()}

    def status(self) -> dict:
        with self.lock:
            rec_fps = 0.0
            if self.active and self.t0:
                dt = max(0.001, time.monotonic() - self.t0)
                rec_fps = (self.n["cam0"] + self.n["cam1"]) / 2.0 / dt
            return {
                "on": int(self.active),
                "session_id": self.sid,
                "codec": self.codec,
                "err": self.err,
                "fps": round(rec_fps, 2),
                "n_left": self.n.get("cam0", 0),
                "n_right": self.n.get("cam1", 0),
                "bytes": self.bytes_out,
                "local": int(self.local),
                "phone": int(self._phone),
                "storage": self._storage,
                "path": str(self.local_root) if self.local_root else "",
                "saving": 1 if self.shared.get("rec_saving") else 0,
            }

    def _send(self, kind: int, payload: bytes) -> None:
        if self._sink is not None:
            self._sink.write(kind, payload)
            self.bytes_out = self._sink.bytes_out
        if not self._stream:
            return
        blob = pack(kind, payload)
        keep = kind in (
            T_VLEFT, T_VRIGHT, T_MANIFEST, T_SYNC, T_SID, T_COMPLETE,
            T_TSLEFT, T_TSRIGHT, T_LOG,
        ) or (self._phone and kind in (T_IMUL, T_IMUR))
        cap = 160 * 1024 * 1024
        with self._q_lock:
            if not keep and self._q_bytes > cap:
                return
            self._q_bytes += len(blob)
            self._q.put(blob)

    def _send_loop(self) -> None:
        while not self._send_stop.is_set() or not self._q.empty():
            try:
                blob = self._q.get(timeout=0.05)
            except queue.Empty:
                continue
            with self._q_lock:
                self._q_bytes = max(0, self._q_bytes - len(blob))
            sock = self.sock
            if sock is None:
                continue
            try:
                sock.sendall(blob)
                self.bytes_out += len(blob)
            except Exception as exc:
                try:
                    with open("/tmp/ego-send.err", "a", encoding="utf-8") as fh:
                        fh.write("%s %s\n" % (type(exc).__name__, exc))
                except OSError:
                    pass
                self._send_stop.set()
                break

    def _close_sock(self) -> None:
        self._send_stop.set()
        if self._send_thr is not None:
            self._send_thr.join(timeout=1.0)
            self._send_thr = None
        try:
            if self.sock is not None:
                self.sock.close()
        except Exception:
            pass
        self.sock = None

    def take_feed(self, conn) -> bool:
        """Use a page connection for the picture stream. Wi-Fi is much faster than USB."""
        if getattr(self, "_feed_got", False) or getattr(self, "_feed_wait", None) is None:
            return False
        self._feed_got = True
        self._feed_sock = conn
        try:
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            conn.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 2 * 1024 * 1024)
        except OSError:
            pass
        self._feed_wait.set()
        return True

    def _connect(self) -> None:
        self._feed_got = False
        self._feed_sock = None
        self._feed_wait = threading.Event()
        box: dict = {}

        def listen() -> None:
            srv = socket.socket()
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                srv.bind(("0.0.0.0", HOST[1]))
                srv.listen(1)
                srv.settimeout(20)
                conn, _addr = srv.accept()
            except OSError:
                try:
                    srv.close()
                except OSError:
                    pass
                return
            try:
                srv.close()
            except OSError:
                pass
            box["adb"] = conn
            self._feed_wait.set()

        threading.Thread(target=listen, daemon=True).start()
        self._feed_wait.wait(20)
        conn = self._feed_sock or box.get("adb")
        if conn is None:
            raise OSError("Windows recorder not connected")
        other = box.get("adb") if conn is self._feed_sock else None
        if other is not None:
            try:
                other.close()
            except OSError:
                pass
        try:
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            conn.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 2 * 1024 * 1024)
        except OSError:
            pass
        self.sock = conn

    def _begin_send(self, sid: str) -> None:
        self._send_stop.clear()
        self._imu_stop.clear()
        while not self._q.empty():
            try:
                self._q.get_nowait()
            except queue.Empty:
                break
        with self._q_lock:
            self._q_bytes = 0
        self._send_thr = threading.Thread(target=self._send_loop, daemon=True)
        self._send_thr.start()
        self.sid = sid
        self._send(T_SID, sid.encode())

    def start(self, local: bool = False, phone: bool = False, phone_root: str = "") -> dict:
        global W, H, CROP_X, FRAME, FPS, TRIG_FPS, GOP, BPS, REC_ROT
        with self.lock:
            already = self.active
        if already:
            return self.status()
        root_s = (phone_root or "").strip()
        if root_s and not (root_s.startswith("/mnt/sdcard/") and os.path.ismount("/mnt/sdcard")):
            return {"on": 0, "err": "microSD is not mounted", "storage": "sd", "session_id": ""}
        if local and not root_s:
            return {"on": 0, "err": "recordings go to the computer, the phone, or the microSD card", "session_id": ""}
        t_wait = time.monotonic()
        while self.shared.get("rec_saving") and time.monotonic() - t_wait < 20.0:
            time.sleep(0.05)
        if self.shared.get("rec_saving"):
            return {"on": 0, "err": "still saving the last take", "session_id": ""}
        subprocess.call(
            ["killall", "mpi_enc_test"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        self.bytes_out = 0
        self._pump_stop.clear()
        self._pump_thrs = []
        self.err = ""
        self._phone = bool(phone)
        self.local = bool(local) or bool(root_s)
        self._stream = bool(phone) or not self.local
        if root_s:
            self._storage = "sd"
        elif phone:
            self._storage = "phone"
        elif self.local:
            self._storage = "emmc"
        else:
            self._storage = "host"
        kmpp = ensure_kmpp()
        serial = device_serial()
        sid = "%s_%s_%s" % (serial, boot_count(), next_session_index())
        if kmpp == "missing":
            self.err = "kmpp missing — load kmpp-rt52.ko"
            return {"on": 0, "err": self.err, "session_id": ""}
        apply_viewer()
        sides = [s for s, dev in CAM_DEV.items() if os.path.exists(dev)]
        if not sides:
            sides = ["left"]
        # Size, turn, and eye order come from the saved viewer config.
        FPS = int(self.shared.get("cap_fps") or LOCAL_FPS)
        TRIG_FPS = float(FPS)
        GOP = FPS
        BPS = max(10_000_000, int(10_000_000 * FPS / 30))
        full = True
        self._raise_rate(TRIG_FPS)
        self._sink = None
        self._host_copy = None
        self.local_root = None
        self._dirty_saved = {}
        if self.local:
            self._dirty_saved = {}
            parent = Path(root_s)
            parent.mkdir(parents=True, exist_ok=True)
            root = parent / sid
            if root.exists():
                root = parent / ("%s_%d" % (sid, int(time.time())))
            self.local_root = root
            self._sink = LocalSink(root)
        if self._stream:
            try:
                self._connect()
            except OSError:
                if self._sink is not None:
                    self._sink.close()
                    self._sink = None
                self.local_root = None
                self.err = "phone link not connected" if phone else "Windows recorder not connected (start cv_ego_record_host.py)"
                restore_host_geom()
                self._restore_rate()
                _release_writeback(getattr(self, "_dirty_saved", {}))
                self._dirty_saved = {}
                return {"on": 0, "err": self.err, "session_id": sid}
            self._begin_send(sid)
            if self._storage == "host":
                subprocess.call(["rm", "-rf", "/tmp/ego-pc-rec"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                self._host_copy = Path("/tmp/ego-pc-rec")
                self._sink = LocalSink(self._host_copy)
        else:
            self.sid = sid
            self._imu_stop.clear()
            self._stills_stop.clear()
        encs: dict = {}
        codec = "mjpeg"
        last_err = ""
        if not self._phone:
            for side in sides:
                # 180 is baked by the encoder so the computer can pack the JPEGs
                # without decoding every frame. The file matrix stays identity.
                baked_rot = 2 if int(REC_ROT) == 180 else 0
                enc = HwJpeg(side, SRC_W, SRC_H, 55, baked_rot)
                try:
                    enc.start()
                except Exception as exc:
                    last_err = "mjpeg %s: %s" % (side, exc)
                    enc.close()
                    for old in encs.values():
                        old.close()
                    encs = {}
                    break
                encs[side] = enc
        if not encs:
            codec = "hevc"
            for try_codec in ("h264", "hevc"):
                encs = {}
                ok = True
                for side in sides:
                    enc = MppEnc(side, try_codec)
                    enc._use_writer = not full
                    try:
                        enc.start()
                    except Exception as exc:
                        last_err = "%s %s: %s" % (try_codec, side, exc)
                        ok = False
                        enc.close()
                        for e in encs.values():
                            e.close()
                        break
                    encs[side] = enc
                if ok:
                    codec = try_codec
                    break
        if not encs:
            self.err = last_err or "encoder failed"
            if self._sink is not None:
                self._sink.close()
                self._sink = None
            self._close_sock()
            restore_host_geom()
            self._restore_rate()
            _release_writeback(getattr(self, "_dirty_saved", {}))
            self._dirty_saved = {}
            return {"on": 0, "err": self.err, "session_id": sid}
        wall = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
        cams = {}
        if "left" in encs:
            cams["left"] = {"file": "cam_left.mp4", "dev": CAM_DEV["left"], "role": CAM_KEY["left"], "imu": "imu0" if CAM_KEY["left"] == "cam0" else "imu1"}
        if "right" in encs:
            cams["right"] = {"file": "cam_right.mp4", "dev": CAM_DEV["right"], "role": CAM_KEY["right"], "imu": "imu0" if CAM_KEY["right"] == "cam0" else "imu1"}
        pic = picture_state()
        manifest = {
            "session_id": sid,
            "device_serial": serial,
            "boot_count": boot_count(),
            "session_index": int(_read_text(Path("/userdata/session_index"), "0") or "0"),
            "wall_clock_utc": wall,
            "time_base": "CLOCK_MONOTONIC_ns",
            "storage": self._storage,
            "path": str(self.local_root) if self.local_root else "",
            "cameras": cams,
            "video": {
                "codec": codec,
                "profile": "main" if codec == "hevc" else "high",
                "width": W,
                "height": H,
                "src_width": SRC_W,
                "src_height": SRC_H,
                "crop": {"x": CROP_X, "y": 0, "w": W, "h": H},
                "rotate_deg": int(REC_ROT),
                "turn_baked": 1 if int(REC_ROT) == 180 else 0,
                "fps_target": TRIG_FPS,
                "imu_hz": int(REC_IMU),
                "hdr": bool(REC_HDR),
                "hdr_ratio": 256.0 if REC_HDR else 4.0,
                "light_hz": pic.get("light"),
                "exposure_ms": pic.get("exposure_ms"),
                "gain": pic.get("gain"),
                "analog_gain": pic.get("again"),
                "digital_gain": pic.get("dgain"),
                "iso": pic.get("iso"),
                "gop": GOP,
                "bframes": 0,
                "rc": "cbr",
                "bitrate": BPS,
                "pixfmt": "nv12",
                "path": "v4l2 -> nv12 prep -> mpi_enc_test fifo",
                "flicker": "50Hz_iq",
                "ae": "rkaiq_3A",
                "color": {
                    "primaries": "bt709",
                    "transfer": "bt709",
                    "matrix": "bt709",
                    "range": "full",
                },
            },
            "session_complete": False,
        }
        sync_point = {
            "time_base": "CLOCK_MONOTONIC_ns",
            "epoch_unix_ns": time.clock_gettime_ns(time.CLOCK_REALTIME),
            "mono_ns": time.clock_gettime_ns(time.CLOCK_MONOTONIC),
            "trigger_fps": TRIG_FPS,
        }
        with self.lock:
            self.active = True
            self.sid = sid
            self.codec = codec
            self.enc = encs
            self.t0 = time.monotonic()
            self._pts_origin = 0
            self.n = {"cam0": 0, "cam1": 0}
            self.last_trig = {"cam0": -1, "cam1": -1}
            for q in self._cap_q.values():
                while True:
                    try:
                        q.get_nowait()
                    except queue.Empty:
                        break
        sync = self.shared.get("cam_sync")
        self._trig_base = int(getattr(sync, "pulses", 0) or 0) if sync is not None else 0
        self._pulse_log = []
        self._pulse_seen = self._trig_base
        self._pulse_cursor = {"cam0": 0, "cam1": 0}
        self._pulse_lock = threading.Lock()
        self._pair_done = {}
        self._send(T_MANIFEST, json.dumps(manifest, separators=(",", ":")).encode())
        self._send(T_SYNC, json.dumps(sync_point, separators=(",", ":")).encode())
        for side, enc in encs.items():
            kind = T_VLEFT if side == "left" else T_VRIGHT
            thr = threading.Thread(target=self._pump_enc, args=(side, kind), daemon=True)
            self._pump_thrs.append(thr)
            thr.start()
        dest = {}
        if full:
            need = [CAM_KEY[side] for side in encs]
            for side in encs:
                dest[CAM_KEY[side]] = ""
            self.shared["rec_dest"] = dest
            self.shared["rec_go"] = False
            for key in need:
                self.shared["grab_held_" + key] = False
                self.shared["grab_yield_" + key] = False
            self.direct = codec == "mjpeg"
            self.shared["rec_release"] = False
            self.shared["rec_stop_ns"] = 0
            self.shared["rec_start_ns"] = 0
            self.shared["rec_stop_seq"] = 0
            self.shared["rec_start_seq"] = 0
            self.shared["rec_on"] = True
            t_free = time.monotonic()
            while time.monotonic() - t_free < 2.0 and not all(
                self.shared.get("grab_held_" + key) for key in need
            ):
                time.sleep(0.01)
            # A cyclic collection pauses every thread, including the frame pulse.
            # Both cameras then skip the pulses that were due during the pause.
            import gc
            gc.disable()
            self._gc_off = True
            sync = self.shared.get("cam_sync")
            seq = int(sync.pulse_seq()) if sync is not None and hasattr(sync, "pulse_seq") else 0
            if seq > 0:
                self.shared["rec_start_seq"] = seq + 3
                self.shared["rec_start_ns"] = 0
            else:
                self.shared["rec_start_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC) + 80_000_000
            self.shared["rec_go"] = True
            t_free = time.monotonic()
            while time.monotonic() - t_free < 8.0 and not all(
                self.shared.get("grab_yield_" + key) for key in need
            ):
                time.sleep(0.01)
            if not all(self.shared.get("grab_yield_" + key) for key in need):
                # Reading the preview pipe while the grab thread still
                # reads it splits the frame. The next image is green/magenta.
                self.shared["rec_on"] = False
                self.shared["rec_go"] = False
                self.shared["rec_dest"] = {}
                self.err = "preview did not hand off the cameras"
                import gc
                gc.enable()
                self._gc_off = False
                for enc in encs.values():
                    enc.close()
                self.enc = {}
                with self.lock:
                    self.active = False
                self._restore_rate()
                restore_host_geom()
                _release_writeback(getattr(self, "_dirty_saved", {}))
                self._dirty_saved = {}
                return {"on": 0, "err": self.err, "session_id": sid}
            if codec != "mjpeg":
                for side, enc in encs.items():
                    key = CAM_KEY[side]
                    enc.on_capture = lambda t_ns, key=key: self.note_capture(key, t_ns)
            self._pair_stop = c_int(0)
            self._pair_thr = threading.Thread(target=self._pair_run, daemon=True)
            self._pair_thr.start()
            threading.Thread(target=self._ts_watch, daemon=True).start()
        else:
            self.shared["rec_dest"] = dest
        self.shared["rec_on"] = True
        self.shared["rec_fps_target"] = TRIG_FPS
        threading.Thread(target=self._imu_loop, daemon=True).start()
        return self.status()

    def _raise_rate(self, fps: float) -> None:
        sync = self.shared.get("cam_sync")
        if getattr(self, "_rate_fps", None) is None and sync is not None:
            self._rate_fps = float(getattr(sync, "fps", 24.0) or 24.0)
        try:
            _sync_rate(sync, fps, wide=True)
        except Exception as exc:
            print("record rate", exc, flush=True)

    def _restore_rate(self) -> None:
        self._rate_fps = None
        try:
            fps = float(self.shared.get("cap_fps") or 30.0)
            _sync_rate(self.shared.get("cam_sync"), fps, wide=False)
        except Exception as exc:
            print("record rate restore", exc, flush=True)

    def stop(self) -> dict:
        # Both eyes keep the same pulses. The timestamp of one eye is later
        # than the other, so a wall-clock cutoff splits one pulse.
        sync = self.shared.get("cam_sync")
        seq = int(sync.pulse_seq()) if sync is not None and hasattr(sync, "pulse_seq") else 0
        if seq > 0:
            self.shared["rec_stop_seq"] = seq
        self.shared["rec_stop_ns"] = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        with self.lock:
            was = self.active
        if not was:
            self.shared["rec_on"] = False
            return self.status()
        held = list((self.shared.get("rec_dest") or {}).keys())
        self.shared["rec_release"] = True
        self.shared["rec_go"] = False
        self.shared["rec_on"] = False
        self.shared["rec_saving_kind"] = str(getattr(self, "_storage", "") or "")
        self.shared["rec_saving"] = True
        self._stills_stop.set()
        self._imu_stop.set()
        stop_flag = getattr(self, "_pair_stop", None)
        if stop_flag is not None:
            stop_flag.value = 1
        for enc in self.enc.values():
            enc.cstop.value = 1
            try:
                if enc.infd >= 0:
                    os.close(enc.infd)
            except OSError:
                pass
            enc.infd = -1
        cap_end = time.monotonic()
        with self.lock:
            self.active = False
        dt = max(0.001, cap_end - self.t0) if self.t0 else 0.001
        actual = {}
        for side, enc in self.enc.items():
            actual[side] = round(int(enc.cframes.value) / dt, 2)
        st = self.status()
        st["on"] = 0
        st["saving"] = 1
        st["fps_actual"] = actual
        threading.Thread(
            target=self._finish_stop, args=(held, actual), daemon=True
        ).start()
        return st

    def _finish_stop(self, held: list, actual: dict) -> None:
        try:
            if self.direct:
                deadline = time.monotonic() + 8.0
                while time.monotonic() < deadline:
                    if not any(self.shared.get("grab_yield_" + key) for key in held):
                        break
                    time.sleep(0.02)
            pair = getattr(self, "_pair_thr", None)
            if pair is not None:
                pair.join(timeout=0.6)
                if pair.is_alive():
                    subprocess.call(
                        ["killall", "v4l2-ctl"],
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                    )
                    pair.join(timeout=1.0)
                    self._reopen_preview(held)
                self._pair_thr = None
            for enc in list(self.enc.values()):
                enc.finish()
            self._pump_stop.set()
            for thr in list(self._pump_thrs):
                thr.join(timeout=8.0)
            self._pump_thrs = []
            # The pictures have stopped. Let the live view return while the
            # computer finishes writing the movies.
            self.shared["rec_on"] = False
            self.shared["rec_go"] = False
            self.shared["rec_release"] = False
            for side in ("left", "right"):
                try:
                    txt = Path("/tmp/ego_%s_enc.log" % side).read_text(
                        encoding="utf-8", errors="replace"
                    )
                    if txt.strip():
                        self._send(T_LOG, ("%s encoder\n%s" % (side, txt[-2500:])).encode())
                except OSError:
                    pass
            st = self.status()
            st["on"] = 0
            st["fps_actual"] = actual
            st["frames"] = {side: int(self.n.get(CAM_KEY[side], 0)) for side in ("left", "right")}
            if self._host_copy is not None and self._sink is not None:
                try:
                    self._sink.close()
                except Exception as exc:
                    print("host copy", exc, flush=True)
                self._sink = None
            try:
                self._send(T_COMPLETE, json.dumps(st, separators=(",", ":")).encode())
            except Exception:
                pass
            self._send_stop.set()
            if self._send_thr is not None:
                self._send_thr.join(timeout=30.0)
                self._send_thr = None
            try:
                if self.sock is not None:
                    self.sock.close()
            except Exception:
                pass
            self.sock = None
            for enc in self.enc.values():
                enc.close()
            self.enc = {}
            local_done = self.local_root
            saved = str(local_done) if local_done is not None else ""
            kind = self._storage
            if self._sink is not None:
                sink = self._sink
                try:
                    sink.finish_sync()
                except Exception:
                    pass
                sink.close()
                try:
                    man_path = sink.ep / "manifest.json"
                    man = {}
                    if man_path.is_file():
                        man = json.loads(man_path.read_text(encoding="utf-8"))
                    man["session_complete"] = True
                    man["fps_actual"] = actual
                    man["closed_unix"] = time.time()
                    man["files"] = sink.file_list()
                    man_path.write_text(json.dumps(man, indent=2) + "\n", encoding="utf-8")
                except Exception:
                    pass
                self._sink = None
            self.local = False
            self._phone = False
            self._stream = False
            self.local_root = None
            self._storage = "host"
            if local_done is not None:
                try:
                    env = os.environ.copy()
                    env["PYTHONPATH"] = "/userdata" + (
                        (":" + env["PYTHONPATH"]) if env.get("PYTHONPATH") else ""
                    )
                    with open("/tmp/ego-mux.log", "ab") as log:
                        subprocess.run(
                            [
                                "/usr/bin/python3", "-c",
                                "import sys\nfrom pathlib import Path\nimport ego_mp4\n"
                                "ego_mp4.mux_episode(Path(sys.argv[1]))\n",
                                str(local_done),
                            ],
                            env=env,
                            stdin=subprocess.DEVNULL,
                            stdout=log,
                            stderr=subprocess.STDOUT,
                            timeout=180,
                            check=False,
                        )
                except Exception as exc:
                    print("mux", exc, flush=True)
                if kind == "sd":
                    _durable_sync(local_done)
            self.shared["rec_saved_path"] = saved
            self.shared["rec_saved_kind"] = kind
            self.shared["algo"] = "sgbm"
            self.shared["_slow"] = 0
            self._restore_rate()
            restore_host_geom()
            self.shared["rec_fps_target"] = HOST_TRIG
            self.shared["rec_dest"] = {}
        finally:
            if getattr(self, "_gc_off", False):
                import gc
                gc.enable()
                self._gc_off = False
            _release_writeback(getattr(self, "_dirty_saved", {}))
            self._dirty_saved = {}
            self.shared["rec_on"] = False
            self.shared["rec_go"] = False
            self.shared["rec_release"] = False
            self.shared["rec_saving"] = False

    def _reopen_preview(self, held: list) -> None:
        for _pass in (1, 2):
            self.shared["rec_release"] = True
            for key in held:
                self.shared["grab_idle_" + key] = False
            subprocess.call(
                ["killall", "v4l2-ctl"],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            for _ in range(50):
                if held and all(self.shared.get("grab_idle_" + k) for k in held):
                    break
                time.sleep(0.05)
            self.shared["rec_release"] = False
            if _pass == 1:
                time.sleep(0.4)

    def _pts_of(self, t_ns: int) -> int:
        if t_ns <= 0:
            t_ns = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        origin = int(self._pts_origin or 0)
        if origin <= 0 or t_ns < origin:
            self._pts_origin = t_ns
            origin = t_ns
        return t_ns - origin

    def _drain_pair(self, fd0: int, fd1: int) -> None:
        import array
        for fd in (fd0, fd1):
            if fd < 0:
                continue
            while True:
                buf = array.array("i", [0])
                try:
                    fcntl.ioctl(fd, 0x541B, buf, True)
                except OSError:
                    break
                if buf[0] < SRC_FRAME:
                    break
                left = SRC_FRAME
                while left > 0:
                    try:
                        chunk = os.read(fd, min(left, 1024 * 1024))
                    except OSError:
                        return
                    if not chunk:
                        return
                    left -= len(chunk)

    def _read_exact(self, fd: int, buf: bytearray) -> bool:
        view = memoryview(buf)
        got = 0
        need = len(buf)
        while got < need:
            if self._pair_stop.value:
                return False
            try:
                chunk = os.read(fd, need - got)
            except OSError:
                return False
            if not chunk:
                return False
            view[got : got + len(chunk)] = chunk
            got += len(chunk)
        return True

    def _fit_nv12(self, src: bytearray) -> bytearray:
        turned = bytearray(SRC_FRAME)
        if REC_ROT == 180 and _NV12 is not None:
            _NV12(_u8(src, SRC_FRAME), SRC_W, SRC_H, _u8(turned, SRC_FRAME), SRC_W)
        elif REC_ROT == 0:
            turned[:] = src
        else:
            turned[:] = src
        if W == SRC_W and H == SRC_H:
            return turned
        import numpy as np
        import cv2
        y = np.frombuffer(turned, dtype=np.uint8, count=SRC_W * SRC_H).reshape(SRC_H, SRC_W)
        uv = np.frombuffer(turned, dtype=np.uint8, offset=SRC_W * SRC_H, count=SRC_W * (SRC_H // 2)).reshape(SRC_H // 2, SRC_W)
        y2 = cv2.resize(y, (W, H), interpolation=cv2.INTER_AREA)
        uv2 = cv2.resize(uv, (W, H // 2), interpolation=cv2.INTER_AREA)
        out = bytearray(W * H * 3 // 2)
        out[: W * H] = np.ascontiguousarray(y2).tobytes()
        out[W * H :] = np.ascontiguousarray(uv2).reshape(-1).tobytes()
        return out

    def offer_frame(self, key: str, dma_fd: int, size: int, raw, t_ns: int) -> None:
        """One camera thread. Encode that eye and stamp the time of this buffer."""
        side = ""
        for name, cam in CAM_KEY.items():
            if cam == key:
                side = name
                break
        enc = self.enc.get(side)
        if enc is None or not getattr(enc, "_open", False):
            return
        if int(dma_fd) < 0:
            return
        if key == "cam0" and raw is not None:
            fix = self.shared.get("wb_apply")
            if fix is not None:
                try:
                    fix(raw, SRC_W, SRC_H)
                except Exception:
                    pass
        jpg = enc.encode_fd(int(dma_fd), int(size))
        if not jpg:
            return
        start = jpg.find(b"\xff\xd8")
        end = jpg.rfind(b"\xff\xd9")
        if start < 0 or end < start:
            return
        jpg = jpg[start : end + 2]
        kind = T_VLEFT if side == "left" else T_VRIGHT
        self._send(kind, jpg)
        n = int(self.n.get(key) or 0)
        self._ts_line(key, n, int(t_ns), {}, 0, n, self._pts_of(int(t_ns)))
        n += 1
        self.n[key] = n
        enc.frames = n
        enc.cframes.value = n

    def _jpeg_run(self) -> None:
        if self.direct:
            self.shared["rec_pair"] = True
            try:
                while not self._pair_stop.value:
                    time.sleep(0.02)
            finally:
                self.shared["rec_pair"] = False
            return
        left = self.enc.get("left")
        right = self.enc.get("right")
        if left is None or right is None:
            print("jpeg pair missing", flush=True)
            return
        fd0 = int(self.shared.get("grab_fd_" + CAM_KEY["left"]) or -1)
        fd1 = int(self.shared.get("grab_fd_" + CAM_KEY["right"]) or -1)
        if fd0 < 0 or fd1 < 0:
            print("jpeg grab fd missing", flush=True)
            return
        raw0 = bytearray(SRC_FRAME)
        raw1 = bytearray(SRC_FRAME)
        n0 = 0
        n1 = 0
        self.shared["rec_pair"] = True
        try:
            while not self._pair_stop.value:
                if not self._read_exact(fd0, raw0) or not self._read_exact(fd1, raw1):
                    break
                t_ns = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
                full = (W, H) == (SRC_W, SRC_H)
                jpg0 = left.encode(raw0 if full else self._fit_nv12(raw0))
                jpg1 = right.encode(raw1 if full else self._fit_nv12(raw1))
                if jpg0:
                    left._q.put(jpg0)
                    self._ts_line(CAM_KEY["left"], n0, t_ns, {}, 0, n0, self._pts_of(t_ns))
                    n0 += 1
                    left.frames = n0
                    left.cframes.value = n0
                if jpg1:
                    right._q.put(jpg1)
                    self._ts_line(CAM_KEY["right"], n1, t_ns, {}, 0, n1, self._pts_of(t_ns))
                    n1 += 1
                    right.frames = n1
                    right.cframes.value = n1
        finally:
            self.shared["rec_pair"] = False

    def _pair_run(self) -> None:
        if self.codec == "mjpeg":
            self._jpeg_run()
            return
        try:
            os.sched_setaffinity(0, {1, 2})
        except Exception:
            pass
        try:
            os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(10))
        except Exception:
            try:
                os.nice(-15)
            except Exception:
                pass
        left = self.enc.get("left")
        right = self.enc.get("right")
        if left is None or right is None or _NV12_PAIR is None:
            print("pair reader missing", flush=True)
            return
        r0, w0 = os.pipe()
        r1, w1 = os.pipe()
        threading.Thread(target=left._read_ts, args=(r0,), daemon=True).start()
        threading.Thread(target=right._read_ts, args=(r1,), daemon=True).start()
        fd0 = int(self.shared.get("grab_fd_" + CAM_KEY["left"]) or -1)
        fd1 = int(self.shared.get("grab_fd_" + CAM_KEY["right"]) or -1)
        self._drain_pair(fd0, fd1)
        self.shared["rec_pair"] = True
        try:
            _NV12_PAIR(
                fd0, left.infd, fd1, right.infd, SRC_FRAME,
                byref(self._pair_stop), byref(left.cframes), byref(right.cframes), w0, w1,
            )
        finally:
            self.shared["rec_pair"] = False
            for wr in (w0, w1):
                try:
                    os.close(wr)
                except OSError:
                    pass

    def _ts_watch(self) -> None:
        last = {"left": 0, "right": 0}
        prev = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        while self.active:
            now = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
            sync = self.shared.get("cam_sync")
            trig = int(getattr(sync, "pulses", 0) or 0) if sync is not None else 0
            for side, enc in list(self.enc.items()):
                n = int(enc.cframes.value)
                key = CAM_KEY[side]
                new = n - last[side]
                if new <= 0:
                    continue
                q = self._cap_q.get(key)
                while last[side] < n and self.active:
                    if q is None:
                        break
                    try:
                        item = q.get(timeout=0.05)
                    except queue.Empty:
                        break
                    t_ns, trig = int(item[0]), int(item[1])
                    last[side] += 1
                    enc.frames = last[side]
                    self.n[key] = last[side]
                    self._ts_line(
                        key, trig, t_ns, {}, flags=0,
                        frame_index=last[side] - 1, pts=self._pts_of(t_ns),
                    )
            prev = now
            time.sleep(0.003)

    def _sync_pulses(self) -> None:
        sync = self.shared.get("cam_sync")
        if sync is None:
            return
        pulses = int(getattr(sync, "pulses", 0) or 0)
        ring = getattr(sync, "pulse_ns", None)
        if not ring:
            return
        seen = int(getattr(self, "_pulse_seen", 0) or 0)
        while seen < pulses:
            t_ns = int(ring[(seen + 1) & 511] or 0)
            if t_ns <= 0:
                break
            self._pulse_log.append((seen + 1, t_ns))
            seen += 1
        self._pulse_seen = seen

    def _take_pulse(self, key: str, arrival: int):
        """Both eyes carry the same arrival, so both take the same pulse."""
        with self._pulse_lock:
            self._sync_pulses()
            log = self._pulse_log
            cursor = int(self._pulse_cursor.get(key, 0))
            chosen = None
            chosen_i = cursor
            i = cursor
            while i < len(log):
                idx, t_ns = log[i]
                if arrival < int(t_ns):
                    break
                chosen = (int(t_ns), int(idx))
                chosen_i = i + 1
                i += 1
            if chosen is None:
                return None
            self._pulse_cursor[key] = chosen_i
            return chosen

    def note_capture(self, key: str, t_ns: int) -> None:
        t_ns = int(t_ns)
        for _ in range(60):
            with self._pulse_lock:
                done = getattr(self, "_pair_done", None)
                if done is None:
                    done = {}
                    self._pair_done = done
                if t_ns in done:
                    return
                self._sync_pulses()
                log = self._pulse_log
                cursor = max(
                    int(self._pulse_cursor.get("cam0", 0)),
                    int(self._pulse_cursor.get("cam1", 0)),
                )
                chosen = None
                chosen_i = cursor
                if cursor < len(log):
                    idx, pt = log[cursor]
                    if t_ns >= int(pt):
                        chosen = (int(t_ns), int(idx))
                        chosen_i = cursor + 1
                if chosen is None:
                    pass
                else:
                    self._pulse_cursor["cam0"] = chosen_i
                    self._pulse_cursor["cam1"] = chosen_i
                    done[t_ns] = chosen
                    for side_key in ("cam0", "cam1"):
                        q = self._cap_q.get(side_key)
                        if q is not None:
                            q.put(chosen)
                    return
            time.sleep(0.001)

    def on_frame(self, key: str, buf, trig: int, t_ns: int, meta: dict) -> None:
        if not self.active:
            return
        side = "left" if key == CAM_KEY["left"] else "right"
        enc = self.enc.get(side)
        if enc is None:
            return
        ok = enc.push(buf)
        if not ok:
            return
        idx = enc.frames
        self.n[key] = idx
        self._ts_line(key, trig, t_ns, meta, flags=0, frame_index=max(0, idx - 1), pts=self._pts_of(t_ns))

    def _ts_line(self, key: str, trig: int, t_ns: int, meta: dict, flags: int, frame_index: int | None = None, pts: int = 0) -> None:
        if frame_index is None:
            frame_index = self.n[key]
        if not meta:
            meta = (self.shared.get("ae_eyes") or {}).get(key) or {}
        line = {
            "frame_index": frame_index,
            "frame_id": trig,
            "timestamp_or_counter": t_ns,
            "pts": pts,
            "trigger_index": trig,
            "exposure_us": int(meta.get("exposure_us") or 0),
            "again": float(meta.get("again") or 1.0),
            "dgain": float(meta.get("dgain") or 1.0),
            "awb_r_gain": float(meta.get("awb_r") or 1.0),
            "awb_b_gain": float(meta.get("awb_b") or 1.0),
            "flags": flags,
        }
        kind = T_TSLEFT if key == CAM_KEY["left"] else T_TSRIGHT
        try:
            self._send(kind, (json.dumps(line, separators=(",", ":")) + "\n").encode())
        except Exception:
            pass

    def _trig_loop(self) -> None:
        last = 0
        while self.active:
            sync = self.shared.get("cam_sync")
            pulses = int(getattr(sync, "pulses", 0) or 0) if sync is not None else 0
            if pulses > last:
                ring = getattr(sync, "pulse_ns", None) if sync is not None else None
                for trig in range(last + 1, pulses + 1):
                    flags = 0
                    t_ns = 0
                    if ring:
                        t_ns = int(ring[trig & 511] or 0)
                    if not t_ns:
                        t_ns = int(getattr(sync, "last_t_ns", 0) or 0)
                    pts = self._pts_of(t_ns)
                    for side, enc in list(self.enc.items()):
                        key = CAM_KEY[side]
                        self.n[key] = trig
                        self.last_trig[key] = trig
                        self._ts_line(key, trig, t_ns, {}, flags=flags, frame_index=trig - 1, pts=pts)
                last = pulses
            else:
                time.sleep(0.0004)

    def _pump_enc(self, side: str, kind: int) -> None:
        try:
            os.sched_setaffinity(0, {1})
        except OSError:
            pass
        enc = self.enc.get(side)
        if enc is None:
            return
        while not self._pump_stop.is_set():
            blob = enc.pull()
            if blob:
                try:
                    self._send(kind, blob)
                except Exception:
                    return
                continue
            time.sleep(0.002)
        deadline = time.monotonic() + 0.4
        while time.monotonic() < deadline:
            blob = enc.pull()
            if not blob:
                time.sleep(0.01)
                continue
            deadline = time.monotonic() + 0.4
            try:
                self._send(kind, blob)
            except Exception:
                return

    def _hud_pull(self, imu: str, seq: int) -> dict:
        req = ("GET /pull?imu=%s&seq=%d HTTP/1.0\r\nHost: 127.0.0.1\r\n\r\n" % (imu, seq)).encode()
        sock = socket.create_connection(("127.0.0.1", 8083), 0.4)
        try:
            sock.sendall(req)
            data = b""
            while True:
                chunk = sock.recv(65536)
                if not chunk:
                    break
                data += chunk
        finally:
            sock.close()
        body = data.split(b"\r\n\r\n", 1)[-1]
        return json.loads(body.decode("utf-8", "replace"))

    def _imu_loop(self) -> None:
        # Both chips share one sample index and one timestamp.
        seq = 0
        while not self._imu_stop.is_set():
            try:
                body = self._hud_pull("both", seq)
            except Exception:
                time.sleep(0.004)
                continue
            seq = int(body.get("seq") or seq)
            imu0 = body.get("imu0") or []
            imu1 = body.get("imu1") or []
            if CAM_KEY.get("left") == "cam0":
                left, right = imu0, imu1
            else:
                left, right = imu1, imu0
            left_lines = []
            right_lines = []
            if left and not right:
                for a in left:
                    left_lines.append(json.dumps(a, separators=(",", ":")))
            else:
                n = min(len(left), len(right))
                for i in range(n):
                    a, b = left[i], right[i]
                    if int(a.get("timestamp_or_counter") or 0) != int(b.get("timestamp_or_counter") or 0):
                        continue
                    left_lines.append(json.dumps(a, separators=(",", ":")))
                    right_lines.append(json.dumps(b, separators=(",", ":")))
            if not left_lines:
                time.sleep(0.004)
                continue
            try:
                self._send(T_IMUL, ("\n".join(left_lines) + "\n").encode())
                if right_lines:
                    self._send(T_IMUR, ("\n".join(right_lines) + "\n").encode())
            except Exception:
                self._imu_stop.set()
                return

