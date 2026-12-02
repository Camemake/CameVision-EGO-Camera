#!/usr/bin/env python3
"""Phone-side USB function for CameVision.

Configuration 1 stays the computer gadget (Ego ADB, Single UVC).
This process serves configuration 2: vendor bulk, SuperSpeed when the
host and cable are USB 3. The record packets are the same EGOR frames
the PC writer already uses, at the on-camera full-resolution geometry
(HEVC 1920×1200 @ 50 on SC233HGS).

microSD is the buffer only when the phone asks for it. Otherwise the
phone writes the episode tree itself.
"""
from __future__ import annotations

import ctypes
import json
import os
import queue
import shutil
import socket
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path
HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

FFS = Path("/dev/usb-ffs/phone")
READY = Path("/tmp/ego-phone-ffs.ready")
SD_MP = Path("/mnt/sdcard")
RECORD_HTTP = 8081
RECORD_TCP = 8091
# phone-preview-eye: each eye is read on its own at 15 fps. Recordings stay 50 fps.
PREVIEW_PERIOD = 1.0 / 15.0
PHONE_LEFT_JPG = "/tmp/ego-phone-left.jpg"
PHONE_RIGHT_JPG = "/tmp/ego-phone-right.jpg"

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
T_CTRL = 15
T_FILE = 16
T_PREVIEW = 17

FUNCTIONFS_BIND = 0
FUNCTIONFS_UNBIND = 1
FUNCTIONFS_ENABLE = 2
FUNCTIONFS_DISABLE = 3
FUNCTIONFS_SETUP = 4


def pack(kind: int, payload: bytes, flags: int = 0) -> bytes:
    return b"EGOR" + struct.pack(">BBHI", 1, kind, flags, len(payload)) + payload


def ffs_descriptors() -> bytes:
    """FS + HS + SS vendor interface. Subclass 0x43, protocol 1."""

    def interface() -> bytes:
        return bytes((9, 4, 0, 0, 2, 0xFF, 0x43, 0x01, 1))

    def ep(addr: int, size: int) -> bytes:
        return bytes((7, 5, addr, 2)) + struct.pack("<H", size) + bytes((0,))

    def ss_comp(burst: int = 15) -> bytes:
        return bytes((6, 48, burst & 0x0F, 0, 0, 0))

    fs = interface() + ep(0x81, 64) + ep(0x02, 64)
    hs = interface() + ep(0x81, 512) + ep(0x02, 512)
    ss = interface() + ep(0x81, 1024) + ss_comp() + ep(0x02, 1024) + ss_comp()
    flags = 1 | 2 | 4
    body = struct.pack("<III", 3, 3, 5) + fs + hs + ss
    head = struct.pack("<III", 3, 12 + len(body), flags)
    return head + body


def ffs_strings() -> bytes:
    payload = struct.pack("<H", 0x0409) + b"CameVision phone\x00"
    length = 16 + len(payload)
    return struct.pack("<IIII", 2, length, 1, 1) + payload


def _check() -> None:
    desc = ffs_descriptors()
    magic, length, flags = struct.unpack_from("<III", desc, 0)
    fs_n, hs_n, ss_n = struct.unpack_from("<III", desc, 12)
    if magic != 3 or length != len(desc) or flags != 7:
        raise SystemExit("bad descriptor head %s %s %s" % (magic, length, flags))
    if (fs_n, hs_n, ss_n) != (3, 3, 5):
        raise SystemExit("bad counts %s %s %s" % (fs_n, hs_n, ss_n))
    # First interface of the FS block: class FF, subclass 0x43, protocol 1.
    intf = desc[24:33]
    if intf[5] != 0xFF or intf[6] != 0x43 or intf[7] != 1:
        raise SystemExit("bad interface %s" % intf.hex())
    strings = ffs_strings()
    if struct.unpack_from("<I", strings, 0)[0] != 2:
        raise SystemExit("bad strings")
    print("ego_phone_link descriptors ok", len(desc), "bytes")


def _zlp(fd: int) -> None:
    libc = ctypes.CDLL(None)
    libc.write.argtypes = [ctypes.c_int, ctypes.c_void_p, ctypes.c_size_t]
    libc.write.restype = ctypes.c_ssize_t
    libc.write(fd, None, 0)


def _read_text(path: str) -> str:
    try:
        return Path(path).read_text(encoding="utf-8", errors="replace").strip()
    except OSError:
        return ""


def link_speed() -> str:
    return _read_text("/sys/class/udc/21500000.usb/current_speed") or "unknown"


def max_packet() -> int:
    speed = link_speed()
    if speed.startswith("super"):
        return 1024
    if speed == "high":
        return 512
    return 64


def ensure_sd() -> str:
    try:
        import ego_sd
        info = ego_sd.ensure()
        return str(info.get("mount") or "")
    except Exception:
        pass
    if os.path.ismount(str(SD_MP)):
        return str(SD_MP)
    SD_MP.mkdir(parents=True, exist_ok=True)
    for dev in ("/dev/mmcblk1p1", "/dev/mmcblk1"):
        if not os.path.exists(dev):
            continue
        if subprocess.call(["mount", dev, str(SD_MP)]) == 0 or os.path.ismount(str(SD_MP)):
            return str(SD_MP)
    return ""


def http_get(port: int, path: str, timeout: float = 2.5) -> bytes:
    sock = socket.create_connection(("127.0.0.1", port), timeout=timeout)
    sock.settimeout(timeout)
    try:
        sock.sendall(("GET %s HTTP/1.0\r\nHost: x\r\nConnection: close\r\n\r\n" % path).encode("ascii"))
        data = b""
        while True:
            chunk = sock.recv(65536)
            if not chunk:
                break
            data += chunk
            if len(data) > 4_000_000:
                break
    finally:
        sock.close()
    return data.split(b"\r\n\r\n", 1)[-1]


def http_post(path: str, body: str, timeout: float = 4.0) -> bytes:
    payload = body.encode("utf-8")
    sock = socket.create_connection(("127.0.0.1", 8081), timeout=timeout)
    sock.settimeout(timeout)
    head = (
        "POST %s HTTP/1.0\r\nHost: x\r\nContent-Type: application/x-www-form-urlencoded\r\nContent-Length: %d\r\nConnection: close\r\n\r\n"
        % (path, len(payload))
    ).encode("ascii")
    try:
        sock.sendall(head + payload)
        data = b""
        while True:
            chunk = sock.recv(65536)
            if not chunk:
                break
            data += chunk
            if len(data) > 1_000_000:
                break
    finally:
        sock.close()
    return data.split(b"\r\n\r\n", 1)[-1]


def _json_obj(raw: bytes) -> dict:
    try:
        value = json.loads(raw.decode("utf-8", "replace"))
    except (UnicodeError, json.JSONDecodeError):
        return {}
    return value if isinstance(value, dict) else {}


_PAGE_FIELDS = {
    "cfg": ("fps", "res", "rotate", "swap", "imu_hz", "view", "hdr", "depth_fps", "depth_color", "depth_acc", "depth_res", "depth_warn", "lang"),
    "ae": ("light", "exposure_ms", "again", "dgain", "gain", "iso", "auto"),
}


def _one_field(target: str, body: str) -> str:
    if "=" not in body or "&" in body or "\n" in body:
        return ""
    key, val = body.split("=", 1)
    if key not in _PAGE_FIELDS.get(target, ()):
        return ""
    if not val or len(val) > 32:
        return ""
    allowed = set("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789._-")
    if any(ch not in allowed for ch in val):
        return ""
    return key + "=" + val


def jpeg_eoi(blob: bytes) -> bytes:
    """The phone shows a preview only when the packet starts with FFD8 and ends with FFD9."""
    if not blob:
        return b""
    start = blob.find(b"\xff\xd8")
    if start < 0:
        return b""
    end = blob.rfind(b"\xff\xd9")
    if end < start:
        return b""
    return blob[start : end + 2]


def http_exchange(method: str, path: str, timeout: float = 30.0) -> dict:
    sock = socket.create_connection(("127.0.0.1", RECORD_HTTP), timeout=5)
    sock.settimeout(timeout)
    req = "%s %s HTTP/1.0\r\nHost: x\r\nContent-Length: 0\r\nConnection: close\r\n\r\n" % (method, path)
    try:
        sock.sendall(req.encode("ascii"))
        data = b""
        while True:
            chunk = sock.recv(65536)
            if not chunk:
                break
            data += chunk
            if len(data) > 1_000_000:
                break
    finally:
        sock.close()
    body = data.split(b"\r\n\r\n", 1)[-1]
    try:
        return json.loads(body.decode("utf-8", "replace"))
    except json.JSONDecodeError:
        return {"on": 0, "err": body[:240].decode("utf-8", "replace")}


class PhoneFunction:
    def __init__(self) -> None:
        self.ep0 = -1
        self.ep_in = -1
        self.ep_out = -1
        self.enabled = threading.Event()
        self.stop = threading.Event()
        self.out_q: queue.Queue[bytes] = queue.Queue(maxsize=256)
        self.writer: threading.Thread | None = None
        self.reader: threading.Thread | None = None
        self.forward: threading.Thread | None = None
        self.board: socket.socket | None = None
        self.buffer = False
        self.session_root = ""
        self.lock = threading.Lock()
        self.watch_stop = threading.Event()
        self.watch_thr: threading.Thread | None = None
        self.recording = False
        self.eyes = "both"
        self.last_preview = {}

    def ctrl(self, obj: dict) -> None:
        self.out_q.put(pack(T_CTRL, json.dumps(obj, separators=(",", ":")).encode()))

    def _write_blob(self, fd: int, blob: bytes, mps: int) -> None:
        view = memoryview(blob)
        # A write that fills a whole USB packet makes the host end the
        # transfer early and tears the JPEG (white band, broken depth).
        while len(view):
            n = os.write(fd, view[:15871])
            if n <= 0:
                raise OSError("short usb write")
            view = view[n:]
        if blob and len(blob) % mps == 0:
            _zlp(fd)

    def write_loop(self) -> None:
        # usb-write-retry: the first write often fails before the phone has a read waiting.
        mps = max_packet()
        while not self.stop.is_set() and self.enabled.is_set():
            try:
                blob = self.out_q.get(timeout=0.2)
            except queue.Empty:
                continue
            if self.ep_in < 0:
                break
            tries = 0
            while self.enabled.is_set() and self.ep_in >= 0:
                try:
                    self._write_blob(self.ep_in, blob, mps)
                    break
                except OSError as exc:
                    tries += 1
                    print("usb write retry", exc, flush=True)
                    if tries >= 8:
                        break
                    time.sleep(0.25)

    def read_loop(self) -> None:
        buf = b""
        while not self.stop.is_set() and self.enabled.is_set():
            fd = self.ep_out
            if fd < 0:
                break
            try:
                chunk = os.read(fd, 16384)
            except OSError:
                break
            if not chunk:
                break
            buf += chunk
            while len(buf) >= 12:
                if buf[:4] != b"EGOR":
                    cut = buf.find(b"EGOR", 1)
                    buf = b"" if cut < 0 else buf[cut:]
                    continue
                _ver, kind, flags, length = struct.unpack(">BBHI", buf[4:12])
                if length > 8_000_000:
                    buf = buf[4:]
                    continue
                if len(buf) < 12 + length:
                    break
                payload = buf[12 : 12 + length]
                buf = buf[12 + length :]
                if kind == T_CTRL:
                    self.on_ctrl(payload, flags)

    def on_ctrl(self, payload: bytes, _flags: int) -> None:
        try:
            msg = json.loads(payload.decode("utf-8"))
        except json.JSONDecodeError:
            self.ctrl({"t": "ack", "cmd": "", "ok": False, "error": "bad json"})
            return
        cmd = str(msg.get("cmd") or "")
        try:
            if cmd == "hello":
                self.ctrl(self.hello())
            elif cmd == "start":
                self.cmd_start(bool(msg.get("buffer")))
            elif cmd == "stop":
                self.cmd_stop()
            elif cmd == "list":
                self.cmd_list()
            elif cmd == "pull":
                self.cmd_pull(str(msg.get("session") or ""))
            elif cmd == "delete":
                self.cmd_delete(str(msg.get("session") or ""))
            elif cmd == "watch":
                self.cmd_watch(str(msg.get("eyes") or "both"))
            elif cmd == "page":
                self.cmd_page()
            elif cmd == "apply":
                self.cmd_apply(str(msg.get("target") or "cfg"), str(msg.get("body") or ""))
            else:
                self.ctrl({"t": "ack", "cmd": cmd, "ok": False, "error": "unknown"})
        except Exception as exc:
            self.ctrl({"t": "ack", "cmd": cmd, "ok": False, "error": str(exc)})

    def hello(self) -> dict:
        product = _read_text("/sys/kernel/config/usb_gadget/rockchip/strings/0x409/product")
        eyes = 0
        for dev in ("/dev/video24", "/dev/video32"):
            if os.path.exists(dev):
                eyes += 1
        card = bool(ensure_sd()) if os.path.exists("/dev/mmcblk1") or os.path.exists("/dev/mmcblk1p1") else False
        return {
            "t": "hello",
            "ok": True,
            "product": product or "CameVision",
            "speed": link_speed(),
            "sensors": eyes or 1,
            "imu": eyes or 1,
            "width": 1920,
            "height": 1200,
            "fps": 50,
            "codec": "hevc",
            "card": card,
            "protocol": 2,
            "layout": "episode",
        }

    def cmd_watch(self, eyes: str) -> None:
        if eyes not in ("left", "right", "both", "depth"):
            eyes = "both"
        self.eyes = eyes
        alive = self.watch_thr is not None and self.watch_thr.is_alive()
        if alive and not self.watch_stop.is_set():
            self.ctrl({"t": "ack", "cmd": "watch", "ok": True, "eyes": eyes})
            return
        if alive:
            self.watch_thr.join(timeout=1.5)
        if self.watch_thr is not None and self.watch_thr.is_alive():
            self.ctrl({"t": "ack", "cmd": "watch", "ok": True, "eyes": eyes})
            return
        self.watch_stop.clear()
        self.watch_thr = threading.Thread(target=self._watch, daemon=True)
        self.watch_thr.start()
        self.ctrl({"t": "ack", "cmd": "watch", "ok": True, "eyes": eyes})

    def cmd_page(self) -> None:
        cfg = _json_obj(http_get(8081, "/cfg", timeout=2))
        ae = _json_obj(http_get(8081, "/ae", timeout=2))
        self.ctrl({"t": "page", "cfg": cfg, "ae": ae})

    def cmd_apply(self, target: str, body: str) -> None:
        if target not in ("cfg", "ae"):
            target = "cfg"
        field = _one_field(target, body)
        if not field:
            self.ctrl({"t": "ack", "cmd": "apply", "ok": False, "error": "field"})
            return
        http_post("/" + target, field)
        self.cmd_page()

    def _offer(self, blob: bytes) -> None:
        try:
            self.out_q.put(blob, timeout=0.02)
        except queue.Full:
            pass

    def _read_preview(self, path: str) -> bytes:
        file_path = {PHONE_LEFT_JPG: PHONE_LEFT_JPG, PHONE_RIGHT_JPG: PHONE_RIGHT_JPG}.get(path, path)
        try:
            jpg = jpeg_eoi(Path(file_path).read_bytes())
        except OSError:
            jpg = b""
        if jpg:
            return jpg
        try:
            return jpeg_eoi(http_get(8081, "/phone/left.jpg" if "left" in path else "/phone/right.jpg", timeout=2.5))
        except OSError:
            return b""

    def _pull_preview(self, path: str, flags: int) -> None:
        file_for = {"/phone/left.jpg": PHONE_LEFT_JPG, "/phone/right.jpg": PHONE_RIGHT_JPG}.get(path, "")
        if file_for:
            jpg = self._read_preview(file_for)
        else:
            try:
                jpg = jpeg_eoi(http_get(8081, path, timeout=2.5))
            except OSError:
                return
        if not jpg or jpg == self.last_preview.get(flags):
            return
        try:
            self.out_q.put(pack(T_PREVIEW, jpg, flags), timeout=0.02)
        except queue.Full:
            return
        self.last_preview[flags] = jpg

    def _watch(self) -> None:
        """Scaled preview at 15 fps. Depth is sampled at 5 fps. Recording sends no pictures."""
        imu_seq = {"both": 0}
        while not self.watch_stop.is_set() and self.enabled.is_set():
            if self.recording:
                self._send_imu_stream(imu_seq)
                time.sleep(0.01)
                continue
            mode = getattr(self, "eyes", "both")
            t0 = time.monotonic()
            if mode == "depth":
                self._pull_preview("/phone/depth.jpg", 2)
            else:
                if mode in ("left", "both"):
                    self._pull_preview("/phone/left.jpg", 0)
                if mode in ("right", "both"):
                    self._pull_preview("/phone/right.jpg", 1)
            self._send_imu()
            spent = time.monotonic() - t0
            pause = (0.20 if mode == "depth" else PREVIEW_PERIOD) - spent
            if pause > 0:
                time.sleep(pause)

    def _send_imu_stream(self, seq: dict) -> None:
        try:
            raw = http_get(8083, "/pull?imu=both&seq=%d" % seq.get("both", 0), timeout=0.4)
        except OSError:
            return
        if not raw or raw[:1] != b"{":
            return
        try:
            body = json.loads(raw.decode("utf-8", "replace"))
        except json.JSONDecodeError:
            return
        seq["both"] = int(body.get("seq") or seq.get("both") or 0)
        left = body.get("imu0") or []
        right = body.get("imu1") or []
        n = min(len(left), len(right))
        lines_l = []
        lines_r = []
        for i in range(n):
            a, b = left[i], right[i]
            if int(a.get("timestamp_or_counter") or 0) != int(b.get("timestamp_or_counter") or 0):
                continue
            lines_l.append(json.dumps(a, separators=(",", ":")))
            lines_r.append(json.dumps(b, separators=(",", ":")))
        if not lines_l:
            return
        self._offer(pack(T_IMUL, ("\n".join(lines_l) + "\n").encode()))
        self._offer(pack(T_IMUR, ("\n".join(lines_r) + "\n").encode()))

    def _send_imu(self) -> None:
        try:
            raw = http_get(8083, "/", timeout=0.6)
            if raw[:1] != b"{":
                return
            imu = json.loads(raw.decode("utf-8", "replace"))
            slim = {
                "t": "imu",
                "iso": imu.get("t_iso") or "",
                "mono_ns": imu.get("t_mono_ns") or 0,
                "odr_hz": imu.get("odr_hz") or 0,
                "imu0": imu.get("imu0") or {},
                "imu1": imu.get("imu1") or {},
            }
            self._offer(pack(T_CTRL, json.dumps(slim, separators=(",", ":")).encode()))
        except (OSError, json.JSONDecodeError):
            pass

    def _drop_preview(self) -> None:
        kept = []
        while True:
            try:
                blob = self.out_q.get_nowait()
            except queue.Empty:
                break
            if len(blob) >= 6 and blob[:4] == b"EGOR" and blob[5] == T_PREVIEW:
                continue
            kept.append(blob)
        for blob in kept:
            try:
                self.out_q.put_nowait(blob)
            except queue.Full:
                break

    def cmd_start(self, use_card: bool) -> None:
        self.recording = True
        self._drop_preview()
        root = ""
        if use_card:
            mp = ensure_sd()
            if not mp:
                self.recording = False
                self.ctrl({"t": "ack", "cmd": "start", "ok": False, "error": "no card"})
                return
            root = str(Path(mp) / "My Recordings")
            Path(root).mkdir(parents=True, exist_ok=True)
        self.buffer = use_card
        self.session_root = root
        self._stop_forward()
        path = "/record/phone/start-sd" if root else "/record/phone/start"
        box: dict = {}

        def connect() -> None:
            t0 = time.time()
            while time.time() - t0 < 25 and not self.stop.is_set():
                try:
                    sock = socket.create_connection(("127.0.0.1", RECORD_TCP), timeout=1)
                except OSError:
                    time.sleep(0.05)
                    continue
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                box["sock"] = sock
                self.board = sock
                self.forward = threading.Thread(target=self._pump, args=(sock,), daemon=True)
                self.forward.start()
                return

        threading.Thread(target=connect, daemon=True).start()
        try:
            body = http_exchange("POST", path, timeout=30)
        except OSError as exc:
            self.recording = False
            self.ctrl({"t": "ack", "cmd": "start", "ok": False, "error": str(exc)})
            return
        ok = not body.get("err") and int(body.get("on") or 0) == 1
        if not ok:
            self.recording = False
        self.ctrl({
            "t": "ack",
            "cmd": "start",
            "ok": bool(ok),
            "error": body.get("err") or "",
            "session": body.get("session_id") or "",
            "buffer": use_card,
            "path": body.get("path") or "",
        })

    def _pump(self, sock: socket.socket) -> None:
        """Forward whole EGOR frames so a control packet is never split into one."""
        buf = b""
        try:
            while not self.stop.is_set() and self.enabled.is_set():
                chunk = sock.recv(65536)
                if not chunk:
                    break
                buf += chunk
                while len(buf) >= 12:
                    if buf[:4] != b"EGOR":
                        cut = buf.find(b"EGOR", 1)
                        buf = b"" if cut < 0 else buf[cut:]
                        continue
                    _ver, _kind, _flags, length = struct.unpack(">BBHI", buf[4:12])
                    if length > 8_000_000:
                        buf = buf[4:]
                        continue
                    if len(buf) < 12 + length:
                        break
                    self.out_q.put(buf[: 12 + length])
                    buf = buf[12 + length :]
        except OSError:
            pass
        finally:
            try:
                sock.close()
            except OSError:
                pass

    def _stop_forward(self) -> None:
        sock = self.board
        self.board = None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass

    def cmd_stop(self) -> None:
        try:
            body = http_exchange("POST", "/record/phone/stop", timeout=70)
        except OSError as exc:
            body = {"err": str(exc)}
        thr = self.forward
        if thr is not None:
            thr.join(timeout=45)
        self._stop_forward()
        root = str(body.get("path") or "")
        if self.buffer and root:
            try:
                from ego_mp4 import mux_episode

                mux_episode(Path(root))
            except Exception as exc:
                print("mux", exc, flush=True)
        self.ctrl({
            "t": "ack",
            "cmd": "stop",
            "ok": not body.get("err"),
            "error": body.get("err") or "",
            "session": body.get("session_id") or "",
            "path": root,
            "buffer": self.buffer,
        })
        self.recording = False

    def recordings(self) -> Path | None:
        mp = ensure_sd()
        if not mp:
            return None
        return Path(mp) / "My Recordings"

    def cmd_list(self) -> None:
        root = self.recordings()
        items = []
        if root is not None and root.is_dir():
            for child in sorted(root.iterdir()):
                man = child / "episode" / "manifest.json"
                if not man.is_file():
                    continue
                items.append({
                    "id": child.name,
                    "bytes": sum(p.stat().st_size for p in child.rglob("*") if p.is_file()),
                })
        self.ctrl({"t": "sessions", "items": items})

    def cmd_pull(self, session: str) -> None:
        root = self.recordings()
        if root is None:
            self.ctrl({"t": "ack", "cmd": "pull", "ok": False, "error": "no card"})
            return
        folder = (root / session).resolve()
        if root.resolve() not in folder.parents and folder != root.resolve():
            self.ctrl({"t": "ack", "cmd": "pull", "ok": False, "error": "bad session"})
            return
        if not folder.is_dir():
            self.ctrl({"t": "ack", "cmd": "pull", "ok": False, "error": "missing"})
            return
        files = [p for p in sorted(folder.rglob("*")) if p.is_file()]
        self.ctrl({"t": "pull", "session": session, "files": len(files)})
        step = 256 * 1024
        for path in files:
            rel = path.relative_to(folder).as_posix()
            size = path.stat().st_size
            self.ctrl({
                "t": "file",
                "session": session,
                "path": rel,
                "bytes": size,
            })
            if size == 0:
                self.out_q.put(pack(T_FILE, b"", 1))
                continue
            with path.open("rb") as fh:
                while True:
                    chunk = fh.read(step)
                    if not chunk:
                        break
                    last = 1 if fh.tell() >= size else 0
                    self.out_q.put(pack(T_FILE, chunk, last))
        self.ctrl({"t": "pull_done", "session": session, "ok": True})

    def cmd_delete(self, session: str) -> None:
        root = self.recordings()
        if root is None:
            self.ctrl({"t": "ack", "cmd": "delete", "ok": False, "error": "no card"})
            return
        folder = (root / session).resolve()
        if root.resolve() not in folder.parents:
            self.ctrl({"t": "ack", "cmd": "delete", "ok": False, "error": "bad session"})
            return
        if folder.is_dir():
            shutil.rmtree(folder)
        self.ctrl({"t": "ack", "cmd": "delete", "ok": True, "session": session})

    def on_enable(self) -> None:
        self.close_eps()
        try:
            self.ep_in = os.open(str(FFS / "ep1"), os.O_RDWR)
            self.ep_out = os.open(str(FFS / "ep2"), os.O_RDWR)
        except OSError as exc:
            print("eps", exc, flush=True)
            return
        self.enabled.set()
        self.writer = threading.Thread(target=self.write_loop, daemon=True)
        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        self.writer.start()
        self.reader.start()
        print("phone function enabled", link_speed(), flush=True)
        self.cmd_watch("both")

    def on_disable(self) -> None:
        self.watch_stop.set()
        self.enabled.clear()
        self.close_eps()
        self._stop_forward()
        print("phone function disabled", flush=True)

    def close_eps(self) -> None:
        for fd in (self.ep_in, self.ep_out):
            if fd >= 0:
                try:
                    os.close(fd)
                except OSError:
                    pass
        self.ep_in = -1
        self.ep_out = -1

    def handle_setup(self, raw: bytes) -> None:
        if len(raw) < 8:
            return
        bm, _req, _val, _idx, length = struct.unpack_from("<BBHHH", raw, 0)
        if bm & 0x80:
            try:
                _zlp(self.ep0)
            except OSError:
                pass
        elif length:
            try:
                os.read(self.ep0, length)
            except OSError:
                pass

    def ep0_loop(self) -> None:
        while not self.stop.is_set():
            try:
                data = os.read(self.ep0, 12 * 8)
            except OSError:
                break
            if not data:
                break
            for off in range(0, len(data) - 11, 12):
                ev = data[off : off + 12]
                kind = ev[8]
                if kind == FUNCTIONFS_ENABLE:
                    self.on_enable()
                elif kind in (FUNCTIONFS_DISABLE, FUNCTIONFS_UNBIND):
                    self.on_disable()
                elif kind == FUNCTIONFS_SETUP:
                    self.handle_setup(ev[:8])
                elif kind == FUNCTIONFS_BIND:
                    print("phone function bind", flush=True)

    def serve(self) -> None:
        FFS.mkdir(parents=True, exist_ok=True)
        self.ep0 = os.open(str(FFS / "ep0"), os.O_RDWR)
        os.write(self.ep0, ffs_descriptors())
        os.write(self.ep0, ffs_strings())
        READY.write_text("ok\n", encoding="ascii")
        print("descriptors ready", flush=True)
        try:
            self.ep0_loop()
        finally:
            self.stop.set()
            self.on_disable()
            try:
                os.close(self.ep0)
            except OSError:
                pass
            READY.unlink(missing_ok=True)


def main() -> None:
    if len(sys.argv) > 1 and sys.argv[1] == "--check":
        _check()
        return
    if len(sys.argv) > 1 and sys.argv[1] == "ffs":
        PhoneFunction().serve()
        return
    _check()


if __name__ == "__main__":
    main()
