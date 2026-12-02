#!/usr/bin/env python3
"""Windows session writer for CameVision Ego recordings.

Listens on 127.0.0.1:8091. The board connects through `adb reverse`.
Writes My Recordings/<session_id>/episode and synced/.
"""
from __future__ import annotations

import hashlib
import json
import os
import shutil
import socket
import struct
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cv_ego_paths import adb_exe, repo_root  # noqa: E402

ROOT = repo_root()
OUT = ROOT / "My Recordings"
PORT = 8091
HTTP_PORT = 8093
HEADER = 8  # ver u8, type u8, flags u16, length u32
LAST = {"session_id": "", "path": "", "err": ""}
BUSY = threading.Event()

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


def _box(tag: bytes, payload: bytes) -> bytes:
    return struct.pack(">I", 8 + len(payload)) + tag + payload


def _iter_nals(buf: bytes):
    i = 0
    n = len(buf)
    starts = []
    while i < n - 3:
        if buf[i : i + 4] == b"\x00\x00\x00\x01":
            starts.append(i)
            i += 4
            continue
        if buf[i : i + 3] == b"\x00\x00\x01":
            starts.append(i)
            i += 3
            continue
        i += 1
    for a, b in zip(starts, starts[1:] + [n]):
        sc = 4 if buf[a : a + 4] == b"\x00\x00\x00\x01" else 3
        nal = buf[a + sc : b]
        if nal:
            yield nal


def _rbsp(nal: bytes) -> bytes:
    src = nal[2:] if len(nal) > 2 else nal
    out = bytearray()
    i = 0
    while i < len(src):
        if i + 2 < len(src) and src[i] == 0 and src[i + 1] == 0 and src[i + 2] == 3:
            out.extend(b"\x00\x00")
            i += 3
            continue
        out.append(src[i])
        i += 1
    return bytes(out)


def _avcc(sps: bytes, pps: bytes) -> bytes:
    return (
        b"\x01"
        + sps[1:4]
        + b"\xff\xe1"
        + struct.pack(">H", len(sps))
        + sps
        + b"\x01"
        + struct.pack(">H", len(pps))
        + pps
    )


def _hvcc(vps: bytes, sps: bytes, pps: bytes) -> bytes:
    def array(nal_type: int, nals: list[bytes]) -> bytes:
        body = struct.pack(">BH", nal_type | 0x80, len(nals))
        for n in nals:
            body += struct.pack(">H", len(n)) + n
        return body

    ptl = b"\x00" * 12
    rbsp = _rbsp(sps)
    if len(rbsp) >= 13:
        ptl = rbsp[1:13]
    blob = b"\x01" + ptl
    blob += b"\xf0\x00\xfc\xfd\xf8\xf8"
    blob += b"\x00\x00"
    blob += b"\x4f"
    blob += b"\x03"
    blob += array(32, [vps]) + array(33, [sps]) + array(34, [pps])
    return blob


def _jpeg_samples(raw: bytes) -> list[bytes]:
    samples: list[bytes] = []
    i = 0
    n = len(raw)
    while i + 1 < n:
        if raw[i] == 0xFF and raw[i + 1] == 0xD8:
            j = raw.find(b"\xff\xd9", i + 2)
            if j < 0:
                break
            samples.append(raw[i : j + 2])
            i = j + 2
        else:
            i += 1
    return samples


def fps_from_timestamps(path: Path, fallback: float) -> float:
    times = []
    if not path.is_file():
        return fallback
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = line.strip()
        if not line:
            continue
        try:
            rec = json.loads(line)
        except json.JSONDecodeError:
            continue
        t = rec.get("timestamp_or_counter")
        if t is not None:
            times.append(int(t))
    if len(times) < 2:
        return fallback
    span = (times[-1] - times[0]) / 1_000_000_000.0
    if span > 0.05:
        return max(1.0, min(60.0, (len(times) - 1) / span))
    dts = [times[i + 1] - times[i] for i in range(len(times) - 1)]
    dts = [d for d in dts if d > 1_000_000]
    if not dts:
        return fallback
    dts.sort()
    med = dts[len(dts) // 2]
    tight = [d for d in dts if d < med * 2.5] or dts
    avg = sum(tight) / float(len(tight))
    return max(1.0, min(60.0, 1_000_000_000.0 / avg))


def frame_times(path: Path) -> list[int]:
    times = []
    if not path.is_file():
        return times
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = line.strip()
        if not line:
            continue
        try:
            rec = json.loads(line)
        except json.JSONDecodeError:
            continue
        t = rec.get("timestamp_or_counter")
        if t is None:
            t = rec.get("pts")
        if t is not None:
            times.append(int(t))
    return times


def _sample_timing(nsamples: int, fps: float, times: list[int] | None):
    """Per-frame durations from capture time. The file lasts as long as the capture."""
    timescale = 90_000
    use = [int(t) for t in (times or [])]
    nominal = max(1, int(round(1_000_000_000 / max(1.0, fps))))
    chosen: list[int] | None = None
    if nsamples >= 2 and len(use) >= nsamples:
        chosen = use[:nsamples]
    elif nsamples >= 2 and len(use) >= 2 and use[-1] > use[0]:
        step_ns = max(1, int(round((use[-1] - use[0]) / (nsamples - 1))))
        chosen = [use[0] + step_ns * i for i in range(nsamples)]
    if chosen is not None:
        deltas = []
        for i in range(nsamples - 1):
            dt = chosen[i + 1] - chosen[i]
            if dt <= 0:
                dt = nominal
            deltas.append(max(1, int(round(dt * timescale / 1_000_000_000))))
        deltas.append(deltas[-1])
        entries: list[list[int]] = []
        for delta in deltas:
            if entries and entries[-1][1] == delta:
                entries[-1][0] += 1
            else:
                entries.append([1, delta])
        duration = sum(count * delta for count, delta in entries)
        body = struct.pack(">II", 0, len(entries))
        for count, delta in entries:
            body += struct.pack(">II", count, delta)
        return timescale, duration, body
    step = max(1, int(round(timescale / max(1.0, fps))))
    duration = step * nsamples
    body = struct.pack(">III", 0, 1, nsamples) + struct.pack(">I", step)
    return timescale, duration, body


def _jpeg_size(jpg: bytes) -> tuple[int, int]:
    i = 2
    n = len(jpg)
    while i + 9 < n:
        if jpg[i] != 0xFF:
            i += 1
            continue
        mark = jpg[i + 1]
        if mark in (0xC0, 0xC1, 0xC2):
            h = int.from_bytes(jpg[i + 5 : i + 7], "big")
            w = int.from_bytes(jpg[i + 7 : i + 9], "big")
            return w, h
        if mark == 0xD8 or mark == 0xD9:
            i += 2
            continue
        if i + 4 > n:
            break
        seg = int.from_bytes(jpg[i + 2 : i + 4], "big")
        if seg < 2:
            break
        i += 2 + seg
    return 0, 0


def _present_jpegs(samples: list[bytes], w: int, h: int, rot: int) -> list[bytes]:
    """Bake the page turn into the pixels and match the selected size. The file matrix stays identity."""
    rot = int(rot) % 360
    if samples and rot == 0 and _jpeg_size(samples[0]) == (int(w), int(h)):
        return samples
    import cv2
    import numpy as np

    turns = {
        90: cv2.ROTATE_90_CLOCKWISE,
        180: cv2.ROTATE_180,
        270: cv2.ROTATE_90_COUNTERCLOCKWISE,
    }
    out: list[bytes] = []
    for jpg in samples:
        img = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            continue
        code = turns.get(rot)
        if code is not None:
            img = cv2.rotate(img, code)
        if img.shape[1] != int(w) or img.shape[0] != int(h):
            img = cv2.resize(img, (int(w), int(h)), interpolation=cv2.INTER_AREA)
        ok, enc = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
        if ok:
            out.append(bytes(enc))
    return out


def write_mp4(src: Path, dest: Path, codec: str, w: int, h: int, fps: float, times: list[int] | None = None, rot: int = 0) -> None:
    raw = src.read_bytes()
    if codec == "mjpeg":
        samples = _present_jpegs(_jpeg_samples(raw), w, h, rot)
        keys = [1] * len(samples)
        if not samples:
            raise RuntimeError("no jpeg frames in %s" % src.name)
        is_hevc = False
        extra = b""
        fmt = b"jpeg"
    else:
        vps = sps = pps = b""
        samples = []
        keys = []
        pending = b""
        pending_key = 0
        is_hevc = codec == "hevc"

        def flush() -> None:
            nonlocal pending, pending_key
            if pending:
                samples.append(pending)
                keys.append(pending_key)
            pending = b""
            pending_key = 0

        for nal in _iter_nals(raw):
            if is_hevc:
                ntype = (nal[0] >> 1) & 0x3F
                if ntype == 32:
                    vps = nal
                    continue
                if ntype == 33:
                    sps = nal
                    continue
                if ntype == 34:
                    pps = nal
                    continue
                if ntype == 35:
                    flush()
                    continue
                if ntype < 32:
                    flush()
                    pending = struct.pack(">I", len(nal)) + nal
                    pending_key = 1 if ntype in (19, 20, 21) else 0
                else:
                    pending += struct.pack(">I", len(nal)) + nal
            else:
                ntype = nal[0] & 0x1F
                if ntype == 7:
                    sps = nal
                    continue
                if ntype == 8:
                    pps = nal
                    continue
                if ntype == 9:
                    flush()
                    continue
                if ntype in (1, 5):
                    flush()
                    pending = struct.pack(">I", len(nal)) + nal
                    pending_key = 1 if ntype == 5 else 0
                else:
                    pending += struct.pack(">I", len(nal)) + nal
        flush()
        if not samples or not sps or not pps or (is_hevc and not vps):
            raise RuntimeError("no complete %s bitstream in %s" % (codec, src.name))
        if is_hevc:
            extra = _box(b"hvcC", _hvcc(vps, sps, pps))
            fmt = b"hvc1"
        else:
            extra = _box(b"avcC", _avcc(sps, pps))
            fmt = b"avc1"

    timescale, duration, stts_body = _sample_timing(len(samples), fps, times)
    # nclx: BT.709 full range (RKAIQ HD). Matches the encoder prep:range=2.
    colr = _box(b"colr", b"nclx" + struct.pack(">HHH", 1, 1, 1) + b"\x80")
    extra = extra + colr
    name = b"\x0cCameVision\x00"
    name = name + b"\x00" * (32 - len(name))
    visual = (
        b"\x00" * 6
        + struct.pack(">H", 1)
        + struct.pack(">HH", 0, 0)
        + b"\x00" * 12
        + struct.pack(">HH", w, h)
        + struct.pack(">I", 0x00480000) * 2
        + struct.pack(">I", 0)
        + struct.pack(">H", 1)
        + name
        + struct.pack(">H", 0x0018)
        + struct.pack(">h", -1)
        + extra
    )
    stsd = _box(b"stsd", struct.pack(">II", 0, 1) + _box(fmt, visual))
    stts = _box(b"stts", stts_body)
    stss_idx = [i + 1 for i, k in enumerate(keys) if k]
    if not stss_idx:
        stss_idx = [1]
    stss = _box(
        b"stss",
        struct.pack(">II", 0, len(stss_idx)) + b"".join(struct.pack(">I", i) for i in stss_idx),
    )
    stsc = _box(b"stsc", struct.pack(">III", 0, 1, 1) + struct.pack(">II", len(samples), 1))
    stsz = _box(
        b"stsz",
        struct.pack(">III", 0, 0, len(samples))
        + b"".join(struct.pack(">I", len(s)) for s in samples),
    )
    stco = _box(b"stco", struct.pack(">III", 0, 1, 0))
    stbl = _box(b"stbl", stsd + stts + stss + stsc + stsz + stco)
    minf = _box(
        b"minf",
        _box(b"vmhd", struct.pack(">HH", 1, 0) + b"\x00" * 6)
        + _box(b"dinf", _box(b"dref", struct.pack(">II", 0, 1) + _box(b"url ", struct.pack(">I", 1))))
        + stbl,
    )
    mdhd = _box(
        b"mdhd",
        struct.pack(">I", 0)
        + struct.pack(">II", 0, 0)
        + struct.pack(">I", timescale)
        + struct.pack(">I", duration)
        + struct.pack(">HH", 0x55C4, 0),
    )
    hdlr = _box(b"hdlr", struct.pack(">I", 0) + b"\x00" * 4 + b"vide" + b"\x00" * 12 + b"VideoHandler\x00")
    mdia = _box(b"mdia", mdhd + hdlr + minf)
    tkhd = _box(
        b"tkhd",
        struct.pack(">I", 0x00000007)
        + struct.pack(">II", 0, 0)
        + struct.pack(">I", 1)
        + struct.pack(">I", 0)
        + struct.pack(">I", duration)
        + struct.pack(">II", 0, 0)
        + struct.pack(">HH", 0, 0)
        + struct.pack(">H", 0)
        + struct.pack(">H", 0)
        + struct.pack(
            ">9I",
            0x00010000, 0, 0,
            0, 0x00010000, 0,
            0, 0, 0x40000000,
        )
        + struct.pack(">I", w << 16)
        + struct.pack(">I", h << 16),
    )
    trak = _box(b"trak", tkhd + mdia)
    mvhd = _box(
        b"mvhd",
        struct.pack(">I", 0)
        + struct.pack(">II", 0, 0)
        + struct.pack(">I", timescale)
        + struct.pack(">I", duration)
        + struct.pack(">I", 0x00010000)
        + struct.pack(">H", 0x0100)
        + struct.pack(">H", 0)
        + struct.pack(">II", 0, 0)
        + struct.pack(">9I", 0x10000, 0, 0, 0, 0x10000, 0, 0, 0, 0x40000000)
        + struct.pack(">IIIIII", 0, 0, 0, 0, 0, 0)
        + struct.pack(">I", 2),
    )
    ftyp = _box(b"ftyp", b"isom" + struct.pack(">I", 0x200) + b"isomiso2mp41")
    moov = _box(b"moov", mvhd + trak)
    chunk_off = len(ftyp) + len(moov) + 8
    stco = _box(b"stco", struct.pack(">III", 0, 1, chunk_off))
    stbl = _box(b"stbl", stsd + stts + stss + stsc + stsz + stco)
    minf = _box(
        b"minf",
        _box(b"vmhd", struct.pack(">HH", 1, 0) + b"\x00" * 6)
        + _box(b"dinf", _box(b"dref", struct.pack(">II", 0, 1) + _box(b"url ", struct.pack(">I", 1))))
        + stbl,
    )
    mdia = _box(b"mdia", mdhd + hdlr + minf)
    trak = _box(b"trak", tkhd + mdia)
    moov = _box(b"moov", mvhd + trak)
    mdat_payload = b"".join(samples)
    mdat = struct.pack(">I", 8 + len(mdat_payload)) + b"mdat" + mdat_payload
    dest.write_bytes(ftyp + moov + mdat)


class Session:
    def __init__(self, root: Path) -> None:
        self.root = root
        self.ep = root / "episode"
        self.sy = root / "synced"
        self.ep.mkdir(parents=True, exist_ok=True)
        self.sy.mkdir(parents=True, exist_ok=True)
        self.manifest: dict = {}
        self.files = {
            T_TSLEFT: (self.ep / "cam_left.timestamps.jsonl").open("ab"),
            T_TSRIGHT: (self.ep / "cam_right.timestamps.jsonl").open("ab"),
            T_IMUL: (self.ep / "imu_left.jsonl").open("ab"),
            T_IMUR: (self.ep / "imu_right.jsonl").open("ab"),
            T_LOG: (self.ep / "session.log").open("ab"),
        }
        self.raw = {
            "left": (self.ep / "cam_left.annexb").open("ab"),
            "right": (self.ep / "cam_right.annexb").open("ab"),
        }
        self.codec = "hevc"
        self.fps = 30
        self.t0 = time.time()
        self.got = {"left": 0, "right": 0}
        self.expect: dict = {}
        self.complete = False

    def set_manifest(self, data: dict) -> None:
        self.manifest = data
        self.codec = (data.get("video") or {}).get("codec") or "hevc"
        self.fps = int((data.get("video") or {}).get("fps_target") or 60)
        self._write_json(self.ep / "manifest.json", data)
        try:
            os.fsync(self.files[T_LOG].fileno())
        except Exception:
            pass

    def write_sync(self, data: dict) -> None:
        self._write_json(self.ep / "sync_point.json", data)

    def video(self, side: str, blob: bytes) -> None:
        fh = self.raw[side]
        fh.write(blob)
        fh.flush()
        self.got[side] += 1

    def set_complete(self, status: dict) -> None:
        self.complete = True
        frames = status.get("frames")
        if isinstance(frames, dict):
            self.expect = {k: int(v or 0) for k, v in frames.items() if k in ("left", "right")}

    def _stream_short(self) -> bool:
        if not self.complete:
            return True
        return any(self.got.get(side, 0) < n for side, n in self.expect.items())

    def line(self, kind: int, payload: bytes) -> None:
        fh = self.files.get(kind)
        if fh is not None:
            fh.write(payload)

    def _pull_board_copy(self) -> None:
        """Copy the camera's picture files when they are the ones that hold the frames."""
        remote = "/tmp/ego-pc-rec/episode"
        adb = adb_exe()
        serial = ""
        try:
            listed = subprocess.run([adb, "devices"], capture_output=True, text=True, timeout=8)
            for line in (listed.stdout or "").splitlines():
                parts = line.split()
                if len(parts) >= 2 and parts[1] == "device":
                    serial = parts[0]
                    break
        except (OSError, subprocess.TimeoutExpired):
            serial = ""
        for name in (
            "cam_left.annexb",
            "cam_right.annexb",
            "cam_left.timestamps.jsonl",
            "cam_right.timestamps.jsonl",
            "imu_left.jsonl",
            "imu_right.jsonl",
            "manifest.json",
            "sync_point.json",
        ):
            dest = self.ep / name
            tmp = self.ep / (name + ".board")
            cmd = [adb]
            if serial:
                cmd += ["-s", serial]
            cmd += ["pull", "%s/%s" % (remote, name), str(tmp)]
            try:
                subprocess.run(cmd, timeout=1800, capture_output=True, check=False)
            except (OSError, subprocess.TimeoutExpired) as exc:
                print("pull", name, exc, flush=True)
                continue
            got = tmp.stat().st_size if tmp.is_file() else 0
            have = dest.stat().st_size if dest.is_file() else 0
            if got > have and got > 32:
                os.replace(tmp, dest)
            elif tmp.is_file():
                tmp.unlink()
        self._drop_board_copy(adb, serial)

    @staticmethod
    def _drop_board_copy(adb: str = "", serial: str = "") -> None:
        """The camera's copy of the take sits in its RAM. Free it."""
        cmd = [adb or adb_exe()]
        if serial:
            cmd += ["-s", serial]
        cmd += ["shell", "rm", "-rf", "/tmp/ego-pc-rec"]
        try:
            subprocess.run(cmd, timeout=60, capture_output=True, check=False)
        except (OSError, subprocess.TimeoutExpired):
            pass

    def _stream_has_pictures(self) -> bool:
        for side in ("left", "right"):
            raw = self.ep / ("cam_%s.annexb" % side)
            if raw.is_file() and raw.stat().st_size > 32:
                return True
        return False

    def finish(self) -> None:
        for fh in list(self.files.values()) + list(self.raw.values()):
            try:
                fh.flush()
                os.fsync(fh.fileno())
                fh.close()
            except Exception:
                pass
        # The pictures are already in the annexb files. Pulling the board
        # copy first left the page on Saving and the folder without a movie.
        if not self._stream_has_pictures() or self._stream_short():
            print("pull board copy, got %s of %s" % (self.got, self.expect or "?"), flush=True)
            self._pull_board_copy()
        else:
            self._drop_board_copy()
        man = self.ep / "manifest.json"
        if man.is_file():
            try:
                self.manifest = json.loads(man.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                pass
        self._remux()
        self._build_sync()
        self._complete_manifest()

    def _write_json(self, path: Path, data: dict) -> None:
        tmp = path.with_suffix(path.suffix + ".tmp")
        tmp.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
        os.replace(tmp, path)

    def _sha(self, path: Path) -> dict:
        if not path.is_file():
            return {"path": path.name, "bytes": 0, "sha256": ""}
        h = hashlib.sha256()
        n = 0
        with path.open("rb") as fh:
            while True:
                chunk = fh.read(1 << 20)
                if not chunk:
                    break
                n += len(chunk)
                h.update(chunk)
        return {"path": path.name, "bytes": n, "sha256": h.hexdigest()}

    def _build_sync(self) -> None:
        def load(path: Path) -> list[dict]:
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
        map_path = self.sy / "frame_map.jsonl"
        with map_path.open("w", encoding="utf-8") as fh:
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
        self._write_json(self.sy / "sync_report.json", report)

    def _remux(self) -> None:
        vid = self.manifest.get("video") or {}
        codec = (vid.get("codec") or self.codec or "hevc")
        w = int(vid.get("width") or 1920)
        h = int(vid.get("height") or 1200)
        for side, name in (("left", "cam_left.mp4"), ("right", "cam_right.mp4")):
            raw = self.ep / ("cam_%s.annexb" % side)
            mp4 = self.ep / name
            ts = self.ep / ("cam_%s.timestamps.jsonl" % side)
            if not raw.is_file() or raw.stat().st_size < 32:
                continue
            fps = fps_from_timestamps(ts, float(vid.get("fps_target") or self.fps or 15))
            # The camera already turned the picture. Packing the JPEGs is enough.
            rot = 0 if int(vid.get("turn_baked") or 0) else int(vid.get("rotate_deg") or 0)
            try:
                write_mp4(raw, mp4, codec, w, h, fps, frame_times(ts), rot)
                print("mp4", mp4, "fps", round(fps, 2), flush=True)
            except Exception as exc:
                print("mp4 fail", mp4.name, exc, flush=True)

    def _complete_manifest(self) -> None:
        files = []
        for p in sorted(self.ep.iterdir()):
            if p.is_file() and p.suffix != ".tmp":
                files.append(self._sha(p))
        self.manifest["session_complete"] = True
        self.manifest["files"] = files
        self.manifest["closed_unix"] = time.time()
        self._write_json(self.ep / "manifest.json", self.manifest)


def recv_exact(conn: socket.socket, n: int) -> bytes:
    buf = b""
    while len(buf) < n:
        chunk = conn.recv(n - len(buf))
        if not chunk:
            raise EOFError
        buf += chunk
    return buf


def handle(conn: socket.socket, prefix: bytes = b"") -> None:
    sess: Session | None = None
    sid = ""
    leftover = prefix
    def recvn(n: int) -> bytes:
        nonlocal leftover
        out = b""
        if leftover:
            take = leftover[:n]
            leftover = leftover[n:]
            out += take
            n -= len(take)
        if n:
            out += recv_exact(conn, n)
        return out
    try:
        while True:
            mag = recvn(4)
            if mag != b"EGOR":
                raise RuntimeError("bad magic")
            ver, kind, _flags, length = struct.unpack(">BBHI", recvn(HEADER))
            payload = recvn(length) if length else b""
            if kind == T_SID:
                sid = payload.decode("utf-8", "replace").strip() or time.strftime("session_%Y%m%d_%H%M%S")
                dest = OUT / sid
                n = 1
                while dest.exists():
                    dest = OUT / ("%s_%d" % (sid, n))
                    n += 1
                sess = Session(dest)
                LAST["session_id"] = sid
                LAST["path"] = str(dest)
                try:
                    (OUT / "LAST.txt").write_text(str(dest), encoding="utf-8")
                except OSError:
                    pass
                print("session", dest, flush=True)
                continue
            if sess is None:
                continue
            if kind == T_MANIFEST:
                sess.set_manifest(json.loads(payload.decode()))
            elif kind == T_SYNC:
                sess.write_sync(json.loads(payload.decode()))
            elif kind == T_VLEFT:
                sess.video("left", payload)
            elif kind == T_VRIGHT:
                sess.video("right", payload)
            elif kind in (T_TSLEFT, T_TSRIGHT, T_IMUL, T_IMUR, T_LOG):
                sess.line(kind, payload)
            elif kind == T_COMPLETE:
                try:
                    sess.set_complete(json.loads(payload.decode()))
                except (ValueError, UnicodeDecodeError):
                    sess.complete = True
                print("complete", sid, flush=True)
                break
    except Exception as exc:
        print("recv end", type(exc).__name__, exc, flush=True)
    finally:
        if sess is not None:
            sess.finish()
            print("closed", sess.root, flush=True)
        try:
            conn.close()
        except Exception:
            pass


def ensure_forward() -> None:
    """The camera listens on 8091. This PC reaches it as 127.0.0.1:8092."""
    try:
        subprocess.run(
            [adb_exe(), "forward", "tcp:8092", "tcp:8091"],
            timeout=8,
            capture_output=True,
        )
    except (OSError, subprocess.TimeoutExpired):
        pass


_ip_cache = {"at": 0.0, "ip": ""}


def camera_ip() -> str:
    """LAN address of the camera. The picture stream is too big for the USB forward."""
    now = time.time()
    if now - float(_ip_cache["at"]) < 3.0:
        return str(_ip_cache["ip"])
    ip = ""
    try:
        import urllib.request
        with urllib.request.urlopen("http://127.0.0.1:8081/cfg", timeout=1.2) as resp:
            data = json.loads(resp.read().decode())
        cand = str(data.get("wifi_ip") or "").strip()
        if cand.count(".") == 3 and cand != "0.0.0.0":
            ip = cand
    except Exception:
        ip = ""
    _ip_cache["at"] = now
    _ip_cache["ip"] = ip
    return ip


def open_record_socket(timeout_connect: float):
    ip = camera_ip()
    if ip:
        got = _open_feed(ip, timeout_connect)
        if got is False:
            return None, ""
        if got is not None:
            return got, "wifi"
    ensure_forward()
    try:
        conn = socket.create_connection(("127.0.0.1", 8092), timeout=timeout_connect)
        return conn, "adb"
    except OSError:
        return None, ""


def _open_feed(ip: str, timeout_connect: float):
    """Picture stream on the same port as the page. That port is open on Wi-Fi.

    Returns the socket, False when the camera answered that it is not recording,
    or None when Wi-Fi could not be used.
    """
    try:
        conn = socket.create_connection((ip, 8081), timeout=min(1.2, max(0.4, timeout_connect)))
    except OSError:
        return None
    try:
        conn.sendall(b"GET /record/feed HTTP/1.1\r\nHost: cam\r\nConnection: keep-alive\r\n\r\n")
        conn.settimeout(3.0)
        try:
            first = conn.recv(1)
        except socket.timeout:
            conn.settimeout(None)
            return conn
        if not first or first in (b"{", b"H"):
            conn.close()
            return False
        return _Prefixed(conn, first)
    except OSError:
        try:
            conn.close()
        except OSError:
            pass
        return None


class _Prefixed:
    def __init__(self, conn, pre: bytes) -> None:
        self._c = conn
        self._pre = pre

    def recv(self, n: int) -> bytes:
        if self._pre:
            out = self._pre[:n]
            self._pre = self._pre[n:]
            if len(out) < n:
                more = self._c.recv(n - len(out))
                out += more
            return out
        return self._c.recv(n)

    def settimeout(self, value) -> None:
        self._c.settimeout(value)

    def setsockopt(self, *args) -> None:
        self._c.setsockopt(*args)

    def close(self) -> None:
        self._c.close()


def attach_board(timeout_connect: float = 0.8, wait_egor: float | None = 8.0) -> bool:
    if BUSY.is_set():
        return True
    if LAST["err"]:
        return False
    conn, how = open_record_socket(timeout_connect)
    if conn is None:
        return False
    try:
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        conn.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2 * 1024 * 1024)
    except OSError:
        pass
    conn.settimeout(wait_egor)
    try:
        mag = recv_exact(conn, 4)
    except Exception:
        try:
            conn.close()
        except Exception:
            pass
        return False
    if mag != b"EGOR":
        try:
            conn.close()
        except Exception:
            pass
        return False
    conn.settimeout(None)
    BUSY.set()
    print("board-%s session" % how, flush=True)

    def _run(c=conn, prefix=mag) -> None:
        try:
            handle(c, prefix)
        finally:
            BUSY.clear()

    threading.Thread(target=_run, daemon=True).start()
    return True


def pull_board() -> None:
    while True:
        if BUSY.is_set():
            time.sleep(0.15)
            continue
        if attach_board(timeout_connect=1.0, wait_egor=30.0):
            continue
        time.sleep(0.2)


class RecHttp(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt: str, *args) -> None:
        return

    def _end(self, code: int, body: bytes = b"", ctype: str = "application/json") -> None:
        self.send_response(code)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Private-Network", "true")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "*")
        if body or code != 204:
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        if body:
            self.wfile.write(body)

    def do_OPTIONS(self) -> None:
        self._end(204)

    def do_GET(self) -> None:
        path = self.path.split("?", 1)[0]
        if path in ("/last", "/status", "/"):
            body = json.dumps(
                {
                    "session_id": LAST["session_id"],
                    "path": LAST["path"],
                    "out": str(OUT),
                    "err": LAST["err"],
                    "busy": BUSY.is_set(),
                }
            ).encode()
            self._end(200, body)
            return
        self._end(404, b'{"err":"not found"}')

    def do_POST(self) -> None:
        path = self.path.split("?", 1)[0]
        if path == "/connect":
            if BUSY.is_set():
                self._end(409, b'{"ok":1,"busy":1}')
                return
            ok = attach_board(timeout_connect=0.8, wait_egor=8.0)
            self._end(200 if ok else 503, b'{"ok":1}' if ok else b'{"ok":0}')
            return
        self._end(404, b'{"err":"not found"}')


def _exclusive(sock: socket.socket) -> None:
    # SO_REUSEADDR on Windows lets a second recorder bind the same port.
    if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
    else:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)


class OneHttpServer(ThreadingHTTPServer):
    allow_reuse_address = False

    def server_bind(self) -> None:
        _exclusive(self.socket)
        super().server_bind()


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    try:
        httpd = OneHttpServer(("127.0.0.1", HTTP_PORT), RecHttp)
    except OSError as exc:
        print("PC recorder already running on %d: %s" % (HTTP_PORT, exc), flush=True)
        return 0
    sock = socket.socket()
    _exclusive(sock)
    try:
        sock.bind(("127.0.0.1", PORT))
    except OSError as exc:
        print("PC recorder could not listen on %d: %s" % (PORT, exc), flush=True)
        httpd.server_close()
        return 0
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    sock.listen(4)
    print("CameVision Ego recorder 127.0.0.1:%d -> %s" % (PORT, OUT), flush=True)
    print("page attach  http://127.0.0.1:%d/connect" % HTTP_PORT, flush=True)
    print("also pulling adb forward 127.0.0.1:8092 -> board:8091", flush=True)
    threading.Thread(target=pull_board, daemon=True).start()
    while True:
        conn, addr = sock.accept()
        print("board", addr, flush=True)
        threading.Thread(target=handle, args=(conn,), daemon=True).start()


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(0)
