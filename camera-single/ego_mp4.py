#!/usr/bin/env python3
"""Mux a CameVision episode Annex-B stream into the same MP4 the PC writer makes."""
from __future__ import annotations

import json
import struct
from pathlib import Path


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
        for nal in nals:
            body += struct.pack(">H", len(nal)) + nal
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
    return fallback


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


def write_mp4(src: Path, dest: Path, codec: str, w: int, h: int, fps: float, times: list[int] | None = None) -> None:
    raw = src.read_bytes()
    vps = sps = pps = b""
    samples: list[bytes] = []
    keys: list[int] = []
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

    timescale, duration, stts_body = _sample_timing(len(samples), fps, times)
    if is_hevc:
        extra = _box(b"hvcC", _hvcc(vps, sps, pps))
        fmt = b"hvc1"
    else:
        extra = _box(b"avcC", _avcc(sps, pps))
        fmt = b"avc1"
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


def mux_episode(root: Path) -> None:
    """Write cam_left.mp4 / cam_right.mp4 next to the Annex-B files."""
    ep = root / "episode"
    man_path = ep / "manifest.json"
    manifest = {}
    if man_path.is_file():
        try:
            manifest = json.loads(man_path.read_text(encoding="utf-8"))
        except json.JSONDecodeError:
            manifest = {}
    vid = manifest.get("video") or {}
    codec = (vid.get("codec") or "hevc")
    w = int(vid.get("width") or 1920)
    h = int(vid.get("height") or 1200)
    fallback = float(vid.get("fps_target") or 50)
    for side, name in (("left", "cam_left.mp4"), ("right", "cam_right.mp4")):
        raw = ep / ("cam_%s.annexb" % side)
        if not raw.is_file() or raw.stat().st_size < 32:
            continue
        ts = ep / ("cam_%s.timestamps.jsonl" % side)
        fps = fps_from_timestamps(ts, fallback)
        write_mp4(raw, ep / name, codec, w, h, fps, frame_times(ts))
