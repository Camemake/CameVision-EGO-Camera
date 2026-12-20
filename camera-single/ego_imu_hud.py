#!/usr/bin/env python3
"""Own both LSM6DSV chips and run them at the 480 Hz setting.

The kernel driver leaves the parts in ODR-triggered mode, so the FIFO
follows the camera pulse instead of the rate written to sysfs. This
process unbinds that driver, talks SPI itself, and keeps the samples.
"""
from __future__ import annotations

import ctypes
import fcntl
import json
import os
import struct
import threading
import time
from pathlib import Path

PORT = 8083
ODR = "480"


def _load_odr() -> str:
    try:
        data = json.load(open("/userdata/camevision/viewer.json", encoding="utf-8"))
        rate = int(data.get("imu_hz") or 480)
        if rate in (120, 240, 480):
            return str(rate)
    except (OSError, ValueError, TypeError):
        pass
    return "480"


ODR = _load_odr()
BASELINE_MM = 75.0
G = 9.80665
RAD2DEG = 57.29577951308232
ACCEL_SCALE = 0.000598205
GYRO_SCALE = 0.000152716
RING = 8192

SPI_IOC_WR_MODE = 0x40016B01
SPI_IOC_WR_BITS = 0x40016B03
SPI_IOC_WR_SPEED = 0x40046B04
SPI_IOC_MESSAGE_1 = 0x40206B00

CHIPS = (
    {"id": "imu0", "cam": 0, "bus": "spi0.0", "dev": "/dev/spidev0.0"},
    {"id": "imu1", "cam": 1, "bus": "spi1.0", "dev": "/dev/spidev1.0"},
)

lock = threading.Lock()
state = {
    "t_unix_ns": 0,
    "t_iso": "",
    "t_mono_ns": 0,
    "baseline_mm": BASELINE_MM,
    "odr_hz": float(ODR),
    "read_hz": 0.0,
    "imu0": {},
    "imu1": {},
}
rings = {
    "0": {"seq": 0, "buf": [None] * RING},
    "1": {"seq": 0, "buf": [None] * RING},
}


def ns_realtime() -> int:
    return time.clock_gettime_ns(time.CLOCK_REALTIME)


def ns_mono() -> int:
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC)


def iso_now(ns: int) -> str:
    sec, nsec = divmod(ns, 1_000_000_000)
    tm = time.localtime(sec)
    off = -time.timezone if (not tm.tm_isdst) else -time.altzone
    sign = "+" if off >= 0 else "-"
    hh, mm = divmod(abs(off) // 60, 60)
    return time.strftime("%Y-%m-%dT%H:%M:%S", tm) + f".{nsec // 1000000:03d}{sign}{hh:02d}:{mm:02d}"


def xfer(fd: int, tx: bytes) -> bytes:
    txb = ctypes.create_string_buffer(tx)
    rxb = ctypes.create_string_buffer(len(tx))
    msg = bytearray(
        struct.pack(
            "QQIIHBBBBBB",
            ctypes.addressof(txb),
            ctypes.addressof(rxb),
            len(tx),
            1_000_000,
            0,
            8,
            0,
            0,
            0,
            0,
            0,
        )
    )
    fcntl.ioctl(fd, SPI_IOC_MESSAGE_1, msg)
    return bytes(rxb)


def wr(fd: int, addr: int, val: int) -> None:
    xfer(fd, bytes((addr & 0x7F, val & 0xFF)))


def rd(fd: int, addr: int, n: int) -> bytes:
    return xfer(fd, bytes([addr | 0x80]) + bytes(n))[1:]


def open_spi(path: str) -> int:
    fd = os.open(path, os.O_RDWR)
    fcntl.ioctl(fd, SPI_IOC_WR_MODE, bytearray([3]))
    fcntl.ioctl(fd, SPI_IOC_WR_BITS, bytearray([8]))
    fcntl.ioctl(fd, SPI_IOC_WR_SPEED, struct.pack("I", 1_000_000))
    return fd


def claim_spidev() -> None:
    root = Path("/sys/bus/iio/devices")
    if root.is_dir():
        for dev in root.glob("iio:device*"):
            en = dev / "buffer" / "enable"
            if en.is_file():
                try:
                    en.write_text("0")
                except OSError:
                    pass
    time.sleep(0.05)
    for chip in CHIPS:
        name = chip["bus"]
        dev = Path("/sys/bus/spi/devices") / name
        link = dev / "driver"
        drv = ""
        if not dev.exists():
            continue
        if link.exists():
            drv = os.path.basename(os.path.realpath(str(link)))
        if drv == "spidev" and Path(chip["dev"]).exists():
            continue
        (dev / "driver_override").write_text("spidev")
        if drv and drv != "spidev":
            Path("/sys/bus/spi/drivers/%s/unbind" % drv).write_text(name)
            time.sleep(0.05)
        Path("/sys/bus/spi/drivers/spidev/bind").write_text(name)
        time.sleep(0.05)


def setup_chip(fd: int) -> None:
    who = rd(fd, 0x0F, 1)[0]
    if who != 0x70:
        raise OSError("LSM6DSV whoami 0x%02x" % who)
    wr(fd, 0x12, 0x01)
    time.sleep(0.05)
    wr(fd, 0x12, 0x44)
    wr(fd, 0x10, 0x00)
    wr(fd, 0x11, 0x00)
    wr(fd, 0x06, 0x00)
    time.sleep(0.01)
    wr(fd, 0x10, 0x08)
    wr(fd, 0x11, 0x08)
    wr(fd, 0x09, 0x88)
    wr(fd, 0x07, 0x08)
    wr(fd, 0x0A, 0x06)
    time.sleep(0.02)
    got = rd(fd, 0x10, 2)
    if got != b"\x08\x08":
        raise OSError("ODR readback %s" % got.hex())


def push_sample(idx: str, rec: dict) -> None:
    ring = rings[idx]
    ring["seq"] += 1
    ring["buf"][ring["seq"] % RING] = rec


def publish(chip: dict, ax: float, ay: float, az: float, gx: float, gy: float, gz: float, hz: float, t_mono: int) -> None:
    t_unix = ns_realtime()
    patch = {
        "ax": ax,
        "ay": ay,
        "az": az,
        "gx": gx * RAD2DEG,
        "gy": gy * RAD2DEG,
        "gz": gz * RAD2DEG,
        "a_g": (ax * ax + ay * ay + az * az) ** 0.5 / G,
        "read_hz": hz,
        "cam": chip["cam"],
        "bus": chip["bus"],
        "t_unix_ns": t_unix,
        "t_iso": iso_now(t_unix),
        "t_mono_ns": t_mono,
    }
    with lock:
        state[chip["id"]] = patch
        state["t_unix_ns"] = t_unix
        state["t_iso"] = patch["t_iso"]
        state["t_mono_ns"] = t_mono
        h0 = (state.get("imu0") or {}).get("read_hz") or 0.0
        h1 = (state.get("imu1") or {}).get("read_hz") or 0.0
        state["read_hz"] = h0 + h1
        alive = (1 if h0 >= 200 else 0) + (1 if h1 >= 200 else 0)
    try:
        Path("/tmp/ego-imu-count").write_text(str(alive))
    except OSError:
        pass


def pull_both(seq: int, limit: int = 80) -> dict:
    with lock:
        cur = rings["0"]["seq"] if rings["1"]["seq"] <= 0 else min(rings["0"]["seq"], rings["1"]["seq"])
        if seq <= 0 or cur - seq >= RING:
            return {"seq": cur, "imu0": [], "imu1": []}
        imu0 = []
        imu1 = []
        s = seq + 1
        while s <= cur and len(imu0) < limit:
            a = rings["0"]["buf"][s % RING]
            b = rings["1"]["buf"][s % RING]
            if a is not None and (b is not None or rings["1"]["seq"] <= 0):
                imu0.append(a)
                if b is not None:
                    imu1.append(b)
            s += 1
        return {"seq": s - 1, "imu0": imu0, "imu1": imu1}


def pull(imu: str, seq: int, limit: int = 80) -> dict:
    ring = rings.get(imu)
    if ring is None:
        return {"imu": imu, "seq": 0, "samples": []}
    with lock:
        cur = ring["seq"]
        if seq <= 0 or cur - seq >= RING:
            return {"imu": imu, "seq": cur, "samples": []}
        out = []
        s = seq + 1
        while s <= cur and len(out) < limit:
            item = ring["buf"][s % RING]
            if item is not None:
                out.append(item)
            s += 1
        return {"imu": imu, "seq": s - 1, "samples": out}


def _rec(index: int, t_ns: int, sample: tuple) -> dict:
    ax, ay, az, gx, gy, gz = sample
    return {
        "sample_index": index,
        "timestamp_or_counter": t_ns,
        "ax": ax,
        "ay": ay,
        "az": az,
        "gx": gx,
        "gy": gy,
        "gz": gz,
        "flags": 0,
    }


def collect_chip(fd: int, pace: dict) -> list:
    st = rd(fd, 0x1B, 2)
    diff = st[0] | ((st[1] & 0x03) << 8)
    if not diff:
        return []
    take = min(diff, 64)
    raw = rd(fd, 0x78, take * 7)
    out = []
    for i in range(take):
        tag = raw[i * 7] >> 3
        x, y, z = struct.unpack_from("<hhh", raw, i * 7 + 1)
        if tag == 0x02:
            pace["acc"] = (x, y, z)
        elif tag == 0x01:
            pace["gyr"] = (x, y, z)
        if pace["acc"] is not None and pace["gyr"] is not None:
            acc, gyr = pace["acc"], pace["gyr"]
            pace["acc"] = None
            pace["gyr"] = None
            out.append((
                acc[0] * ACCEL_SCALE, acc[1] * ACCEL_SCALE, acc[2] * ACCEL_SCALE,
                gyr[0] * GYRO_SCALE, gyr[1] * GYRO_SCALE, gyr[2] * GYRO_SCALE,
            ))
    return out


def drain_chip(fd: int, pace: dict) -> list:
    """Empty the FIFO. A single short sip every 8 ms overflows it and the
    rate falls to whatever the thread manages to catch."""
    out = []
    for _ in range(12):
        batch = collect_chip(fd, pace)
        if not batch:
            break
        out.extend(batch)
        if len(batch) < 32:
            break
    return out


def output_step(shared: dict) -> int:
    now = time.monotonic()
    if now - float(shared.get("cfg_t") or 0) < 0.4:
        return int(shared.get("step") or 1)
    shared["cfg_t"] = now
    rate = 480
    try:
        data = json.load(open("/userdata/camevision/viewer.json", encoding="utf-8"))
        rate = int(data.get("imu_hz") or 480)
    except (OSError, ValueError, TypeError):
        rate = 480
    if rate not in (120, 240, 480):
        rate = 480
    shared["step"] = 480 // rate
    shared["odr"] = rate
    with lock:
        state["odr_hz"] = float(rate)
    return int(shared["step"])


def emit_pairs(pending: dict, shared: dict, fds: dict) -> int:
    if "imu0" not in fds:
        return 0
    if "imu1" not in fds:
        a = pending["imu0"]
        n = len(a)
        if n <= 0:
            return 0
        now = ns_mono()
        period = int(shared.get("period") or 2_136_752)
        start = now - period * (n - 1)
        step = output_step(shared)
        va = None
        kept = 0
        for i in range(n):
            t_ns = start + i * period
            phase = int(shared.get("phase") or 0)
            shared["phase"] = phase + 1
            if phase % step:
                continue
            shared["n"] += 1
            va = a[i]
            with lock:
                push_sample("0", _rec(shared["n"], t_ns, va))
            kept += 1
        del a[:n]
        shared["last"] = start + (n - 1) * period
        shared["win"] += kept
        shared["chip_win"] = int(shared.get("chip_win") or 0) + n
        elapsed = time.monotonic() - shared["t0"]
        if elapsed >= 1.0 and shared["chip_win"] > 10:
            shared["hz"] = shared["win"] / elapsed
            shared["period"] = int(elapsed * 1_000_000_000 / shared["chip_win"])
            shared["win"] = 0
            shared["chip_win"] = 0
            shared["t0"] = time.monotonic()
        if va is not None:
            publish(fds["imu0"][1], va[0], va[1], va[2], va[3], va[4], va[5], shared["hz"], now)
        return kept
    if "imu1" not in fds:
        return 0
    a = pending["imu0"]
    b = pending["imu1"]
    if len(a) > len(b) + 8:
        del a[: len(a) - (len(b) + 8)]
    if len(b) > len(a) + 8:
        del b[: len(b) - (len(a) + 8)]
    n = min(len(a), len(b))
    if n <= 0:
        return 0
    now = ns_mono()
    period = int(shared.get("period") or 2_136_752)
    start = now - period * (n - 1)
    last = int(shared.get("last") or 0)
    if last and start < last + period // 2:
        start = last + period
    # A fast period estimate must not walk the sample clock ahead of this chip.
    end = start + period * (n - 1)
    if end > now:
        start -= end - now
    step = output_step(shared)
    va = vb = None
    kept = 0
    for i in range(n):
        t_ns = start + i * period
        phase = int(shared.get("phase") or 0)
        shared["phase"] = phase + 1
        if phase % step:
            continue
        shared["n"] += 1
        va = a[i]
        vb = b[i]
        with lock:
            push_sample("0", _rec(shared["n"], t_ns, va))
            push_sample("1", _rec(shared["n"], t_ns, vb))
        kept += 1
    del a[:n]
    del b[:n]
    shared["last"] = start + (n - 1) * period
    shared["win"] += kept
    shared["chip_win"] = int(shared.get("chip_win") or 0) + n
    elapsed = time.monotonic() - shared["t0"]
    if elapsed >= 1.0 and shared["chip_win"] > 10:
        shared["hz"] = shared["win"] / elapsed
        shared["period"] = int(elapsed * 1_000_000_000 / shared["chip_win"])
        shared["win"] = 0
        shared["chip_win"] = 0
        shared["t0"] = time.monotonic()
    if va is None or vb is None:
        return kept
    publish(fds["imu0"][1], va[0], va[1], va[2], va[3], va[4], va[5], shared["hz"], now)
    publish(fds["imu1"][1], vb[0], vb[1], vb[2], vb[3], vb[4], vb[5], shared["hz"], now)
    return kept


def reader(stop: threading.Event) -> None:
    try:
        os.sched_setaffinity(0, {3})
    except Exception:
        pass
    try:
        os.nice(0)
    except Exception:
        pass
    fds = {}
    pace = {}
    pending = {"imu0": [], "imu1": []}
    shared = {"n": 0, "win": 0, "chip_win": 0, "hz": 0.0, "t0": time.monotonic(), "period": 2_136_752, "last": 0, "phase": 0, "step": 1, "cfg_t": 0.0}
    while not stop.is_set():
        try:
            if len(fds) < len(CHIPS):
                claim_spidev()
                for chip in CHIPS:
                    if chip["id"] in fds:
                        continue
                    if not Path(chip["dev"]).exists():
                        continue
                    fd = open_spi(chip["dev"])
                    setup_chip(fd)
                    fds[chip["id"]] = (fd, chip)
                    pace[chip["id"]] = {"acc": None, "gyr": None}
                    print("imu %s 480 Hz setting" % chip["bus"], flush=True)
            got = 0
            for imu_id, (fd, _chip) in list(fds.items()):
                batch = drain_chip(fd, pace[imu_id])
                got += len(batch)
                pending[imu_id].extend(batch)
            emit_pairs(pending, shared, fds)
            if got == 0:
                time.sleep(0.001)
        except Exception as exc:
            print("imu reader: %s" % exc, flush=True)
            for fd, _chip in fds.values():
                try:
                    os.close(fd)
                except OSError:
                    pass
            fds.clear()
            pending["imu0"].clear()
            pending["imu1"].clear()
            time.sleep(0.3)


def handle(conn) -> None:
    try:
        req = conn.recv(2048)
        if b"GET /" not in req:
            return
        line = req.split(b"\r\n", 1)[0].decode("ascii", "replace")
        target = line.split(" ")[1] if " " in line else "/"
        path, _, query = target.partition("?")
        if path == "/pull":
            args = {}
            for part in query.split("&"):
                if "=" in part:
                    k, v = part.split("=", 1)
                    args[k] = v
            try:
                seq = int(args.get("seq") or "0")
            except ValueError:
                seq = 0
            which = args.get("imu") or "0"
            if which == "both":
                body = json.dumps(pull_both(seq), separators=(",", ":")).encode()
            else:
                body = json.dumps(pull(which, seq), separators=(",", ":")).encode()
        else:
            with lock:
                body = json.dumps(state, separators=(",", ":")).encode()
        conn.sendall(
            b"HTTP/1.1 200 OK\r\n"
            b"Content-Type: application/json\r\n"
            b"Access-Control-Allow-Origin: *\r\n"
            b"Cache-Control: no-store\r\n"
            b"Connection: close\r\n"
            b"Content-Length: "
            + str(len(body)).encode()
            + b"\r\n\r\n"
            + body
        )
    except Exception:
        pass
    finally:
        try:
            conn.close()
        except Exception:
            pass


def serve() -> None:
    import socket

    sock = socket.socket()
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", PORT))
    sock.listen(8)
    print("imu hud :%s odr=%s" % (PORT, ODR), flush=True)
    while True:
        conn, _addr = sock.accept()
        threading.Thread(target=handle, args=(conn,), daemon=True).start()


def daemonize() -> None:
    if os.fork() > 0:
        os._exit(0)
    os.setsid()
    if os.fork() > 0:
        os._exit(0)
    null = os.open("/dev/null", os.O_RDWR)
    os.dup2(null, 0)
    log = os.open("/tmp/ego-imu.log", os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o644)
    os.dup2(log, 1)
    os.dup2(log, 2)
    if null > 2:
        os.close(null)
    if log > 2:
        os.close(log)


def main() -> int:
    daemonize()
    try:
        import ego_time
        ego_time.load_tz()
    except Exception:
        os.environ["TZ"] = "UTC-8"
        time.tzset()
    stop = threading.Event()
    threading.Thread(target=reader, args=(stop,), daemon=True).start()
    serve()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
