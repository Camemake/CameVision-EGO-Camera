#!/usr/bin/python3
"""On-demand board health check. One part at a time, each with a measured speed."""
from __future__ import annotations

import json
import os
import socket
import subprocess
import time
from pathlib import Path

FLASH = Path("/tmp/ego-led-flash")
USB_LINK = {
    "super-speed-plus": "10000 Mb/s",
    "super-speed": "5000 Mb/s",
    "high-speed": "480 Mb/s",
    "full-speed": "12 Mb/s",
    "low-speed": "1.5 Mb/s",
}


def _text(path: str) -> str:
    try:
        return Path(path).read_text(encoding="utf-8", errors="replace").strip()
    except OSError:
        return ""


def _run(args: list[str], timeout: float = 2.0) -> str:
    try:
        out = subprocess.check_output(args, stderr=subprocess.DEVNULL, timeout=timeout)
    except (OSError, subprocess.SubprocessError):
        return ""
    return out.decode("utf-8", "replace").strip()


def _section(name: str, ok: bool, speed: str, hint: str, rows: list[tuple[str, object]]) -> dict:
    return {
        "name": name,
        "ok": bool(ok),
        "speed": speed,
        "hint": hint,
        "rows": [[k, "" if v is None else str(v)] for k, v in rows],
    }


def _mem() -> tuple[int, int]:
    total = free = 0
    for line in _text("/proc/meminfo").splitlines():
        if line.startswith("MemTotal:"):
            total = int(line.split()[1])
        elif line.startswith("MemAvailable:"):
            free = int(line.split()[1])
    return total, free


def _df(path: str) -> tuple[int, int]:
    try:
        st = os.statvfs(path)
    except OSError:
        return 0, 0
    total = int(st.f_blocks) * int(st.f_frsize)
    free = int(st.f_bavail) * int(st.f_frsize)
    return total, free


def _gib(n: int) -> str:
    if n <= 0:
        return "—"
    return "%.2f GB" % (n / 1_000_000_000)


def _bytes_short(n: int) -> str:
    if n < 1000:
        return "%d B" % n
    if n < 1_000_000:
        return "%.1f KB" % (n / 1000.0)
    if n < 1_000_000_000:
        return "%.1f MB" % (n / 1_000_000.0)
    return "%.2f GB" % (n / 1_000_000_000.0)


def _session_brief(folder: Path) -> str:
    ep = folder / "episode"
    base = ep if ep.is_dir() else folder
    names = []
    total = 0
    try:
        children = list(base.iterdir())
    except OSError:
        return "unreadable"
    for p in children:
        if not p.is_file():
            continue
        if p.suffix not in (".mp4", ".annexb", ".json", ".jsonl", ".log"):
            continue
        try:
            total += p.stat().st_size
        except OSError:
            continue
        if p.suffix in (".mp4", ".annexb"):
            names.append(p.name)
    if names:
        return ", ".join(names) + "  " + _bytes_short(total)
    return "folder"


def _sd_contents(mount: str) -> list[tuple[str, str]]:
    """Top of the card, plus each recording session. Bounded so health can finish."""
    root = Path(mount)
    rows: list[tuple[str, str]] = []
    try:
        entries = sorted(root.iterdir(), key=lambda p: p.name.lower())
    except OSError as exc:
        return [("contents", str(exc))]
    extra = 0
    for p in entries:
        if p.name.startswith("."):
            continue
        if p.is_dir() and p.name == "recordings":
            rows.extend(_recording_rows(p))
            continue
        if len(rows) >= 24:
            extra += 1
            continue
        if p.is_dir():
            rows.append((p.name, "folder"))
        else:
            try:
                rows.append((p.name, _bytes_short(p.stat().st_size)))
            except OSError:
                rows.append((p.name, "file"))
    if extra:
        rows.append(("more", "%d more" % extra))
    if not rows:
        rows.append(("contents", "empty"))
    return rows


def _recording_rows(folder: Path) -> list[tuple[str, str]]:
    try:
        sessions = sorted((p for p in folder.iterdir() if p.is_dir()), key=lambda p: p.name)
    except OSError as exc:
        return [("recordings", str(exc))]
    if not sessions:
        return [("recordings", "empty")]
    rows = []
    extra = 0
    for session in sessions:
        if len(rows) >= 16:
            extra += 1
            continue
        rows.append((session.name, _session_brief(session)))
    if extra:
        rows.append(("more recordings", "%d more" % extra))
    return rows


def _stat(latest, lock) -> dict:
    with lock:
        raw = latest.get("stat") or b"{}"
    try:
        return json.loads(raw.decode("utf-8", "replace"))
    except json.JSONDecodeError:
        return {}


def _read_speed(dev: str, megabytes: int, skip_mb: int) -> tuple[float, str]:
    """MB/s of one direct read. Falls back to a buffered read."""
    if not dev or not os.path.exists(dev):
        return 0.0, "missing"
    for direct in (True, False):
        cmd = ["dd", "if=" + dev, "of=/dev/null", "bs=1048576", "count=%d" % megabytes]
        if skip_mb:
            cmd.append("skip=%d" % skip_mb)
        if direct:
            cmd.append("iflag=direct")
        t0 = time.monotonic()
        try:
            rc = subprocess.call(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=8)
        except (OSError, subprocess.SubprocessError):
            continue
        dt = max(0.001, time.monotonic() - t0)
        if rc == 0:
            return (megabytes * 1_000_000) / dt / 1_000_000, "direct" if direct else "buffered"
    return 0.0, "failed"


def _read_speed_bytes(dev: str, nbytes: int, skip_bytes: int) -> tuple[float, str]:
    """One short direct read. The microSD link wedges on a multi-megabyte dd."""
    if not dev or not os.path.exists(dev) or nbytes <= 0:
        return 0.0, "missing"
    cmd = [
        "dd", "if=" + dev, "of=/dev/null",
        "bs=65536", "count=%d" % (nbytes // 65536),
        "skip=%d" % (skip_bytes // 65536),
        "iflag=direct",
    ]
    t0 = time.monotonic()
    try:
        rc = subprocess.call(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2)
    except (OSError, subprocess.SubprocessError):
        return 0.0, "failed"
    if rc != 0:
        return 0.0, "failed"
    dt = max(0.001, time.monotonic() - t0)
    return nbytes / dt / 1_000_000, "direct"


def led_go() -> None:
    try:
        FLASH.write_text("go\n", encoding="utf-8")
    except OSError:
        pass


def part_board(shared, latest, lock) -> dict:
    model = _text("/proc/device-tree/model").replace("\x00", "")
    serial = _text("/proc/device-tree/serial-number").replace("\x00", "") or _text("/userdata/serial")
    total, free = _mem()
    load = _text("/proc/loadavg").split()
    load1 = load[0] if load else ""
    up = _text("/proc/uptime").split()
    try:
        import ego_time
        tz = ego_time.load_tz()
        clock = time.strftime("%Y-%m-%d %H:%M:%S")
        zone = ego_time.describe(tz)
    except Exception:
        tz = "UTC-8"
        clock = ""
        zone = "China UTC+8"
    return _section("Board", bool(model and serial), "%d MB free" % (free // 1024), model or "board", [
        ("model", model),
        ("serial", serial),
        ("firmware", _text("/userdata/firmware-name")),
        ("kernel", _text("/proc/sys/kernel/osrelease")),
        ("time", clock),
        ("zone", zone),
        ("config", "/userdata/ego-time.conf"),
        ("setting", "TZ=" + tz),
        ("code", 'export TZ=%s; python3 -c "import ego_time; ego_time.load_tz()"' % tz),
        ("uptime", (up[0] + " s") if up else ""),
        ("load", load1),
        ("memory", "%d MB of %d MB" % (free // 1024, total // 1024)),
    ])


def part_usb(shared, latest, lock) -> dict:
    udc = Path("/sys/class/udc")
    names = sorted(p.name for p in udc.iterdir()) if udc.is_dir() else []
    name = names[0] if names else "21500000.usb"
    base = Path("/sys/class/udc") / name
    state = _text(str(base / "state"))
    link = _text(str(base / "current_speed"))
    rows = [
        ("controller", name),
        ("state", state),
        ("link", link),
        ("link rate", USB_LINK.get(link, link)),
    ]
    groot = Path("/sys/kernel/config/usb_gadget")
    nodes = sorted(groot.glob("*")) if groot.is_dir() else []
    for node in nodes:
        if _text(str(node / "UDC")):
            rows.append(("gadget", node.name))
            rows.append(("idVendor", _text(str(node / "idVendor"))))
            rows.append(("idProduct", _text(str(node / "idProduct"))))
            rows.append(("bcdUSB", _text(str(node / "bcdUSB"))))
            break
    return _section("USB", state == "configured" and link in USB_LINK, USB_LINK.get(link, link or "down"), "link speed", rows)


def part_cameras(shared, latest, lock) -> dict:
    stat = _stat(latest, lock)
    color = float(stat.get("color_fps") or shared.get("color_fps") or 0.0)
    last0 = shared.get("cam0_t")
    last1 = shared.get("cam1_t")
    n0 = n1 = 0
    t0 = time.monotonic()
    while time.monotonic() - t0 < 0.5:
        a = shared.get("cam0_t")
        b = shared.get("cam1_t")
        if a != last0:
            n0 += 1
            last0 = a
        if b != last1:
            n1 += 1
            last1 = b
        time.sleep(0.004)
    window = max(0.001, time.monotonic() - t0)
    now = time.monotonic()
    age0 = now - float(shared.get("cam0_t") or 0.0)
    age1 = now - float(shared.get("cam1_t") or 0.0)
    with lock:
        j0 = len(latest.get("ov0") or b"")
        j1 = len(latest.get("ov1") or b"")
    right = n0 / window
    left = n1 / window
    single = not os.path.exists("/dev/video32")
    ok = (
        os.path.exists("/dev/video24")
        and (single or os.path.exists("/dev/video32"))
        and age0 < 1.0
        and (single or age1 < 1.0)
        and color >= 8
        and j0 > 1000
        and (single or j1 > 1000)
    )
    return _section("Cameras", ok, "%.1f fps" % color, "preview", [
        ("preview", "%.2f fps" % color),
        ("right measured", "%.1f fps" % right),
        ("left measured", "%.1f fps" % left),
        ("right node", "/dev/video24" if os.path.exists("/dev/video24") else "missing"),
        ("left node", "/dev/video32" if os.path.exists("/dev/video32") else "missing"),
        ("right frame age", "%.3f s" % age0),
        ("left frame age", "%.3f s" % age1),
        ("right jpeg", "%d bytes" % j0),
        ("left jpeg", "%d bytes" % j1),
        ("rkaiq", "running" if _run(["sh", "-c", "ps | grep -q '[r]kaiq_3A_server' && echo yes"], 1.0) == "yes" else "not running"),
    ])


def part_trigger(shared, latest, lock) -> dict:
    sync = shared.get("cam_sync")

    def _pulses() -> int:
        if sync is None:
            return 0
        seq = getattr(sync, "pulse_seq", None)
        if callable(seq):
            try:
                n = int(seq())
                if n > 0:
                    return n
            except Exception:
                pass
        return int(getattr(sync, "pulses", 0) or 0)

    p0 = _pulses()
    t0 = time.monotonic()
    time.sleep(1.0)
    p1 = _pulses()
    pps = (p1 - p0) / max(0.001, time.monotonic() - t0)
    armed = int(getattr(sync, "armed", 0) or 0) if sync is not None else 0
    sensor = int(getattr(sync, "sensor_on", 0) or 0) if sync is not None else 0
    setpoint = float(getattr(sync, "fps", 0.0) or 0.0) if sync is not None else 0.0
    ok = bool(armed) and setpoint > 0 and abs(pps - setpoint) <= max(2.0, setpoint * 0.05)
    return _section("Trigger", ok, "%.1f Hz" % pps, "measured", [
        ("setpoint", "%.1f Hz" % setpoint),
        ("measured", "%.2f Hz" % pps),
        ("armed", armed),
        ("sensor trigger", sensor),
        ("pulses", p1),
    ])


def part_imu(shared, latest, lock) -> dict:
    def pull(seq: int) -> dict:
        req = ("GET /pull?imu=both&seq=%d HTTP/1.0\r\nHost: 127.0.0.1\r\n\r\n" % seq).encode()
        sock = socket.create_connection(("127.0.0.1", 8083), 0.6)
        try:
            sock.sendall(req)
            data = b""
            while True:
                chunk = sock.recv(65536)
                if not chunk:
                    break
                data += chunk
                if len(data) > 2_000_000:
                    break
        finally:
            sock.close()
        body = data.split(b"\r\n\r\n", 1)[-1]
        return json.loads(body.decode("utf-8", "replace"))

    try:
        first = pull(0)
        time.sleep(0.4)
        body = pull(int(first.get("seq") or 0))
    except (OSError, json.JSONDecodeError, ValueError) as exc:
        return _section("IMU", False, "0 Hz", "both", [("error", str(exc))])
    left = body.get("imu0") or []
    right = body.get("imu1") or []
    same = 0
    for a, b in zip(left, right):
        if int(a.get("timestamp_or_counter") or 0) == int(b.get("timestamp_or_counter") or 0):
            if int(a.get("sample_index") or -1) == int(b.get("sample_index") or -2):
                same += 1
    hz = 0.0
    if len(left) >= 2:
        dt = (int(left[-1]["timestamp_or_counter"]) - int(left[0]["timestamp_or_counter"])) / 1e9
        if dt > 0:
            hz = (len(left) - 1) / dt
    single = len(right) == 0
    ok = len(left) >= 8 and hz >= 200 and (single or (len(left) == len(right) and same == len(left)))
    return _section("IMU", ok, "%.0f Hz" % hz, "imu0" if single else "both together", [
        ("imu0", "%d samples" % len(left)),
        ("imu1", "%d samples" % len(right)),
        ("shared timestamps", same),
        ("rate", "%.1f Hz" % hz),
    ])


def part_depth(shared, latest, lock) -> dict:
    """Count pictures that actually arrive. A still preview is not a frame rate.

    Depth stays idle on the color page, so the check asks for one second of
    pictures and counts those. The color view is left as it was.
    """
    t0 = time.monotonic()
    with lock:
        seq0 = int(shared.get("live_seq_xyz") or 0)
    shared["depth_probe"] = t0 + 1.4
    time.sleep(1.0)
    elapsed = time.monotonic() - t0
    shared["depth_probe"] = 0
    with lock:
        seq1 = int(shared.get("live_seq_xyz") or 0)
        n = len(latest.get("xyz") or b"")
    fps = (seq1 - seq0) / max(0.001, elapsed)
    err = str(shared.get("_depth_err") or "")
    showing = shared.get("view") == "depth"
    ready = bool(shared.get("npu_on")) and not err
    ok = ready and fps >= 0.4 and (n > 500 or seq1 > seq0)
    return _section("Depth", ok, "%.2f fps" % fps, "showing" if showing else ("ready" if ready else (err or "off")), [
        ("depth", "%.2f fps" % fps),
        ("preview", "%d bytes" % n),
        ("new frames", seq1 - seq0),
        ("engine", "on" if shared.get("npu_on") else "off"),
        ("error", err),
    ])


def part_wifi(shared, latest, lock) -> dict:
    status = _run(["wpa_cli", "-i", "wlan0", "status"], 1.5)
    state = ssid = ip = ""
    for line in status.splitlines():
        if line.startswith("wpa_state="):
            state = line.split("=", 1)[1]
        elif line.startswith("ssid="):
            ssid = line.split("=", 1)[1]
        elif line.startswith("ip_address="):
            ip = line.split("=", 1)[1]
    if not ip:
        ip = _run(["sh", "-c", "ip -4 -o addr show wlan0 2>/dev/null | awk '{print $4}'"], 1.5)
    link = _run(["iw", "dev", "wlan0", "link"], 1.5)
    bitrate = signal = ""
    for line in link.splitlines():
        text = line.strip()
        if text.startswith("tx bitrate:"):
            bitrate = text.split(":", 1)[1].strip()
        elif text.startswith("signal:"):
            signal = text.split(":", 1)[1].strip()
    if not bitrate:
        poll = _run(["wpa_cli", "-i", "wlan0", "signal_poll"], 1.5)
        for line in poll.splitlines():
            if line.startswith("LINKSPEED="):
                bitrate = line.split("=", 1)[1] + " Mb/s"
            elif line.startswith("RSSI="):
                signal = line.split("=", 1)[1] + " dBm"
    gateway = ""
    for line in _run(["ip", "route", "show", "default"], 1.0).splitlines():
        bits = line.split()
        if len(bits) >= 3 and bits[0] == "default" and bits[1] == "via":
            gateway = bits[2]
            break
    latency = ""
    if gateway and state == "COMPLETED":
        ping = _run(["ping", "-c", "2", "-W", "1", gateway], 3.0)
        for line in ping.splitlines():
            if "min/avg/max" in line or "round-trip" in line or "rtt " in line:
                latency = line.split("=", 1)[-1].strip()
    phy = ""
    speed = bitrate or ("up" if state == "COMPLETED" else "down")
    if bitrate and "MBit/s" in bitrate:
        bits = bitrate.split()
        speed = bits[0] + " Mb/s"
        phy = " ".join(bits[2:])
    elif bitrate[:1].isdigit():
        speed = bitrate.split()[0] + " Mb/s"
    if "/" in latency:
        bits = latency.replace("ms", "").strip().split("/")
        if len(bits) >= 3:
            try:
                latency = "%.0f ms" % float(bits[1])
            except ValueError:
                pass
    return _section("Wi-Fi", state == "COMPLETED", speed, ssid or "wlan0", [
        ("state", state or "down"),
        ("ssid", ssid),
        ("address", ip),
        ("bitrate", speed if bitrate else ""),
        ("phy", phy),
        ("signal", signal),
        ("gateway", gateway),
        ("ping", latency),
    ])


def _mount_dev(path: str) -> str:
    for line in _text("/proc/mounts").splitlines():
        bits = line.split()
        if len(bits) >= 2 and bits[1] == path:
            return bits[0]
    return ""


def part_ble(shared, latest, lock) -> dict:
    """The controller is in the system. No scan and no connection."""
    hci = os.path.isdir("/sys/class/bluetooth/hci0")
    mods = _text("/proc/modules")
    loaded = "skwbt" in mods or "\nbluetooth " in ("\n" + mods)
    ok = hci or loaded
    return _section("Bluetooth", ok, "present" if ok else "missing", "hci0" if hci else "module", [
        ("hci0", "present" if hci else "missing"),
        ("module", "loaded" if loaded else "not loaded"),
    ])


def part_emmc(shared, latest, lock) -> dict:
    dev = _mount_dev("/userdata")
    total, free = _df("/userdata")
    mb_s, how = _read_speed(dev, 8, 64)
    ok = bool(dev) and mb_s >= 5
    return _section("eMMC", ok, "%.0f MB/s" % mb_s if mb_s else "0 MB/s", how, [
        ("mount", "/userdata"),
        ("device", dev),
        ("read", "%.1f MB/s" % mb_s),
        ("free", "%d MB of %d MB" % (free // (1024 * 1024), total // (1024 * 1024))),
    ])


def part_sd(shared, latest, lock) -> dict:
    try:
        import ego_sd
        card = ego_sd.ensure(recover=False, format=False)
    except Exception as exc:
        card = {"present": False, "error": str(exc), "mount": "", "full": False, "detect": ""}
    dev = str(card.get("device") or "")
    mb_s = 0.0
    how = ""
    if dev and os.path.exists(dev) and card.get("mount"):
        # 1-bit at 12.5 MHz. A 4 MB transfer leaves the card stuck busy
        # and the health page aborts at 8 seconds. 256 KB finishes.
        mb_s, how = _read_speed_bytes(dev, 256 * 1024, 32 * 65536)
    mounted = bool(card.get("mount"))
    full = bool(card.get("full"))
    speed = "%.0f MB/s" % mb_s if mb_s else ("full" if full else "not mounted")
    seen = card.get("detect") or ""
    if mounted:
        hint = card.get("name") or "mounted"
    elif seen == "inserted":
        hint = "switch closed, no disk"
        seen = "switch closed"
    elif seen == "empty":
        hint = "slot empty"
    else:
        hint = "no disk"
    return _section("microSD", mounted and full, speed, hint, [
        ("detect", seen),
        ("name", card.get("name") or ""),
        ("card", _gib(int(card.get("card_bytes") or 0))),
        ("filesystem", card.get("fstype") or ""),
        ("mount", card.get("mount") or ""),
        ("filesystem size", _gib(int(card.get("fs_bytes") or 0))),
        ("free", _gib(int(card.get("free_bytes") or 0))),
        ("read", ("%.1f MB/s %s" % (mb_s, how)) if mb_s else ""),
        ("full card", "yes" if full else "no"),
        ("note", card.get("error") or ""),
    ] + (_sd_contents(str(card.get("mount"))) if mounted else [("contents", "not mounted")]))


def part_encoder(shared, latest, lock) -> dict:
    enc = os.path.exists("/oem/usr/bin/mpi_enc_test")
    kmpp = "kmpp" in _text("/proc/modules")
    stat = _stat(latest, lock)
    enc_ms = stat.get("enc_ms")
    ok = enc and kmpp
    speed = "ready" if ok else "missing"
    return _section("Encoder", ok, speed, "HEVC", [
        ("mpi_enc_test", "present" if enc else "missing"),
        ("kmpp", "loaded" if kmpp else "not loaded"),
        ("last encode", (str(enc_ms) + " ms") if enc_ms else "idle"),
    ])


def part_led(shared, latest, lock) -> dict:
    t0 = time.monotonic()
    text = ""
    deadline = time.monotonic() + 4.0
    while time.monotonic() < deadline:
        text = _text(str(FLASH))
        if text.startswith("done"):
            break
        time.sleep(0.05)
    colors = text[5:].strip() if text.startswith("done") else ""
    elapsed = time.monotonic() - t0
    names = colors.split()
    ok = len(names) >= 7
    return _section("LED", ok, "%d colors" % len(names), "walked", [
        ("sequence", colors or text or "no reply"),
        ("wait", "%.2f s" % elapsed),
        ("state after", _text("/tmp/ego-led-state")),
    ])


PARTS = {
    "board": part_board,
    "usb": part_usb,
    "cameras": part_cameras,
    "trigger": part_trigger,
    "imu": part_imu,
    "depth": part_depth,
    "wifi": part_wifi,
    "ble": part_ble,
    "emmc": part_emmc,
    "sd": part_sd,
    "encoder": part_encoder,
    "led": part_led,
}


def run_part(name: str, shared, latest, lock) -> dict:
    fn = PARTS.get(name)
    if fn is None:
        return _section(name or "Health", False, "", "", [("error", "unknown part")])
    try:
        return fn(shared, latest, lock)
    except Exception as exc:
        return _section(name, False, "", "", [("error", str(exc))])


def run(shared, latest, lock) -> dict:
    led_go()
    sections = [run_part(name, shared, latest, lock) for name in PARTS]
    return {"ok": all(s["ok"] for s in sections), "sections": sections}
