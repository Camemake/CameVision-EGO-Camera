"""Depth-only RTSP webcam. One picture at a time. The URL picks accuracy and color."""
from __future__ import annotations

import socket
import struct
import threading
import time

PORT = 8554
RTP_PORT = 8556
ACC = {"fast": "fast", "balanced": "mid", "mid": "mid", "fine": "fine"}
COLORS = ("jet", "gray", "heat", "white")
_SESS = 0
_SESS_LOCK = threading.Lock()
_rtp_sock = None
_rtp_lock = threading.Lock()


def _next_session() -> int:
    global _SESS
    with _SESS_LOCK:
        _SESS += 1
        return _SESS


def _rtp_socket():
    """One socket, bound to the port named in SETUP. VLC only accepts packets from that port."""
    global _rtp_sock
    with _rtp_lock:
        if _rtp_sock is None:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1024 * 1024)
            sock.bind(("0.0.0.0", RTP_PORT))
            _rtp_sock = sock
        return _rtp_sock


def _next_message(buf: bytes):
    if b"\r\n\r\n" not in buf:
        return None, buf
    raw, rest = buf.split(b"\r\n\r\n", 1)
    text = raw.decode("utf-8", "replace")
    length = 0
    for line in text.split("\r\n")[1:]:
        if line.lower().startswith("content-length:"):
            try:
                length = int(line.split(":", 1)[1].strip() or "0")
            except ValueError:
                length = 0
    if len(rest) < length:
        return None, buf
    return text, rest[length:]


def parse_target(url: str):
    text = url.split("?", 1)[0].strip()
    if "://" in text:
        text = text.split("://", 1)[1]
        text = text.split("/", 1)[1] if "/" in text else ""
    parts = [bit for bit in text.split("/") if bit]
    if len(parts) >= 3 and parts[0] == "depth" and parts[1] in ACC and parts[2] in COLORS:
        return ACC[parts[1]], parts[2]
    return None


def _jpeg_parts(jpg: bytes):
    width = height = 0
    tables = bytearray()
    i = 2
    while i + 4 < len(jpg):
        if jpg[i] != 0xFF:
            i += 1
            continue
        mark = jpg[i + 1]
        if mark in (0xD8, 0xD9, 0x01) or 0xD0 <= mark <= 0xD7:
            i += 2
            continue
        length = int.from_bytes(jpg[i + 2 : i + 4], "big")
        if length < 2 or i + 2 + length > len(jpg):
            return 0, 0, b"", b""
        body = jpg[i + 4 : i + 2 + length]
        if mark == 0xC0 and len(body) >= 5:
            height = int.from_bytes(body[1:3], "big")
            width = int.from_bytes(body[3:5], "big")
        elif mark == 0xDB:
            # RFC 2435 wants the raw 64-byte tables, without the JPEG id byte.
            j = 0
            while j + 65 <= len(body):
                tables += body[j + 1 : j + 65]
                j += 65
            if j == 0 and len(body) in (64, 128):
                tables += body
        elif mark == 0xDA:
            scan = jpg[i + 2 + length :]
            if scan.endswith(b"\xff\xd9"):
                scan = scan[:-2]
            return width, height, bytes(tables), scan
        i += 2 + length
    return 0, 0, b"", b""


def _rtp(seq: int, stamp: int, marker: bool, payload: bytes, ssrc: int) -> bytes:
    return struct.pack(
        ">BBHII",
        0x80,
        (0x80 if marker else 0x00) | 26,
        seq & 0xFFFF,
        stamp & 0xFFFFFFFF,
        ssrc & 0xFFFFFFFF,
    ) + payload


def _jpeg_header(offset: int, width: int, height: int) -> bytes:
    return bytes(
        (
            0,
            (offset >> 16) & 255,
            (offset >> 8) & 255,
            offset & 255,
            1,
            128,
            (width // 8) & 255,
            (height // 8) & 255,
        )
    )


def _packets(jpg: bytes, seq: int, stamp: int, ssrc: int):
    width, height, tables, scan = _jpeg_parts(jpg)
    tables = tables[:128]
    if not scan or width < 8 or height < 8 or len(tables) not in (64, 128):
        return []
    qhead = struct.pack(">BBH", 0, 0, len(tables)) + tables
    out = []
    offset = 0
    first = True
    while offset < len(scan) or first:
        room = 1400
        extra = _jpeg_header(offset, width, height)
        chunk_room = room - len(extra)
        prefix = b""
        if first:
            prefix = qhead
            chunk_room -= len(prefix)
        chunk_room = max(1, chunk_room)
        chunk = scan[offset : offset + chunk_room]
        offset += len(chunk)
        marker = offset >= len(scan)
        out.append((seq, _rtp(seq, stamp, marker, extra + prefix + chunk, ssrc)))
        seq = (seq + 1) & 0xFFFF
        first = False
        if not chunk:
            break
    return out


def _select(shared, acc: str, color: str) -> None:
    shared["depth_acc"] = acc
    shared["depth_color"] = color
    shared["depth_rtsp"] = True
    shared["_depth_next"] = 0.0


class _Client(threading.Thread):
    def __init__(self, conn, addr, shared, latest, lock, stop):
        super().__init__(daemon=True)
        self.conn = conn
        self.addr = addr
        self.shared = shared
        self.latest = latest
        self.lock = lock
        self.stop = stop
        self.send_lock = threading.Lock()
        self.playing = False
        self.tcp = False
        self.udp = None
        self.udp_addr = None
        self.owns_udp = False
        self.seq = 0
        self.seen = -1
        self.ssrc = 0x43564547
        self.session = str(_next_session())
        self.target = None

    def run(self) -> None:
        buf = b""
        try:
            self.conn.settimeout(0.05)
            while not self.stop.is_set():
                try:
                    chunk = self.conn.recv(4096)
                except socket.timeout:
                    continue
                if not chunk:
                    break
                buf += chunk
                while True:
                    msg, buf = _next_message(buf)
                    if msg is None:
                        break
                    self._handle(msg)
        except Exception:
            pass
        finally:
            self.playing = False
            try:
                self.conn.close()
            except Exception:
                pass
            if self.owns_udp and self.udp is not None:
                try:
                    self.udp.close()
                except Exception:
                    pass

    def _handle(self, text: str) -> None:
        lines = text.split("\r\n")
        if not lines or " " not in lines[0]:
            return
        bits = lines[0].split(" ")
        method, url = bits[0], bits[1]
        headers = {}
        for line in lines[1:]:
            if ":" in line:
                key, val = line.split(":", 1)
                headers[key.strip().lower()] = val.strip()
        cseq = headers.get("cseq", "1")
        if method == "OPTIONS":
            self._reply(
                cseq,
                200,
                "OK",
                {"Public": "OPTIONS, DESCRIBE, SETUP, PLAY, GET_PARAMETER, TEARDOWN"},
            )
            return
        if method == "DESCRIBE":
            picked = parse_target(url)
            if picked is None:
                self._reply(cseq, 404, "Not Found", {})
                return
            self.target = picked
            sdp = (
                "v=0\r\n"
                "o=- 0 0 IN IP4 0.0.0.0\r\n"
                "s=CameVision depth\r\n"
                "t=0 0\r\n"
                "a=control:*\r\n"
                "m=video 0 RTP/AVP 26\r\n"
                "a=rtpmap:26 JPEG/90000\r\n"
                "a=control:track1\r\n"
                "a=framerate:15\r\n"
            ).encode()
            self._reply(
                cseq,
                200,
                "OK",
                {"Content-Base": url if url.endswith("/") else url + "/", "Content-Type": "application/sdp"},
                sdp,
            )
            return
        if method == "SETUP":
            transport = headers.get("transport", "")
            if "TCP" in transport.upper():
                self.tcp = True
                reply = "RTP/AVP/TCP;unicast;interleaved=0-1"
            else:
                ports = "5000-5001"
                for bit in transport.split(";"):
                    if bit.strip().startswith("client_port="):
                        ports = bit.split("=", 1)[1]
                host = self.addr[0]
                rtp_port = int(ports.split("-", 1)[0])
                self.udp = _rtp_socket()
                self.udp_addr = (host, rtp_port)
                reply = "RTP/AVP;unicast;client_port=%s;server_port=%d-%d" % (
                    ports,
                    RTP_PORT,
                    RTP_PORT + 1,
                )
            self._reply(
                cseq,
                200,
                "OK",
                {"Transport": reply, "Session": self.session + ";timeout=60"},
            )
            return
        if method == "PLAY":
            picked = parse_target(url) or self.target
            if picked is None:
                self._reply(cseq, 404, "Not Found", {})
                return
            _select(self.shared, picked[0], picked[1])
            self.playing = True
            self._ensure_pump()
            self._reply(
                cseq,
                200,
                "OK",
                {
                    "Session": self.session + ";timeout=60",
                    "Range": "npt=0.000-",
                    "RTP-Info": "url=%s;seq=%d;rtptime=%d"
                    % (url, self.seq, int(time.monotonic() * 90000) & 0xFFFFFFFF),
                },
            )
            return
        if method in ("GET_PARAMETER", "SET_PARAMETER", "PAUSE"):
            self._reply(cseq, 200, "OK", {"Session": self.session + ";timeout=60"})
            return
        if method == "TEARDOWN":
            self.playing = False
            self._reply(cseq, 200, "OK", {"Session": self.session})
            return
        self._reply(cseq, 405, "Method Not Allowed", {})

    def _reply(self, cseq: str, code: int, reason: str, headers: dict, body: bytes = b"") -> None:
        lines = ["RTSP/1.0 %d %s" % (code, reason), "CSeq: " + cseq, "Server: CameVision"]
        for key, val in headers.items():
            lines.append("%s: %s" % (key, val))
        if body:
            lines.append("Content-Length: %d" % len(body))
        data = ("\r\n".join(lines) + "\r\n\r\n").encode() + body
        with self.send_lock:
            try:
                self.conn.sendall(data)
            except OSError:
                self.playing = False

    def _ensure_pump(self) -> None:
        thread = getattr(self, "_pump_thread", None)
        if thread is not None and thread.is_alive():
            return
        self._pump_thread = threading.Thread(target=self._pump, daemon=True)
        self._pump_thread.start()

    def _pump(self) -> None:
        while not self.stop.is_set() and self.playing:
            if not self._send_frame():
                time.sleep(0.002)

    def _send_frame(self) -> bool:
        with self.lock:
            seq = int(self.shared.get("live_seq_xyz") or 0)
            jpg = self.latest.get("xyz") or b""
        if not jpg or seq == self.seen:
            return False
        self.seen = seq
        stamp = int(time.monotonic() * 90000) & 0xFFFFFFFF
        packets = _packets(jpg, self.seq, stamp, self.ssrc)
        if not packets:
            return False
        self.seq = (packets[-1][0] + 1) & 0xFFFF
        for i, (_seq, pkt) in enumerate(packets):
            if self.tcp:
                frame = b"$" + bytes((0,)) + struct.pack(">H", len(pkt)) + pkt
                with self.send_lock:
                    try:
                        self.conn.sendall(frame)
                    except OSError:
                        self.playing = False
                        return False
            elif self.udp is not None and self.udp_addr is not None:
                try:
                    self.udp.sendto(pkt, self.udp_addr)
                except OSError:
                    return False
                if (i & 7) == 7:
                    time.sleep(0.001)
        return True


def _arm(shared) -> None:
    acc = str(shared.get("depth_acc") or "fast")
    if acc not in ("fast", "mid", "fine"):
        acc = "fast"
    color = str(shared.get("depth_color") or "jet")
    if color not in COLORS:
        color = "jet"
    shared["depth_acc"] = acc
    shared["depth_color"] = color
    shared["depth_rtsp"] = True
    shared["_depth_next"] = 0.0


def serve(shared, latest, lock, stop) -> None:
    """Keep listening, and keep making the depth picture, until the switch is turned off."""
    _arm(shared)
    while not stop.is_set():
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(("0.0.0.0", PORT))
            sock.listen(4)
            sock.settimeout(1.0)
            print("depth rtsp :%d" % PORT, flush=True)
            while not stop.is_set():
                try:
                    conn, addr = sock.accept()
                except socket.timeout:
                    continue
                except OSError:
                    break
                _Client(conn, addr, shared, latest, lock, stop).start()
        except Exception as exc:
            print("depth rtsp", type(exc).__name__, exc, flush=True)
            time.sleep(1.0)
        finally:
            try:
                sock.close()
            except OSError:
                pass
