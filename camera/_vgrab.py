#!/usr/bin/env python3
# Minimal V4L2 MPLANE MMAP frame grabber (aarch64). Ground-truth frame counter/timer.
import ctypes, fcntl, mmap, os, select, struct, time

VIDIOC_QUERYBUF  = 0xC0585609
VIDIOC_QBUF      = 0xC058560F
VIDIOC_DQBUF     = 0xC0585611
VIDIOC_REQBUFS   = 0xC0145608
VIDIOC_STREAMON  = 0x40045612
VIDIOC_STREAMOFF = 0x40045613
BT_MPLANE = 9          # V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
MEM_MMAP = 1

# v4l2_buffer offsets (aarch64)
O_INDEX, O_TYPE, O_BYTESUSED, O_SEQ, O_MEMORY, O_PLANES, O_LENGTH = 0, 4, 8, 56, 60, 64, 72
BUF_LEN = 88
# v4l2_plane offsets
P_BYTESUSED, P_LENGTH, P_MEMOFFSET = 0, 4, 8
PLANE_LEN = 60

class Grabber:
    def __init__(self, dev, nbuf=4, kernel_timestamps=False):
        self.dev = dev
        self.fd = os.open(dev, os.O_RDWR | os.O_NONBLOCK)
        self.nbuf = nbuf
        self.kernel_timestamps = kernel_timestamps
        self.timestamp_flags = 0
        self.maps = []
        self.streaming = False
        self._plane = bytearray(PLANE_LEN)
        self._plane_addr = ctypes.addressof(ctypes.c_char.from_buffer(self._plane))

    def _mkbuf(self, idx):
        b = bytearray(BUF_LEN)
        struct.pack_into("<I", b, O_INDEX, idx)
        struct.pack_into("<I", b, O_TYPE, BT_MPLANE)
        struct.pack_into("<I", b, O_MEMORY, MEM_MMAP)
        struct.pack_into("<Q", b, O_PLANES, self._plane_addr)
        struct.pack_into("<I", b, O_LENGTH, 1)
        return b

    def _reqbufs(self):
        req = bytearray(20)
        struct.pack_into("<IIII", req, 0, self.nbuf, BT_MPLANE, MEM_MMAP, 0)
        fcntl.ioctl(self.fd, VIDIOC_REQBUFS, req, True)
        return struct.unpack_from("<I", req, 0)[0]

    def _time(self, buf):
        if not self.kernel_timestamps:
            return time.monotonic()
        self.timestamp_flags = struct.unpack_from("<I", buf, 12)[0] & 0x0007e000
        sec, usec = struct.unpack_from("<qq", buf, 24)
        if self.timestamp_flags & 0xe000 != 0x2000 or not sec:
            raise RuntimeError(f"{self.dev}: no V4L2 monotonic timestamp")
        return sec + usec / 1e6

    def start(self):
        n = self._reqbufs()
        self.maps = []
        for i in range(n):
            self._plane = bytearray(PLANE_LEN)
            self._plane_addr = ctypes.addressof(ctypes.c_char.from_buffer(self._plane))
            b = self._mkbuf(i)
            fcntl.ioctl(self.fd, VIDIOC_QUERYBUF, b, True)
            length = struct.unpack_from("<I", self._plane, P_LENGTH)[0]
            offset = struct.unpack_from("<I", self._plane, P_MEMOFFSET)[0]
            m = mmap.mmap(self.fd, length, mmap.MAP_SHARED,
                          mmap.PROT_READ | mmap.PROT_WRITE, offset=offset)
            self.maps.append((m, length))
        for i in range(n):
            self._plane = bytearray(PLANE_LEN)
            self._plane_addr = ctypes.addressof(ctypes.c_char.from_buffer(self._plane))
            fcntl.ioctl(self.fd, VIDIOC_QBUF, self._mkbuf(i), True)
        fcntl.ioctl(self.fd, VIDIOC_STREAMON, struct.pack("<i", BT_MPLANE))
        self.streaming = True

    def grab(self, timeout=1.0):
        r, _, _ = select.select([self.fd], [], [], timeout)
        if not r:
            return None
        self._plane = bytearray(PLANE_LEN)
        self._plane_addr = ctypes.addressof(ctypes.c_char.from_buffer(self._plane))
        b = self._mkbuf(0)
        try:
            fcntl.ioctl(self.fd, VIDIOC_DQBUF, b, True)
        except OSError:
            return None
        t = self._time(b)
        idx = struct.unpack_from("<I", b, O_INDEX)[0]
        seq = struct.unpack_from("<I", b, O_SEQ)[0]
        busd = struct.unpack_from("<I", self._plane, P_BYTESUSED)[0]
        # requeue
        self._plane = bytearray(PLANE_LEN)
        self._plane_addr = ctypes.addressof(ctypes.c_char.from_buffer(self._plane))
        try:
            fcntl.ioctl(self.fd, VIDIOC_QBUF, self._mkbuf(idx), True)
        except OSError:
            pass
        return (t, seq, busd)

    def grab_data(self, timeout=1.0):
        # like grab() but also returns the frame bytes (read before requeue)
        r, _, _ = select.select([self.fd], [], [], timeout)
        if not r:
            return None
        self._plane = bytearray(PLANE_LEN)
        self._plane_addr = ctypes.addressof(ctypes.c_char.from_buffer(self._plane))
        b = self._mkbuf(0)
        try:
            fcntl.ioctl(self.fd, VIDIOC_DQBUF, b, True)
        except OSError:
            return None
        t = self._time(b)
        idx = struct.unpack_from("<I", b, O_INDEX)[0]
        seq = struct.unpack_from("<I", b, O_SEQ)[0]
        busd = struct.unpack_from("<I", self._plane, P_BYTESUSED)[0]
        data = bytes(self.maps[idx][0][:busd])
        self._plane = bytearray(PLANE_LEN)
        self._plane_addr = ctypes.addressof(ctypes.c_char.from_buffer(self._plane))
        try:
            fcntl.ioctl(self.fd, VIDIOC_QBUF, self._mkbuf(idx), True)
        except OSError:
            pass
        return (t, seq, busd, data)

    def stop(self):
        if self.streaming:
            try: fcntl.ioctl(self.fd, VIDIOC_STREAMOFF, struct.pack("<i", BT_MPLANE))
            except OSError: pass
            self.streaming = False
        for m, _ in self.maps:
            try: m.close()
            except Exception: pass
        self.maps = []

    def close(self):
        self.stop()
        try: os.close(self.fd)
        except Exception: pass

if __name__ == "__main__":
    import sys
    dev = sys.argv[1] if len(sys.argv) > 1 else "/dev/video1"
    dur = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0
    g = Grabber(dev); g.start()
    print("started %s: %d bufs, plane length=%d" % (dev, len(g.maps), g.maps[0][1]))
    t0 = time.monotonic(); frames = []
    while time.monotonic() - t0 < dur:
        r = g.grab(timeout=0.5)
        if r: frames.append(r)
    g.stop()
    if frames:
        base = frames[0][0]
        deltas = [round((frames[i+1][0]-frames[i][0])*1000, 2) for i in range(len(frames)-1)]
        print("frames=%d bytesused=%d seq0=%d" % (len(frames), frames[0][2], frames[0][1]))
        print("deltas(ms)=%s" % deltas[:40])
    else:
        print("frames=0 (GATED)")
    g.close()
