#!/usr/bin/env python3
"""AR0235-specific controls and capture lifecycle for the shared viewer."""
import json
import os
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

from ar0235_live import FPS_VTS, GAINS, capture, sensor_subdev

HERE = Path(__file__).resolve().parent
SETTINGS = Path("/userdata/camevision/ar0235-picture.json")
EXPOSURES = (48, 320, 800, 2922)
LINE_MS = 2304 / 336_600_000 * 1000
MIN_GAIN_CODE, MAX_GAIN_CODE, MAX_DIGITAL = 2, 31, 4.0
HEIGHT = 1200


def detected():
    try:
        return all(sensor_subdev(eye) for eye in (0, 1))
    except (OSError, RuntimeError):
        return False


class Cameras:
    def __init__(self, on_frame, config=SETTINGS):
        self.on_frame = on_frame
        self.config = config
        self.lock = threading.RLock()
        self.closing = False
        self.stop = threading.Event()
        self.capture_threads = []
        self.job = None
        self.exposure = 800
        self.fps = 30
        self.vts = FPS_VTS[60]
        self.gain = 2
        self.digital = 1.0
        self.light = "50"
        self.auto = False
        self.backlight = False
        self.applied = [None, None]
        self.next_meter = 0.0
        self.live_exposure = self.exposure
        self.errors = ["", ""]
        self.hdr_state = "idle"
        self.hdr_error = ""
        self.hdr_images = ()
        try:
            data = json.loads(config.read_text(encoding="utf-8"))
            self.exposure, self.gain, self.digital, self.light, self.auto, self.backlight = self.validate(data)
            self.live_exposure = self.exposure
        except (OSError, TypeError, ValueError):
            pass

    def validate(self, data):
        if not isinstance(data, dict):
            raise ValueError("invalid picture settings")
        lines = (round(float(data["exposure_ms"]) / LINE_MS) if "exposure_ms" in data
                 else int(data.get("exposure_lines", self.exposure)))
        gain = int(data.get("gain_code", self.gain))
        digital = float(data.get("dgain", self.digital))
        light = str(data.get("light", self.light))
        manual = {"exposure_ms", "exposure_lines", "gain_code", "dgain"} & data.keys()
        auto = data.get("auto", False if manual else self.auto)
        backlight = data.get("backlight", self.backlight)
        if not (1 <= lines <= self.vts - 1 and MIN_GAIN_CODE <= gain <= MAX_GAIN_CODE and 1 <= digital <= MAX_DIGITAL
                and light in ("50", "60") and auto in (True, False, "0", "1")
                and backlight in (True, False, "0", "1")):
            raise ValueError("AR0235 picture setting is out of range")
        return lines, gain, digital, light, auto in (True, "1"), backlight in (True, "1")

    def controls(self):
        return (self.live_exposure, self.gain, self.digital,
                2.0 if self.backlight else 1.0, self.vts - HEIGHT)

    def ae_status(self):
        def eye(values):
            lines, gain, digital, _ = (values or self.controls())[:4]
            return {"lines": lines, "ms": round(lines * LINE_MS, 4),
                    "gain_code": gain, "dgain": digital, "iso": None}
        return {"left": eye(self.applied[1]), "right": eye(self.applied[0]),
                "manual": int(not self.auto), "light": self.light, "fps": self.fps,
                "gain_code_min": MIN_GAIN_CODE, "gain_code_max": MAX_GAIN_CODE,
                "dgain_max": MAX_DIGITAL, "exposure_ms_max": round((self.vts - 1) * LINE_MS, 4)}

    def meter(self, pixels):
        if not self.auto or time.monotonic() < self.next_meter:
            return
        self.next_meter = time.monotonic() + 0.22
        import numpy as np
        y = np.frombuffer(pixels, dtype=np.uint8, count=1920 * 1200).reshape(1200, 1920)
        level = float(np.percentile(y[240:960:24, 384:1536:24], 55))
        if 110 <= level <= 132:
            return
        desired = max(1, min(self.vts - 1, int(self.live_exposure *
                     max(0.78, min(1.28, 121 / max(16, level))))))
        period = round(500 / int(self.light) / LINE_MS)
        if desired >= period:
            desired = max(period, min((self.vts - 1) // period * period,
                                      round(desired / period) * period))
        if self.auto:
            self.live_exposure = desired

    def public(self):
        with self.lock:
            return {"sensor": "AR0235", "exposure_lines": self.live_exposure,
                    "backlight": self.backlight, "errors": list(self.errors),
                    "hdr": self.hdr_state, "hdr_error": self.hdr_error}

    def start(self):
        with self.lock:
            if self.closing or self.hdr_state == "running":
                return
            self.stop = threading.Event()
            self.errors = ["", ""]
            self.applied = [None, None]
            self.capture_threads = [threading.Thread(
                target=self.run, args=(eye, self.stop), daemon=True,
            ) for eye in (0, 1)]
            for worker in self.capture_threads:
                worker.start()

    def run(self, eye, stop):
        while not stop.is_set():
            def pump(camera, timestamp, frame, dma_fd, size):
                self.errors[camera] = ""
                if camera == 0:
                    self.meter(frame)
                self.on_frame(camera, timestamp, frame, dma_fd, size)
            try:
                capture(eye, stop, None, on_buffer=pump, controls=self.controls,
                        applied=self.applied.__setitem__)
            except Exception as exc:
                self.errors[eye] = str(exc)
                print(f"AR0235 CAM{eye}: {exc}", flush=True)
                stop.wait(1)

    def stop_capture(self):
        self.stop.set()
        for worker in self.capture_threads:
            worker.join(timeout=5)
        if any(worker.is_alive() for worker in self.capture_threads):
            raise RuntimeError("live ISP still holds a camera device")
        self.capture_threads = []

    def update(self, data):
        with self.lock:
            if self.closing or self.hdr_state == "running":
                raise RuntimeError("picture controls are busy")
            settings = self.validate(data)
            if settings == (self.exposure, self.gain, self.digital, self.light, self.auto, self.backlight):
                return
            lines, gain, digital, light, auto, backlight = settings
            lines = min(lines, self.vts - 1)
            self.config.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8",
                                             dir=self.config.parent, delete=False) as handle:
                temp = Path(handle.name)
                json.dump({"exposure_lines": lines, "gain_code": gain, "dgain": digital,
                           "light": light, "auto": auto, "backlight": backlight}, handle)
            try:
                os.replace(temp, self.config)
                if not auto:
                    self.live_exposure = lines
                self.exposure, self.gain, self.digital, self.light, self.auto, self.backlight = settings
                Path("/userdata/ego-light.conf").write_text("light=%s\n" % light, encoding="utf-8")
            finally:
                temp.unlink(missing_ok=True)

    def set_fps(self, fps):
        fps = int(fps)
        if fps not in FPS_VTS:
            raise ValueError("AR0235 frame rate must be 15, 24, 30, or 60")
        with self.lock:
            if self.closing or self.hdr_state == "running":
                raise RuntimeError("picture controls are busy")
            if fps == self.fps:
                return
            running = bool(self.capture_threads)
            if running:
                self.stop_capture()
            self.fps = fps
            # Trigger rate sets the frame rate. Keep the sensor frame shorter
            # than the pulse period so a 30 Hz pulse is not cut in half.
            self.vts = FPS_VTS[60]
            self.exposure = min(self.exposure, self.vts - 1)
            self.live_exposure = min(self.live_exposure, self.vts - 1)
            if running:
                self.start()

    def request_hdr(self, rotate):
        with self.lock:
            if self.closing or self.hdr_state == "running":
                raise RuntimeError("HDR capture already running")
            self.hdr_state, self.hdr_error, self.hdr_images = "running", "", ()
            self.job = threading.Thread(target=self.render_hdr, args=(rotate,), daemon=True)
            self.job.start()

    def step(self, script, *args):
        with self.lock:
            if self.closing:
                raise RuntimeError("viewer is stopping")
        subprocess.run([sys.executable, "-u", str(HERE / script), *map(str, args)],
                       check=True, timeout=16)

    def render_hdr(self, rotate):
        images = ()
        error = ""
        try:
            import cv2
            from ar0235_bracket_preview import load_pair, merge, srgb
            with self.lock:
                self.stop_capture()
            with tempfile.TemporaryDirectory(prefix="ar0235-hdr-") as work:
                work = Path(work)
                for lines in EXPOSURES:
                    base = work / f"ar0235-backlight-{lines}"
                    self.step("ar0235_trigger_check.py", "--hz", 1, "--pulses", 2,
                              "--exposure-lines", lines, "--pair-prefix", base)
                    for eye, (red, blue) in enumerate(GAINS):
                        self.step("ar0235_isp_readback.py", eye, f"{base}-{eye}.raw",
                                  f"{base}-{eye}.nv12", "--wb", red, blue, "--black", 168)
                result = []
                for eye in (0, 1):
                    frames = ((n, *load_pair(work, n, eye)) for n in EXPOSURES)
                    radiance, _ = merge(frames, reference=800, line_offset=14)
                    mapped = 2 * radiance / (1 + 2 * radiance.max(axis=2, keepdims=True))
                    bgr = srgb(mapped)
                    if rotate in (90, 180, 270):
                        bgr = cv2.rotate(bgr, {
                            90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180,
                            270: cv2.ROTATE_90_COUNTERCLOCKWISE,
                        }[rotate])
                    ok, data = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 90])
                    if not ok:
                        raise RuntimeError("HDR JPEG encoder failed")
                    result.append(data.tobytes())
                images = tuple(result)
        except Exception as exc:
            error = str(exc)
        finally:
            with self.lock:
                self.hdr_images = images
                self.hdr_state = "failed" if error else "ready"
                self.hdr_error = error
                if not self.capture_threads:
                    self.start()

    def close(self):
        with self.lock:
            self.closing = True
            self.stop_capture()
