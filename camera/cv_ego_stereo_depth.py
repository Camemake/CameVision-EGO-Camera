#!/usr/bin/env python3
"""Millimetre depth from both SC233HGS eyes and this board's stereo calibration.

This is the example module. The live page leaves stereo measuring off.
CAM0 is the calibration left eye. CAM1 is the calibration right eye.
The finished file is /userdata/camevision/charuco_calib.json. This module
does not invent a calibration and does not read another board's solve.
"""
from __future__ import annotations

import json
import os

import cv2
import numpy as np

CAL_PATHS = (
    "/userdata/camevision/charuco_calib.json",
    "/userdata/charuco_calib.json",
)
MATCH_W, MATCH_H = 640, 400
NUM_DISP = 64
BLOCK = 5
MIN_MM = 200.0
MAX_MM = 8000.0
MARKS = (("1", 0.25, 0.25), ("2", 0.75, 0.25), ("3", 0.50, 0.50), ("4", 0.25, 0.75), ("5", 0.75, 0.75))


def load_charuco(path: str | None = None) -> dict | None:
    """Load the finished stereo fisheye solve for this board."""
    paths = (path,) if path else CAL_PATHS
    for cand in paths:
        if not cand or not os.path.isfile(cand):
            continue
        try:
            with open(cand, encoding="utf-8") as fh:
                data = json.load(fh)
        except (OSError, ValueError):
            continue
        if not isinstance(data, dict):
            continue
        if data.get("model") != "fisheye":
            continue
        if not isinstance(data.get("K_left"), list) or not isinstance(data.get("K_right"), list):
            continue
        if not isinstance(data.get("T_mm"), list) or len(data.get("T_mm") or []) < 3:
            continue
        data["_path"] = cand
        return data
    return None


def _as_k(raw) -> np.ndarray:
    return np.asarray(raw, dtype=np.float64).reshape(3, 3)


def _as_d(raw) -> np.ndarray:
    return np.asarray(raw, dtype=np.float64).reshape(4, 1)


def _scale_k(k: np.ndarray, src_w: float, src_h: float, dst_w: float, dst_h: float) -> np.ndarray:
    out = np.array(k, dtype=np.float64, copy=True)
    out[0, :] *= float(dst_w) / float(src_w)
    out[1, :] *= float(dst_h) / float(src_h)
    out[2, 2] = 1.0
    return out


class StereoDepth:
    """Rectify both eyes with the board solve and turn disparity into millimetres."""

    def __init__(self, calib: dict | None = None, width: int = MATCH_W, height: int = MATCH_H):
        self.calib = calib if calib is not None else load_charuco()
        if not self.calib:
            raise RuntimeError("no finished stereo calibration")
        image = self.calib.get("image") or [1920, 1200]
        src_w = float(image[0] if len(image) >= 1 else 1920)
        src_h = float(image[1] if len(image) >= 2 else 1200)
        self.src_w = src_w
        self.src_h = src_h
        self.w = int(width)
        self.h = int(height)
        k1 = _scale_k(_as_k(self.calib["K_left"]), src_w, src_h, self.w, self.h)
        k2 = _scale_k(_as_k(self.calib["K_right"]), src_w, src_h, self.w, self.h)
        d1 = _as_d(self.calib["D_left"])
        d2 = _as_d(self.calib["D_right"])
        r = np.asarray(self.calib["R"], dtype=np.float64).reshape(3, 3)
        t = np.asarray(self.calib["T_mm"], dtype=np.float64).reshape(3, 1)
        self.k1, self.d1, self.k2, self.d2 = k1, d1, k2, d2
        self.r1, self.r2, self.p1, self.p2, self.q = cv2.fisheye.stereoRectify(
            k1,
            d1,
            k2,
            d2,
            (self.w, self.h),
            r,
            t,
            flags=cv2.fisheye.CALIB_ZERO_DISPARITY,
            newImageSize=(self.w, self.h),
            balance=0.0,
            fov_scale=1.0,
        )
        self.map1 = cv2.fisheye.initUndistortRectifyMap(
            k1, d1, self.r1, self.p1, (self.w, self.h), cv2.CV_16SC2
        )
        self.map2 = cv2.fisheye.initUndistortRectifyMap(
            k2, d2, self.r2, self.p2, (self.w, self.h), cv2.CV_16SC2
        )
        self.matcher = cv2.StereoSGBM_create(
            minDisparity=0,
            numDisparities=NUM_DISP,
            blockSize=BLOCK,
            P1=8 * BLOCK * BLOCK,
            P2=32 * BLOCK * BLOCK,
            disp12MaxDiff=1,
            uniquenessRatio=8,
            speckleWindowSize=80,
            speckleRange=2,
            preFilterCap=31,
            mode=cv2.STEREO_SGBM_MODE_HH4,
        )
        self.fx = float(self.p1[0, 0])
        self.baseline_mm = float(self.calib.get("baseline_mm") or np.linalg.norm(t))
        self.path = str(self.calib.get("_path") or "")

    def match(self, gray0, gray1) -> dict:
        """Return a millimetre map in the raw CAM0 orientation, at match size."""
        left = np.asarray(gray0, dtype=np.uint8)
        right = np.asarray(gray1, dtype=np.uint8)
        if left.shape[1] != self.w or left.shape[0] != self.h:
            left = cv2.resize(left, (self.w, self.h), interpolation=cv2.INTER_AREA)
        if right.shape[1] != self.w or right.shape[0] != self.h:
            right = cv2.resize(right, (self.w, self.h), interpolation=cv2.INTER_AREA)
        rec0 = cv2.remap(left, self.map1[0], self.map1[1], cv2.INTER_LINEAR)
        rec1 = cv2.remap(right, self.map2[0], self.map2[1], cv2.INTER_LINEAR)
        raw = self.matcher.compute(rec0, rec1)
        disp = raw.astype(np.float32) / 16.0
        disp[disp < 0.5] = 0.0
        # fisheye stereoRectify stores a signed Q. Distance is fx * baseline / disparity.
        z_rect = np.zeros(disp.shape, np.float32)
        good = disp >= 0.5
        z_rect[good] = (self.fx * self.baseline_mm) / disp[good]
        z_rect[(z_rect < MIN_MM) | (z_rect > MAX_MM)] = 0.0
        inv_x, inv_y = self._raw_from_rect_maps()
        z_raw = cv2.remap(z_rect, inv_x, inv_y, cv2.INTER_NEAREST)
        z_raw[~np.isfinite(z_raw)] = 0.0
        z_raw[(z_raw < MIN_MM) | (z_raw > MAX_MM)] = 0.0
        return {
            "mm": z_raw,
            "mm_rect": z_rect,
            "disp": disp,
            "rec0": rec0,
            "rec1": rec1,
        }

    def _raw_from_rect_maps(self):
        cached = getattr(self, "_inv_maps", None)
        if cached is not None:
            return cached
        # Build a reverse map: each raw CAM0 pixel looks up the rectified depth.
        grid_x, grid_y = np.meshgrid(
            np.arange(self.w, dtype=np.float32),
            np.arange(self.h, dtype=np.float32),
        )
        raw_pts = np.stack((grid_x, grid_y), axis=-1).reshape(-1, 1, 2)
        rect_pts = cv2.fisheye.undistortPoints(
            raw_pts, self.k1, self.d1, R=self.r1, P=self.p1
        ).reshape(self.h, self.w, 2)
        self._inv_maps = (
            np.ascontiguousarray(rect_pts[:, :, 0]),
            np.ascontiguousarray(rect_pts[:, :, 1]),
        )
        return self._inv_maps

    def sample_raw(self, mm_map, x: float, y: float, raw_w: float, raw_h: float) -> float | None:
        """Read millimetres at a raw CAM0 pixel."""
        if mm_map is None or getattr(mm_map, "size", 0) < 20:
            return None
        mh, mw = mm_map.shape[:2]
        px = int(round(float(x) * (mw - 1) / max(1.0, float(raw_w) - 1.0)))
        py = int(round(float(y) * (mh - 1) / max(1.0, float(raw_h) - 1.0)))
        px = min(mw - 1, max(0, px))
        py = min(mh - 1, max(0, py))
        for radius in (4, 8, 12):
            patch = mm_map[max(0, py - radius) : py + radius + 1, max(0, px - radius) : px + radius + 1]
            good = patch[patch >= MIN_MM]
            if good.size >= 3:
                return float(np.median(good))
        return None

    def turn_map(self, mm_map, rot: int):
        if rot == 180:
            return np.ascontiguousarray(np.rot90(mm_map, 2))
        if rot == 90:
            return np.ascontiguousarray(np.rot90(mm_map, 3))
        if rot == 270:
            return np.ascontiguousarray(np.rot90(mm_map, 1))
        return mm_map

    def five_points(self, mm_map, rot: int = 0) -> tuple[list, float | None]:
        shown = self.turn_map(mm_map, rot)
        h, w = int(shown.shape[0]), int(shown.shape[1])

        def med(fx, fy):
            x = int(round(float(fx) * (w - 1)))
            y = int(round(float(fy) * (h - 1)))
            for radius in (4, 8, 12):
                patch = shown[max(0, y - radius) : y + radius + 1, max(0, x - radius) : x + radius + 1]
                good = patch[patch >= MIN_MM]
                if good.size >= 3:
                    return float(np.median(good))
            return None

        points = []
        for pid, fx, fy in MARKS:
            val = med(fx, fy)
            points.append(
                {
                    "id": pid,
                    "x": fx,
                    "y": fy,
                    "v": None if val is None else round(val, 0),
                    "u": "mm",
                }
            )
        center = med(0.50, 0.50)
        return points, center


def add_pose_mm(pose: dict, stereo: StereoDepth, mm_map, raw_w: int, raw_h: int) -> dict:
    """Attach stereo millimetres to elbows, wrists, landmarks, and fingertips."""
    if pose is None or mm_map is None:
        return pose

    def one(x, y):
        val = stereo.sample_raw(mm_map, x, y, raw_w, raw_h)
        return None if val is None else int(round(val))

    for arm in pose.get("arms") or []:
        arm["elbow_mm"] = one(arm["elbow"][0], arm["elbow"][1])
        arm["wrist_mm"] = one(arm["wrist"][0], arm["wrist"][1])
    for hand in pose.get("hands") or []:
        marks = []
        for x, y in hand.get("landmarks") or []:
            marks.append(one(x, y))
        hand["landmarks_mm"] = marks
        hand["wrist_mm"] = one(hand["wrist"][0], hand["wrist"][1]) if hand.get("wrist") else None
        for tip in hand.get("tips") or []:
            tip["mm"] = one(tip["x"], tip["y"])
    pose["depth"] = "stereo"
    pose["baseline_mm"] = round(float(stereo.baseline_mm), 2)
    return pose
