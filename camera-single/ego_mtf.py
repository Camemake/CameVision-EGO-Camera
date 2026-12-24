#!/usr/bin/env python3
"""ISO 12233 focus measurement for CameVision Ego.

The sheet in front of the camera is the enhanced eSFR chart: black frame,
15 slanted spiral squares, hyperbolic line wedges, two rising line scales
with numbers, a 20-step greyscale ring, and color patches. Focus comes from
the slanted edges, the line wedges, and the two rising scales. The greyscale
and the color patches are read on the same frame.
"""
from __future__ import annotations

import json
import os
import threading
import time
from collections import deque

W, H = 1920, 1200
KNOWN_SIZES = (
    (2592, 1944),
    (1920, 1200),
    (1296, 972),
    (1280, 800),
    (960, 600),
    (640, 480),
)
FOCUS_PATH = "/userdata/ego_focus.json"
DISTANCE_MM = 500
OVERSAMPLE = 4
# Soft / usable / good for this module, cycles/pixel, on the camera Y plane.
SOFT = 0.18
GOOD = 0.28
# Chart-referred outer/center MTF. The holding eye measured 0.69 on this fisheye.
# A flat chart does not make the outer field match the center.
FIELD_HOLD = 0.55
HIST = 5


def frame_size(frame) -> tuple[int, int]:
    """Width and height of a Y plane or an NV12 frame."""
    if getattr(frame, "ndim", 0) == 2:
        h, w = frame.shape[:2]
        return int(w), int(h)
    n = len(frame)
    for w, h in KNOWN_SIZES:
        if n == w * h or n == w * h * 3 // 2:
            return w, h
    for w, h in KNOWN_SIZES:
        if n >= w * h * 3 // 2:
            return w, h
    return W, H


def use_frame(frame) -> tuple[int, int]:
    global W, H
    W, H = frame_size(frame)
    return W, H


def _y(nv12, w: int = 0, h: int = 0):
    import numpy as np

    if not w or not h:
        w, h = frame_size(nv12)
    n = w * h
    buf = nv12[:n] if not isinstance(nv12, memoryview) else nv12[:n]
    return np.frombuffer(buf, dtype=np.uint8, count=n).reshape(h, w)


def _rgb(nv12, w: int = 0, h: int = 0):
    """Full color frame. The line and edge measures use luma; color needs chroma."""
    import numpy as np

    try:
        import cv2
    except Exception:
        return None
    if not w or not h:
        w, h = frame_size(nv12)
    n = w * h * 3 // 2
    if nv12 is None or len(nv12) < n:
        return None
    raw = np.frombuffer(nv12[:n], dtype=np.uint8).reshape(h * 3 // 2, w)
    return cv2.cvtColor(raw, cv2.COLOR_YUV2RGB_NV12)


def _centroids(roi, vertical: bool):
    import numpy as np

    img = roi.astype(np.float64)
    h, w = img.shape
    ys = []
    xs = []
    if vertical:
        axis = np.arange(w - 1, dtype=np.float64) + 0.5
        for y in range(h):
            row = img[y]
            # A row that never crosses the square edge must not enter the fit.
            if float(row.max() - row.min()) < 40.0:
                continue
            d = np.diff(row)
            mag = np.abs(d)
            s = mag.sum()
            if s < 12.0:
                continue
            xs.append(float(np.dot(axis, mag) / s))
            ys.append(float(y))
    else:
        axis = np.arange(h - 1, dtype=np.float64) + 0.5
        for x in range(w):
            col = img[:, x]
            if float(col.max() - col.min()) < 40.0:
                continue
            d = np.diff(col)
            mag = np.abs(d)
            s = mag.sum()
            if s < 12.0:
                continue
            ys.append(float(np.dot(axis, mag) / s))
            xs.append(float(x))
    if len(xs) < 16:
        return None
    return np.asarray(ys), np.asarray(xs)


def mtf50_roi(roi) -> dict | None:
    """Slanted-edge SFR on one edge strip. Original pixels, no warp."""
    import numpy as np

    if roi is None or roi.size < 300:
        return None
    p5, p95 = np.percentile(roi, (5, 95))
    if (p95 - p5) < 40:
        return None
    gx = np.abs(np.diff(roi.astype(np.float32), axis=1)).sum()
    gy = np.abs(np.diff(roi.astype(np.float32), axis=0)).sum()
    vertical = bool(gx >= gy)
    pair = _centroids(roi, vertical)
    if pair is None:
        return None
    ys, xs = pair
    if vertical:
        b, a = np.polyfit(ys, xs, 1)
        angle = abs(float(np.degrees(np.arctan(b))))
        resid = float(np.median(np.abs(xs - (a + b * ys))))
        nx, ny = 1.0, -b
    else:
        b, a = np.polyfit(xs, ys, 1)
        angle = abs(float(np.degrees(np.arctan(b))))
        resid = float(np.median(np.abs(ys - (a + b * xs))))
        nx, ny = -b, 1.0
    # A nearly axis-aligned edge does not give the slanted-edge sampling.
    # A fisheye edge bows. Fit that curve instead of rejecting the edge.
    if angle < 1.2 or angle > 24.0:
        return None
    curved = resid > 0.9
    if curved:
        if vertical:
            coef = np.polyfit(ys, xs, 2)
            curve_resid = float(np.median(np.abs(xs - np.polyval(coef, ys))))
        else:
            coef = np.polyfit(xs, ys, 2)
            curve_resid = float(np.median(np.abs(ys - np.polyval(coef, xs))))
        if curve_resid > 1.2:
            return None
    elif resid > 2.4:
        return None
    yy, xx = np.indices(roi.shape)
    if curved and vertical:
        slope = coef[1] + 2.0 * coef[0] * yy
        t = (xx - np.polyval(coef, yy)) / np.sqrt(1.0 + slope * slope)
    elif curved:
        slope = coef[1] + 2.0 * coef[0] * xx
        t = (yy - np.polyval(coef, xx)) / np.sqrt(1.0 + slope * slope)
    else:
        nlen = float(np.hypot(nx, ny)) or 1.0
        nx /= nlen
        ny /= nlen
        t = xx * nx + yy * ny
    t0 = float(t.min())
    span = float(t.max() - t0)
    if span < 8.0:
        return None
    osamp = OVERSAMPLE
    nb = int(span * osamp)
    if nb < 32:
        return None
    nb = min(nb, 1024)
    idx = np.clip(((t - t0) * osamp).astype(np.int32), 0, nb - 1)
    acc = np.bincount(idx.ravel(), weights=roi.astype(np.float64).ravel(), minlength=nb)
    cnt = np.bincount(idx.ravel(), minlength=nb).astype(np.float64)
    ok = cnt > 0
    if int(ok.sum()) < 24:
        return None
    esf = np.zeros(nb, dtype=np.float64)
    esf[ok] = acc[ok] / cnt[ok]
    if (~ok).any():
        good = np.flatnonzero(ok)
        esf[~ok] = np.interp(np.flatnonzero(~ok), good, esf[ok])
    kernel = np.array([1.0, 2.0, 1.0])
    kernel /= kernel.sum()
    esf = np.convolve(esf, kernel, mode="same")
    n = len(esf)
    sh = max(4, n // 8)
    left = float(np.median(esf[:sh]))
    right = float(np.median(esf[-sh:]))
    if abs(right - left) < 40.0:
        return None
    dark = esf[:sh] if left < right else esf[-sh:]
    # The dark shoulder must be the square, not the spiral rings.
    if float(np.std(dark)) > 14.0:
        return None
    mid = 0.5 * (left + right)
    cross = np.where((esf[:-1] - mid) * (esf[1:] - mid) <= 0)[0]
    cross = cross[(cross > 2) & (cross < n - 3)]
    if cross.size == 0:
        return None
    center = int(cross[np.argmin(np.abs(cross - n / 2.0))])
    half = int(10 * osamp)
    a0 = max(0, center - half)
    a1 = min(n, center + half + 1)
    win = esf[a0:a1]
    if len(win) < 24:
        return None
    lo, hi = (left, right) if left < right else (right, left)
    p10 = lo + 0.10 * (hi - lo)
    p90 = lo + 0.90 * (hi - lo)
    c10 = np.where((win[:-1] - p10) * (win[1:] - p10) <= 0)[0]
    c90 = np.where((win[:-1] - p90) * (win[1:] - p90) <= 0)[0]
    if c10.size == 0 or c90.size == 0:
        return None
    wc = len(win) // 2
    i10 = int(c10[np.argmin(np.abs(c10 - wc))])
    i90 = int(c90[np.argmin(np.abs(c90 - wc))])
    rise_px = abs(i90 - i10) / float(osamp)
    if rise_px < 0.35 or rise_px > 12.0:
        return None
    lsf = np.diff(win)
    # Keep the edge step. Subtracting the mean removes the DC that the
    # MTF is normalized by, and the curve then sits far above 1.
    ham = np.hamming(len(lsf))
    spec = np.abs(np.fft.rfft(lsf * ham))
    if spec[0] <= 1e-9:
        return None
    mtf = spec / spec[0]
    freq = np.fft.rfftfreq(len(lsf), d=1.0 / osamp)
    # ISO 12233 finite-difference correction, bin width 1/oversample.
    dx = 1.0 / osamp
    corr = np.ones_like(freq)
    nz = freq > 1e-9
    corr[nz] = np.abs((np.pi * freq[nz] * dx) / np.sin(np.pi * freq[nz] * dx))
    mtf = mtf * corr
    peak = float(np.max(mtf))
    # Sharpening lifts the curve. A peak far above that is a bad edge, not a lens.
    if peak > 8.0:
        return None

    def _at(f0: float) -> float:
        i = int(np.searchsorted(freq, f0))
        i = min(max(i, 1), len(mtf) - 1)
        f_a, f_b = float(freq[i - 1]), float(freq[i])
        m_a, m_b = float(mtf[i - 1]), float(mtf[i])
        if f_b == f_a:
            return m_b
        return m_a + (f0 - f_a) * (m_b - m_a) / (f_b - f_a)

    def _cross(level: float):
        below = np.where(mtf <= level)[0]
        below = below[below > 0]
        if below.size == 0:
            return None
        i = int(below[0])
        y0, y1 = float(mtf[i - 1]), float(mtf[i])
        x0, x1 = float(freq[i - 1]), float(freq[i])
        if y1 == y0:
            return x1
        return x0 + (level - y0) * (x1 - x0) / (y1 - y0)

    # MTF40 is the frequency where the curve falls to 0.40, not the height at 0.40 cy/px.
    mtf40 = _cross(0.40)
    # MTF50 is the first drop through 0.5, starting at DC. A later noise bump is not the edge.
    # Sharpening can lift the early curve above 1; the first descent is still the reading.
    cy = _cross(0.50)
    limited = 0
    if cy is None:
        ny = int(np.searchsorted(freq, 0.5))
        ny = min(max(ny, 1), len(mtf) - 1)
        if float(mtf[ny]) > 0.5:
            cy = 0.50
            limited = 1
        else:
            return None
    cy = float(cy)
    # A crossing past Nyquist is not a resolved measurement. Report the ceiling.
    if cy > 0.50:
        cy = 0.50
        limited = 1
    if mtf40 is None:
        mtf40 = 0.50 if limited else None
    elif float(mtf40) > 0.50:
        mtf40 = 0.50
    else:
        mtf40 = float(mtf40)
    if cy < 0.04:
        return None
    # A wide rise cannot also be a Nyquist edge. That pair is a bad fit.
    if rise_px > 4.0 and cy > 0.32:
        return None
    return {
        "mtf50_cy": round(cy, 4),
        "mtf50_lwph": int(round(2.0 * cy * H)),
        "angle_deg": round(angle, 2),
        "rise_px": round(float(rise_px), 2),
        "contrast": int(p95 - p5),
        "vertical": int(vertical),
        "limited": limited,
        "mtf_peak": round(peak, 3),
        "mtf40": None if mtf40 is None else round(mtf40, 3),
    }


def find_spirals(y):
    """Find the slanted spiral squares. Gray steps and flat patches are rejected."""
    import numpy as np

    try:
        import cv2
    except Exception:
        return []
    h, w = y.shape
    sw, sh = 960, 600
    small = cv2.resize(y, (sw, sh), interpolation=cv2.INTER_AREA)
    blur = cv2.GaussianBlur(small, (3, 3), 0)
    loc = cv2.blur(blur, (41, 41))
    dark = ((loc.astype(np.int16) - blur.astype(np.int16)) > 16).astype(np.uint8) * 255
    dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    cnts, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    sx, sy = w / float(sw), h / float(sh)
    rows = []
    for c in cnts:
        rect = cv2.minAreaRect(c)
        (cx, cy), (rw, rh), _ang = rect
        side = 0.5 * (rw + rh)
        if side < 22 or side > 90:
            continue
        if min(rw, rh) < 1 or max(rw, rh) / min(rw, rh) > 1.55:
            continue
        fill = cv2.contourArea(c) / float(max(rw * rh, 1))
        if fill < 0.66:
            continue
        hs = max(6, int(side * 0.32))
        patch = small[max(0, int(cy - hs)) : int(cy + hs), max(0, int(cx - hs)) : int(cx + hs)]
        if patch.size < 40:
            continue
        lap = float(cv2.Laplacian(patch, cv2.CV_32F).var())
        std = float(patch.std())
        # A spiral has rings. A gray wedge or a solid patch does not.
        if std < 12.0 or lap < 2500.0:
            continue
        rows.append({
            "cx": float(cx * sx),
            "cy": float(cy * sy),
            "side": float(side * sx),
            "fill": float(fill),
            "lap": lap,
        })
    if len(rows) < 3:
        return []
    med = float(np.median([r["side"] for r in rows]))
    rows = [r for r in rows if 0.62 * med <= r["side"] <= 1.28 * med]
    rows.sort(key=lambda r: -r["lap"])
    kept = []
    for r in rows:
        if any((r["cx"] - k["cx"]) ** 2 + (r["cy"] - k["cy"]) ** 2 < (0.45 * med) ** 2 for k in kept):
            continue
        kept.append(r)
    return _complete_spirals(y, kept)


_RING_N = 16
_RING_COS = None
_RING_SIN = None


def _ring_dirs():
    global _RING_COS, _RING_SIN
    import numpy as np

    if _RING_COS is None:
        ang = np.linspace(0.0, 2.0 * np.pi, _RING_N, endpoint=False)
        _RING_COS = np.cos(ang)
        _RING_SIN = np.sin(ang)
    return _RING_COS, _RING_SIN


def _ring_vals(y, cx, cy, r, n=16):
    import numpy as np

    h, w = y.shape
    if n == _RING_N:
        cdir, sdir = _ring_dirs()
    else:
        ang = np.linspace(0.0, 2.0 * np.pi, n, endpoint=False)
        cdir, sdir = np.cos(ang), np.sin(ang)
    xs = np.clip(np.rint(cx + r * cdir).astype(np.int32), 0, w - 1)
    ys = np.clip(np.rint(cy + r * sdir).astype(np.int32), 0, h - 1)
    return y[ys, xs]


def _confirm_grid(y, cxs, cys, side):
    """Confirm many centers in one sample pass. Returns key, or None where the center is not a spiral."""
    import numpy as np

    cdir, sdir = _ring_dirs()
    h, w = y.shape
    cxs = np.asarray(cxs, dtype=np.float64)
    cys = np.asarray(cys, dtype=np.float64)
    inner = []
    for r in np.linspace(3.0, 0.32 * side, 5):
        xs = np.clip(np.rint(cxs[:, None] + r * cdir).astype(np.int32), 0, w - 1)
        ys = np.clip(np.rint(cys[:, None] + r * sdir).astype(np.int32), 0, h - 1)
        inner.append(y[ys, xs])
    inner = np.concatenate(inner, axis=1)
    body_r = 0.42 * side
    paper_r = 0.66 * side
    xs = np.clip(np.rint(cxs[:, None] + body_r * cdir).astype(np.int32), 0, w - 1)
    ys = np.clip(np.rint(cys[:, None] + body_r * sdir).astype(np.int32), 0, h - 1)
    body = np.median(y[ys, xs], axis=1)
    xs = np.clip(np.rint(cxs[:, None] + paper_r * cdir).astype(np.int32), 0, w - 1)
    ys = np.clip(np.rint(cys[:, None] + paper_r * sdir).astype(np.int32), 0, h - 1)
    paper = np.median(y[ys, xs], axis=1)
    swing = inner.max(axis=1) - inner.min(axis=1)
    ok = (swing >= 50.0) & (body <= 145.0) & (paper >= 168.0) & ((paper - body) >= 40.0)
    key = swing + paper - body
    return ok, key


def _spiral_confirm(y, cx, cy, side) -> bool:
    import numpy as np

    inner = np.concatenate([_ring_vals(y, cx, cy, r) for r in np.linspace(3.0, 0.32 * side, 5)])
    body = float(np.median(_ring_vals(y, cx, cy, 0.42 * side)))
    paper = float(np.median(_ring_vals(y, cx, cy, 0.66 * side)))
    swing = float(inner.max() - inner.min())
    return swing >= 50.0 and body <= 145.0 and paper >= 168.0 and (paper - body) >= 40.0


def _spiral_key(y, cx, cy, side) -> float:
    import numpy as np

    inner = np.concatenate([_ring_vals(y, cx, cy, r) for r in np.linspace(3.0, 0.32 * side, 5)])
    body = float(np.median(_ring_vals(y, cx, cy, 0.42 * side)))
    paper = float(np.median(_ring_vals(y, cx, cy, 0.66 * side)))
    return float(inner.max() - inner.min()) + paper - body


def _refine_spiral_center(y, cx, cy, side, rad=12, step=3):
    """Lock a spiral near a predicted point. The search stays small."""
    best = None
    if _spiral_confirm(y, cx, cy, side):
        best = (_spiral_key(y, cx, cy, side), int(cx), int(cy))
    if best is None:
        for yy in range(int(cy - rad), int(cy + rad) + 1, step):
            for xx in range(int(cx - rad), int(cx + rad) + 1, step):
                if not _spiral_confirm(y, xx, yy, side):
                    continue
                key = _spiral_key(y, xx, yy, side)
                if best is None or key > best[0]:
                    best = (key, xx, yy)
    if best is None:
        return None
    cx0, cy0 = best[1], best[2]
    for yy in range(cy0 - 3, cy0 + 4):
        for xx in range(cx0 - 3, cx0 + 4):
            if not _spiral_confirm(y, xx, yy, side):
                continue
            key = _spiral_key(y, xx, yy, side)
            if key > best[0]:
                best = (key, xx, yy)
    return best


def _template_seed(y, templ, sx, sy, win=86):
    import cv2

    x0, y0 = max(0, int(sx - win)), max(0, int(sy - win))
    x1, y1 = min(y.shape[1], int(sx + win)), min(y.shape[0], int(sy + win))
    roi = y[y0:y1, x0:x1]
    best = None
    for scale in (0.70, 0.82, 0.94):
        tw = max(18, int(templ.shape[1] * scale))
        th = max(18, int(templ.shape[0] * scale))
        if roi.shape[0] <= th + 2 or roi.shape[1] <= tw + 2:
            continue
        scaled = cv2.resize(templ, (tw, th), interpolation=cv2.INTER_AREA)
        res = cv2.matchTemplate(roi, scaled, cv2.TM_CCOEFF_NORMED)
        _mn, mx, _ml, loc = cv2.minMaxLoc(res)
        cx = x0 + loc[0] + tw / 2.0
        cy = y0 + loc[1] + th / 2.0
        if best is None or mx > best[0]:
            best = (float(mx), float(cx), float(cy))
    return best


def _chart_mask(y, spirals):
    import numpy as np

    try:
        import cv2
    except Exception:
        return None
    paper = (y > 168).astype(np.uint8)
    ox = int(np.median([s["cx"] for s in spirals]))
    oy = int(np.median([s["cy"] for s in spirals]))
    seed = None
    for dx, dy in ((90, 0), (-90, 0), (0, 90), (0, -90), (70, 50), (-70, 50)):
        x, yy = ox + dx, oy + dy
        if 0 <= x < y.shape[1] and 0 <= yy < y.shape[0] and paper[yy, x]:
            seed = (x, yy)
            break
    if seed is None:
        return None
    flood = paper.copy()
    mask = np.zeros((y.shape[0] + 2, y.shape[1] + 2), np.uint8)
    cv2.floodFill(flood, mask, seed, 2)
    return flood == 2


def _chart_hits(mask, cx, cy, side) -> int:
    import numpy as np

    if mask is None:
        return 0
    h, w = mask.shape
    hits = 0
    for ang in np.linspace(0.0, 2.0 * np.pi, 16, endpoint=False):
        x = int(round(cx + 0.72 * side * np.cos(ang)))
        yy = int(round(cy + 0.72 * side * np.sin(ang)))
        if 0 <= x < w and 0 <= yy < h and mask[yy, x]:
            hits += 1
    return hits


def _on_chart(mask, cx, cy, side) -> bool:
    import numpy as np

    if mask is None:
        return False
    h, w = mask.shape
    return _chart_hits(mask, cx, cy, side) >= 8


def _cluster_rows(spirals, med):
    import numpy as np

    rows = []
    for s in sorted(spirals, key=lambda r: r["cy"]):
        if not rows or s["cy"] - float(np.median([p["cy"] for p in rows[-1]])) > 0.55 * med:
            rows.append([s])
        else:
            rows[-1].append(s)
    return rows


def _cluster_cols(spirals, med):
    import numpy as np

    cols = []
    for s in sorted(spirals, key=lambda r: r["cx"]):
        if not cols or s["cx"] - float(np.median([p["cx"] for p in cols[-1]])) > 0.55 * med:
            cols.append([s])
        else:
            cols[-1].append(s)
    return cols


def _outer_gap(rows, side):
    """Gap from an outer square to its neighbor. A full row already has that gap."""
    for row in rows:
        ordered = sorted(row, key=lambda s: s["cx"])
        if len(ordered) >= 5:
            return ordered[1]["cx"] - ordered[0]["cx"], ordered[-1]["cx"] - ordered[-2]["cx"]
    left_gaps = []
    right_gaps = []
    for row in rows:
        ordered = sorted(row, key=lambda s: s["cx"])
        if len(ordered) < 2:
            continue
        left_gaps.append(ordered[1]["cx"] - ordered[0]["cx"])
        right_gaps.append(ordered[-1]["cx"] - ordered[-2]["cx"])
    left_gap = min(left_gaps) if left_gaps else 0.92 * side
    right_gap = min(right_gaps) if right_gaps else 0.92 * side
    # An inner gap is wider. The fisheye outer gap is about half of that.
    if left_gap > 1.70 * side:
        left_gap *= 0.55
    if right_gap > 1.70 * side:
        right_gap *= 0.55
    return left_gap, right_gap


def _outer_score(y, mask, cx, cy, side):
    if not _spiral_confirm(y, cx, cy, side):
        return None
    return _chart_hits(mask, cx, cy, side) * 25.0 + _spiral_key(y, cx, cy, side)


def _lock_outer(y, mask, cx, cy, med):
    """Find the outer spiral near the predicted point. Chart paper breaks the tie against the frame."""
    import numpy as np

    best = None
    for side in (med * 0.84, med):
        xs = []
        ys = []
        for yy in range(int(cy - 22), int(cy + 23), 3):
            for xx in range(int(cx - 28), int(cx + 29), 3):
                xs.append(xx)
                ys.append(yy)
        ok, key = _confirm_grid(y, xs, ys, side)
        for i, good in enumerate(ok):
            if not good:
                continue
            hits = _chart_hits(mask, xs[i], ys[i], side)
            score = hits * 25.0 + float(key[i])
            if best is None or score > best[0]:
                best = (score, int(xs[i]), int(ys[i]), side)
        if best is not None and best[0] >= 6 * 25.0:
            break
    if best is None:
        return None
    px, py, side = best[1], best[2], best[3]
    score = best[0]
    for yy in range(py - 2, py + 3):
        for xx in range(px - 2, px + 3):
            if not _spiral_confirm(y, xx, yy, side):
                continue
            hits = _chart_hits(mask, xx, yy, side)
            nxt = hits * 25.0 + _spiral_key(y, xx, yy, side)
            if nxt > score:
                score = nxt
                px, py = xx, yy
    return (score, px, py, side)


def _inside_chart(spirals, cx, cy, med) -> bool:
    xs = [s["cx"] for s in spirals]
    ys = [s["cy"] for s in spirals]
    return (min(xs) - 0.95 * med) <= cx <= (max(xs) + 0.95 * med) and (min(ys) - 0.55 * med) <= cy <= (max(ys) + 0.55 * med)


def _complete_spirals(y, spirals):
    """Add the outer spiral squares that sit against the black frame."""
    import numpy as np

    if len(spirals) < 8 or len(spirals) >= 15:
        return spirals
    try:
        import cv2  # noqa: F401
    except Exception:
        return spirals
    med = float(np.median([s["side"] for s in spirals]))
    outer_side = med * 0.84
    src = max(spirals, key=lambda s: s.get("lap", 0.0))
    hs = max(12, int(src["side"] * 0.48))
    templ = y[int(src["cy"] - hs) : int(src["cy"] + hs), int(src["cx"] - hs) : int(src["cx"] + hs)]
    if templ.size < 80:
        return spirals
    mask = _chart_mask(y, spirals)
    kept = list(spirals)
    for _pass in range(2):
        rows = _cluster_rows(kept, med)
        if len(rows) < 3:
            break
        left_edge = min(min(s["cx"] for s in row) for row in rows)
        right_edge = max(max(s["cx"] for s in row) for row in rows)
        left_gap, right_gap = _outer_gap(rows, med)
        added = False
        for row in rows:
            ordered = sorted(row, key=lambda s: s["cx"])
            ry = float(np.median([s["cy"] for s in ordered]))
            guesses = []
            if ordered[0]["cx"] > left_edge + 0.40 * med:
                guesses.append(ordered[0]["cx"] - left_gap)
            if ordered[-1]["cx"] < right_edge - 0.40 * med:
                guesses.append(ordered[-1]["cx"] + right_gap)
            for cx in guesses:
                seed = _template_seed(y, templ, cx, ry, win=72)
                hit = None
                if seed is not None and seed[0] >= 0.16 and abs(seed[1] - cx) <= 36 and abs(seed[2] - ry) <= 28:
                    hit = _lock_outer(y, mask, seed[1], seed[2], med)
                if hit is None:
                    hit = _lock_outer(y, mask, cx, ry, med)
                if hit is None:
                    continue
                side = hit[3]
                if not _spiral_confirm(y, hit[1], hit[2], side):
                    continue
                hits = _chart_hits(mask, hit[1], hit[2], side)
                if hits < 8 and not (hits >= 6 and _inside_chart(kept, hit[1], hit[2], med)):
                    continue
                if any((hit[1] - t["cx"]) ** 2 + (hit[2] - t["cy"]) ** 2 < (0.55 * med) ** 2 for t in kept):
                    continue
                kept.append({
                    "cx": float(hit[1]),
                    "cy": float(hit[2]),
                    "side": float(side),
                    "fill": 0.7,
                    "lap": float(hit[0]),
                })
                added = True
        if not added or len(kept) >= 15:
            break
    return kept


def _chart_box(spirals, w: int, h: int):
    side = sorted(s["side"] for s in spirals)[len(spirals) // 2]
    xs = [s["cx"] for s in spirals]
    ys = [s["cy"] for s in spirals]
    x0 = int(max(0, min(xs) - 0.85 * side))
    y0 = int(max(0, min(ys) - 0.85 * side))
    x1 = int(min(w - 1, max(xs) + 0.85 * side))
    y1 = int(min(h - 1, max(ys) + 0.85 * side))
    return {"x": x0, "y": y0, "w": max(1, x1 - x0), "h": max(1, y1 - y0)}


def assign_sites(spirals, w: int, h: int) -> dict:
    import numpy as np

    if len(spirals) < 3:
        return {}
    cx = float(np.median([s["cx"] for s in spirals]))
    cy = float(np.median([s["cy"] for s in spirals]))
    center = min(spirals, key=lambda s: (s["cx"] - cx) ** 2 + (s["cy"] - cy) ** 2)
    rest = [s for s in spirals if s is not center]
    if not rest:
        return {"C": center}
    sites = {"C": center}
    # Each corner takes the unused spiral nearest that corner of the frame.
    targets = {
        "TL": (0.0, 0.0),
        "TR": (float(w), 0.0),
        "BL": (0.0, float(h)),
        "BR": (float(w), float(h)),
    }
    taken = set()
    for name, (tx, ty) in targets.items():
        cand = [s for s in rest if id(s) not in taken]
        if not cand:
            break
        pick = min(cand, key=lambda s: (s["cx"] - tx) ** 2 + (s["cy"] - ty) ** 2)
        # The corner square must lie on that side of the center square.
        if name[0] == "T" and pick["cy"] > center["cy"] - 0.15 * h:
            continue
        if name[0] == "B" and pick["cy"] < center["cy"] + 0.08 * h:
            continue
        if name[1] == "L" and pick["cx"] > center["cx"] - 0.08 * w:
            continue
        if name[1] == "R" and pick["cx"] < center["cx"] + 0.08 * w:
            continue
        sites[name] = pick
        taken.add(id(pick))
    return sites


def _refine_square(y, sq):
    import numpy as np

    try:
        import cv2
    except Exception:
        return None
    cx, cy, side = sq["cx"], sq["cy"], sq["side"]
    hs = int(side * 0.72)
    x0, y0 = max(0, int(cx - hs)), max(0, int(cy - hs))
    x1, y1 = min(y.shape[1], int(cx + hs)), min(y.shape[0], int(cy + hs))
    crop = y[y0:y1, x0:x1]
    if crop.size < 100:
        return None
    paper = float(np.median(crop))
    dark = (crop < paper - 22).astype(np.uint8) * 255
    dark = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    cnts, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    for c in cnts:
        rect = cv2.minAreaRect(c)
        (_rx, _ry), (rw, rh), _ang = rect
        if min(rw, rh) < side * 0.45:
            continue
        if best is None or rw * rh > best[0]:
            best = (rw * rh, rect)
    if best is None:
        return None
    box = cv2.boxPoints(best[1])
    box[:, 0] += x0
    box[:, 1] += y0
    return box


def _edge_strip(y, p0, p1):
    import numpy as np

    v = p1 - p0
    length = float(np.hypot(v[0], v[1]))
    if length < 36.0:
        return None, None
    v = v / length
    n = np.array([-v[1], v[0]])
    a = p0 + v * (0.30 * length)
    b = p1 - v * (0.30 * length)
    # Stay on the paper side and only a short way into the square, before the spiral.
    corners = np.vstack((a + n * 18.0, b + n * 18.0, a - n * 9.0, b - n * 9.0))
    x0 = int(max(0, np.floor(corners[:, 0].min())))
    y0 = int(max(0, np.floor(corners[:, 1].min())))
    x1 = int(min(y.shape[1], np.ceil(corners[:, 0].max())))
    y1 = int(min(y.shape[0], np.ceil(corners[:, 1].max())))
    if x1 - x0 < 16 or y1 - y0 < 16:
        return None, None
    return y[y0:y1, x0:x1], {"x": x0, "y": y0, "w": x1 - x0, "h": y1 - y0}


def _walk_square_edge(y, cx, cy, ang, paper, min_t, max_t):
    import numpy as np

    dx, dy = float(np.cos(ang)), float(np.sin(ang))
    ts = np.arange(4, int(max_t))
    xs = np.rint(cx + dx * ts).astype(np.int32)
    ys = np.rint(cy + dy * ts).astype(np.int32)
    ok = (xs >= 0) & (xs < y.shape[1]) & (ys >= 0) & (ys < y.shape[0])
    if not np.any(ok):
        return None
    cut = int(np.argmin(ok)) if not bool(ok.all()) else len(ok)
    vals = y[ys[:cut], xs[:cut]].astype(np.int16)
    start = max(6, int(min_t) - 4)
    for i in range(start, max(0, len(vals) - 8)):
        window = vals[i : i + 8]
        if int(np.count_nonzero(window > paper - 30)) >= 7:
            prev = vals[max(0, i - 6) : i]
            if prev.size and float(np.median(prev)) < paper - 45:
                return 4 + i
    return None


def _measure_square_walk(y, sq, name: str) -> dict | None:
    """Measure a square whose contour merges with the black frame."""
    import numpy as np

    cx, cy, side = float(sq["cx"]), float(sq["cy"]), float(sq["side"])
    y0, y1 = max(0, int(cy - 0.7 * side)), min(y.shape[0], int(cy + 0.7 * side))
    x0, x1 = max(0, int(cx - 0.7 * side)), min(y.shape[1], int(cx + 0.7 * side))
    crop = y[y0:y1, x0:x1]
    if crop.size < 80:
        return None
    paper = float(np.percentile(crop, 85))
    best = None
    for angle_deg in range(-18, 8, 2):
        angle = np.deg2rad(angle_deg)
        angs = [angle, angle + np.pi / 2.0, angle + np.pi, angle + 3.0 * np.pi / 2.0]
        dist = [_walk_square_edge(y, cx, cy, a, paper, 0.28 * side, 0.98 * side) for a in angs]
        known = [d for d in dist if d is not None and d >= 0.28 * side]
        if len(known) < 2:
            continue
        med = float(np.median(known))
        use = []
        for i, dist_i in enumerate(dist):
            if dist_i is None or dist_i < 0.28 * side:
                opp = dist[(i + 2) % 4]
                use.append(opp if opp is not None and opp >= 0.28 * side else med)
            else:
                use.append(dist_i)
        spread = max(use) - min(use)
        score = (len(known), -spread)
        if best is None or score > best[0]:
            best = (score, angs, use)
    if best is None:
        return None
    _score, angs, use = best
    corners = []
    for i in range(4):
        a1 = angs[i]
        a0 = angs[(i - 1) % 4]
        n0 = np.array([np.cos(a0), np.sin(a0)])
        n1 = np.array([np.cos(a1), np.sin(a1)])
        corners.append(np.array([cx, cy]) + use[(i - 1) % 4] * n0 + use[i] * n1)
    box = np.array(corners, dtype=np.float32)
    edges = []
    for i in range(4):
        roi, _eb = _edge_strip(y, box[i], box[(i + 1) % 4])
        if roi is None:
            continue
        rec = mtf50_roi(roi)
        if rec is not None:
            edges.append(rec)
    if len(edges) < 2:
        return None
    crossed = [e for e in edges if not e.get("limited")]
    if len(crossed) >= 2:
        edges = crossed
    vals = sorted(e["mtf50_cy"] for e in edges)
    cy_val = float(vals[len(vals) // 2]) if len(vals) % 2 else 0.5 * (vals[len(vals) // 2 - 1] + vals[len(vals) // 2])
    rises = sorted(e["rise_px"] for e in edges)
    mtf40s = sorted(e["mtf40"] for e in edges if e.get("mtf40") is not None)
    mtf40 = None
    if mtf40s:
        mtf40 = float(mtf40s[len(mtf40s) // 2]) if len(mtf40s) % 2 else 0.5 * (
            mtf40s[len(mtf40s) // 2 - 1] + mtf40s[len(mtf40s) // 2]
        )
    x0 = int(max(0, np.floor(float(box[:, 0].min()))))
    y0 = int(max(0, np.floor(float(box[:, 1].min()))))
    x1 = int(min(y.shape[1] - 1, np.ceil(float(box[:, 0].max()))))
    y1 = int(min(y.shape[0] - 1, np.ceil(float(box[:, 1].max()))))
    return {
        "name": name,
        "mtf50_cy": round(cy_val, 4),
        "mtf50_lwph": int(round(2.0 * cy_val * H)),
        "rise_px": round(float(rises[len(rises) // 2]), 2),
        "mtf40": None if mtf40 is None else round(mtf40, 3),
        "n_edges": len(edges),
        "edges": [round(e["mtf50_cy"], 4) for e in edges],
        "box": {"x": int(x0), "y": int(y0), "w": int(x1 - x0), "h": int(y1 - y0)},
    }


def measure_square(y, sq, name: str) -> dict | None:
    rec = _measure_square_contour(y, sq, name)
    if rec is not None:
        span = max(int(rec["box"]["w"]), int(rec["box"]["h"]))
        if span <= 1.55 * float(sq["side"]):
            return rec
    fit = _measure_square_walk(y, sq, name)
    return fit if fit is not None else rec


def _measure_square_contour(y, sq, name: str) -> dict | None:
    import numpy as np

    box = _refine_square(y, sq)
    if box is None:
        return None
    edges = []
    boxes = []
    for i in range(4):
        roi, eb = _edge_strip(y, box[i], box[(i + 1) % 4])
        if roi is None:
            continue
        rec = mtf50_roi(roi)
        if rec is None:
            continue
        edges.append(rec)
        boxes.append(eb)
    if len(edges) < 2:
        return None
    # An edge that never falls through 0.5 is only a ceiling. Do not let it
    # replace an edge that actually crossed.
    crossed = [e for e in edges if not e.get("limited")]
    if len(crossed) >= 2:
        edges = crossed
    vals = sorted(e["mtf50_cy"] for e in edges)
    # Drop one edge that disagrees with the others. A spiral ring can spoil one side.
    if len(vals) >= 3:
        mid = vals[len(vals) // 2]
        kept = [e for e in edges if abs(e["mtf50_cy"] - mid) <= 0.12]
        if len(kept) < 2:
            return None
        edges = kept
        vals = sorted(e["mtf50_cy"] for e in edges)
    cy = float(vals[len(vals) // 2]) if len(vals) % 2 else 0.5 * (vals[len(vals) // 2 - 1] + vals[len(vals) // 2])
    rises = sorted(e["rise_px"] for e in edges)
    rise = float(rises[len(rises) // 2])
    mtf40s = sorted(e["mtf40"] for e in edges if e.get("mtf40") is not None)
    mtf40 = None
    if mtf40s:
        mtf40 = float(mtf40s[len(mtf40s) // 2]) if len(mtf40s) % 2 else 0.5 * (
            mtf40s[len(mtf40s) // 2 - 1] + mtf40s[len(mtf40s) // 2]
        )
    # The overlay is the measured square. A union of only the edges that
    # scored can collapse to one strip and miss the square.
    x0 = int(max(0, np.floor(float(box[:, 0].min()))))
    y0 = int(max(0, np.floor(float(box[:, 1].min()))))
    x1 = int(min(y.shape[1] - 1, np.ceil(float(box[:, 0].max()))))
    y1 = int(min(y.shape[0] - 1, np.ceil(float(box[:, 1].max()))))
    return {
        "name": name,
        "mtf50_cy": round(cy, 4),
        "mtf50_lwph": int(round(2.0 * cy * H)),
        "rise_px": round(rise, 2),
        "mtf40": None if mtf40 is None else round(mtf40, 3),
        "n_edges": len(edges),
        "edges": [round(e["mtf50_cy"], 4) for e in edges],
        "box": {"x": int(x0), "y": int(y0), "w": int(x1 - x0), "h": int(y1 - y0)},
    }


def _grey_ring(y, sq) -> dict:
    """Read the 20-step greyscale ring around the center square."""
    import numpy as np

    cx, cy, side = float(sq["cx"]), float(sq["cy"]), float(sq["side"])
    best = None
    for mul in (1.45, 1.55, 1.65, 1.75):
        vals = []
        rad = mul * side
        for i in range(20):
            ang = -np.pi / 2.0 + (i + 0.5) * (2.0 * np.pi / 20.0)
            px = int(round(cx + rad * np.cos(ang)))
            py = int(round(cy + rad * np.sin(ang)))
            x0, x1 = max(0, px - 5), min(y.shape[1], px + 6)
            y0, y1 = max(0, py - 5), min(y.shape[0], py + 6)
            patch = y[y0:y1, x0:x1]
            if patch.size < 9:
                vals = []
                break
            vals.append(float(np.median(patch)))
        if len(vals) != 20:
            continue
        span = max(vals) - min(vals)
        diffs = [abs(vals[(i + 1) % 20] - vals[i]) for i in range(20)]
        resolved = int(sum(d >= 6.0 for d in diffs))
        # A real ring runs from the light patches down to the dark patches and back.
        score = span + 4.0 * resolved
        if best is None or score > best[0]:
            best = (score, vals, resolved, span)
    if best is None or best[3] < 60.0 or best[2] < 10:
        return {"ok": 0, "steps": 0, "resolved": 0, "span": 0}
    return {
        "ok": 1,
        "steps": 20,
        "resolved": int(best[2]),
        "span": int(round(best[3])),
        "dark": int(round(min(best[1]))),
        "light": int(round(max(best[1]))),
    }


def _square_patch(px, py, sat: int, min_sat: int):
    if len(px) < 550:
        return None
    pw = int(px.max() - px.min() + 1)
    ph = int(py.max() - py.min() + 1)
    if sat < min_sat or min(pw, ph) < 24 or max(pw, ph) > 2.15 * min(pw, ph):
        return None
    return {
        "x": int(px.min()),
        "y": int(py.min()),
        "w": pw,
        "h": ph,
        "sat": int(sat),
    }


def _color_patches(rgb, chart) -> dict:
    """Count the color patches. Touching patches are split, and the pale patch is kept."""
    import numpy as np

    try:
        import cv2
    except Exception:
        return {"ok": 0, "patches": 0, "families": 0}
    if rgb is None or chart is None:
        return {"ok": 0, "patches": 0, "families": 0}
    x, y, w, h = chart["x"], chart["y"], chart["w"], chart["h"]
    ix, iy = int(0.04 * w), int(0.04 * h)
    crop = rgb[y + iy : y + h - iy, x + ix : x + w - ix]
    if crop.size < 100:
        return {"ok": 0, "patches": 0, "families": 0}
    blur = cv2.GaussianBlur(crop, (5, 5), 0)
    hsv = cv2.cvtColor(blur, cv2.COLOR_RGB2HSV)
    # Bright yellow reaches value 255. A value ceiling drops that patch.
    strong = ((hsv[:, :, 1] >= 52) & (hsv[:, :, 2] > 40)).astype(np.uint8) * 255
    weak = ((hsv[:, :, 1] >= 24) & (hsv[:, :, 2] > 40)).astype(np.uint8) * 255
    strong = cv2.morphologyEx(strong, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    grown = cv2.dilate(strong, np.ones((15, 15), np.uint8))
    mask = cv2.bitwise_and(weak, grown)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(mask)
    found = []
    families = set()
    for i in range(1, n):
        area = int(stats[i, cv2.CC_STAT_AREA])
        if area < 2200:
            continue
        ys, xs = np.where(lab == i)
        # Each color cluster on this chart holds four touching patches.
        k = 4 if area >= 9000 else max(1, min(4, int(round(area / 3600.0))))
        pts = np.stack([xs, ys], 1).astype(np.float32)
        if k == 1:
            labels = np.zeros(len(xs), np.int32)
        else:
            _crit, labels, _cent = cv2.kmeans(
                pts,
                k,
                None,
                (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.4),
                3,
                cv2.KMEANS_PP_CENTERS,
            )
            labels = labels.ravel()
        for p in range(k):
            sel = labels == p
            if int(sel.sum()) < 650:
                continue
            px, py = xs[sel], ys[sel]
            sat = int(np.median(hsv[py, px, 1]))
            box = _square_patch(px, py, sat, 24)
            if box is None:
                continue
            hue = int(np.median(hsv[py, px, 0]))
            families.add(hue // 15)
            found.append(box)
    # The pale yellow patch sits beside a stronger group and is easy to miss on saturation alone.
    pale = (
        (hsv[:, :, 0] >= 15)
        & (hsv[:, :, 0] <= 40)
        & (hsv[:, :, 1] >= 14)
        & (hsv[:, :, 1] <= 55)
        & (hsv[:, :, 2] >= 160)
    ).astype(np.uint8) * 255
    pale = cv2.morphologyEx(pale, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    pn, plab, pstats, _ = cv2.connectedComponentsWithStats(pale)
    for i in range(1, pn):
        area = int(pstats[i, cv2.CC_STAT_AREA])
        if area < 1000 or area > 8000:
            continue
        ys, xs = np.where(plab == i)
        sat = int(np.median(hsv[ys, xs, 1]))
        box = _square_patch(xs, ys, sat, 14)
        if box is None:
            continue
        cx = box["x"] + 0.5 * box["w"]
        cy = box["y"] + 0.5 * box["h"]
        near = False
        overlap = False
        for old in found:
            ox = old["x"] + 0.5 * old["w"]
            oy = old["y"] + 0.5 * old["h"]
            if abs(cx - ox) < 0.45 * (box["w"] + old["w"]) and abs(cy - oy) < 0.45 * (box["h"] + old["h"]):
                overlap = True
                break
            if abs(cx - ox) < 1.35 * (box["w"] + old["w"]) and abs(cy - oy) < 1.35 * (box["h"] + old["h"]):
                near = True
        if overlap or not near or len(found) >= 16:
            continue
        hue = int(np.median(hsv[ys, xs, 0]))
        families.add(hue // 15)
        found.append(box)
    split = []
    for box in found:
        # A fisheye patch can be a little tall. Split only a box that holds two patches.
        if max(box["w"], box["h"]) > 1.85 * min(box["w"], box["h"]):
            if box["h"] >= box["w"]:
                half = box["h"] // 2
                split.append({"x": box["x"], "y": box["y"], "w": box["w"], "h": half, "sat": box["sat"]})
                split.append({"x": box["x"], "y": box["y"] + half, "w": box["w"], "h": box["h"] - half, "sat": box["sat"]})
            else:
                half = box["w"] // 2
                split.append({"x": box["x"], "y": box["y"], "w": half, "h": box["h"], "sat": box["sat"]})
                split.append({"x": box["x"] + half, "y": box["y"], "w": box["w"] - half, "h": box["h"], "sat": box["sat"]})
        else:
            split.append(box)
    return {
        "ok": int(len(split) >= 12 and len(families) >= 4),
        "patches": int(len(split)),
        "families": int(len(families)),
    }


def _profile_line(prof):
    """Period and contrast of one line profile. Period is the spacing of the dark lines."""
    import numpy as np

    p = prof.astype(np.float32)
    if p.size < 24:
        return None
    kernel = np.array([1.0, 2.0, 1.0], dtype=np.float32)
    p = np.convolve(p, kernel / kernel.sum(), mode="same")
    lo, hi = np.percentile(p, (10, 90))
    if hi - lo < 12.0:
        return None
    mid = 0.5 * (lo + hi)
    # One dark line is one run below the midpoint. A local minimum inside a
    # thick line is not a second line.
    dark = []
    start = None
    for i in range(len(p)):
        if p[i] < mid:
            if start is None:
                start = i
        elif start is not None:
            dark.append(0.5 * (start + i - 1))
            start = None
    if start is not None:
        dark.append(0.5 * (start + len(p) - 1))
    if len(dark) < 3:
        return None
    gaps = np.diff(dark)
    period = float(np.median(gaps))
    if period < 2.0 or period > 40.0:
        return None
    mod = float((hi - lo) / (hi + lo + 1e-3))
    return period, mod


def _tighten_wedge(y, box, vertical_lines: bool):
    """Shrink a candidate onto the band that holds the lines."""
    import numpy as np

    try:
        import cv2
    except Exception:
        return box
    x, yy, w, h = [int(v) for v in box]
    crop = y[yy : yy + h, x : x + w]
    if crop.size < 400:
        return None
    if vertical_lines:
        energy = np.abs(cv2.Sobel(crop.astype(np.float32), cv2.CV_32F, 1, 0, ksize=3)).mean(axis=0)
    else:
        energy = np.abs(cv2.Sobel(crop.astype(np.float32), cv2.CV_32F, 0, 1, ksize=3)).mean(axis=1)
    thr = 0.28 * float(np.percentile(energy, 90))
    on = energy > thr
    best = (0, 0)
    i = 0
    while i < len(on):
        if not on[i]:
            i += 1
            continue
        j = i
        while j < len(on) and on[j]:
            j += 1
        if j - i > best[1] - best[0]:
            best = (i, j)
        i = j
    a, b = best
    a = max(0, a - 3)
    b = min(len(on), b + 3)
    if b - a < 28:
        return box
    if vertical_lines:
        return (x + a, yy, b - a, h)
    return (x, yy + a, w, b - a)


def _on_paper(y, box, chart, spirals) -> bool:
    """A wedge sits on the white paper, not on a spiral square or the black frame."""
    import numpy as np

    x, yy, w, h = [int(v) for v in box]
    if w < 8 or h < 8:
        return False
    crop = y[yy : yy + h, x : x + w]
    if crop.size < 200 or float(np.median(crop)) < 175.0:
        return False
    for sq in spirals or []:
        half = 0.55 * float(sq["side"])
        if x < sq["cx"] + half and x + w > sq["cx"] - half and yy < sq["cy"] + half and yy + h > sq["cy"] - half:
            return False
    if chart is None:
        return True
    cx, cy, cw, ch = chart["x"], chart["y"], chart["w"], chart["h"]
    strips = []
    if yy <= cy + 14:
        strips.append(crop[: min(10, h), :])
    if yy + h >= cy + ch - 14:
        strips.append(crop[max(0, h - 10) :, :])
    if x <= cx + 14:
        strips.append(crop[:, : min(10, w)])
    if x + w >= cx + cw - 14:
        strips.append(crop[:, max(0, w - 10) :])
    for strip in strips:
        if strip.size and float(np.median(strip)) < 90.0:
            return False
    return True


def _measure_wedge(y, box, vertical_lines: bool):
    """Walk one wedge from the coarse lines to the fine lines."""
    import numpy as np

    x, yy, w, h = [int(v) for v in box]
    crop = y[yy : yy + h, x : x + w]
    if crop.size < 400:
        return None
    samples = []
    count = crop.shape[0] if vertical_lines else crop.shape[1]
    for i in range(1, count - 1, 2):
        prof = crop[i, :] if vertical_lines else crop[:, i]
        rec = _profile_line(prof)
        if rec is not None and rec[1] >= 0.16:
            samples.append(rec)
    if len(samples) < 12:
        return None
    periods = np.array([s[0] for s in samples], dtype=np.float64)
    mods = np.array([s[1] for s in samples], dtype=np.float64)
    smooth = periods.copy()
    for i in range(len(periods)):
        smooth[i] = float(np.median(periods[max(0, i - 2) : i + 3]))
    best = None
    for a in range(len(smooth)):
        for b in range(a + 10, len(smooth)):
            p0 = float(smooth[a])
            p1 = float(smooth[b])
            if min(p0, p1) < 2.0 or max(p0, p1) < 1.35 * min(p0, p1):
                continue
            seg = smooth[a : b + 1]
            delta = np.diff(seg)
            mono = float(np.mean(delta <= 0.6) if p0 > p1 else np.mean(delta >= -0.6))
            if mono < 0.72:
                continue
            score = (b - a) * mono * (max(p0, p1) / min(p0, p1))
            if best is None or score > best[0]:
                best = (score, a, b)
    if best is None:
        return None
    a, b = best[1], best[2]
    seg_p = smooth[a : b + 1].copy()
    seg_m = mods[a : b + 1].copy()
    if seg_p[0] < seg_p[-1]:
        seg_p = seg_p[::-1]
        seg_m = seg_m[::-1]
    coarse = float(np.median(seg_m[: max(3, len(seg_m) // 5)]))
    if coarse < 0.12:
        return None
    thr = max(0.14, 0.40 * coarse)
    limit = len(seg_p) - 1
    limited = 1
    # One weak sample at the tip is the box edge. The lines have closed only
    # when the contrast stays down.
    run = 0
    for i in range(2, len(seg_m)):
        if seg_m[i] < thr:
            run += 1
            if run >= 3:
                limit = max(0, i - 3)
                limited = 0
                break
        else:
            run = 0
    period = float(seg_p[limit])
    if period < 2.2 or period > 28.0:
        return None
    cy = 1.0 / period
    return {
        "cy": round(cy, 4),
        "lwph": int(round(2.0 * cy * H)),
        "period_px": round(period, 2),
        "mod": round(float(seg_m[limit]), 3),
        "limited": int(limited),
        "box": {"x": int(x), "y": int(yy), "w": int(w), "h": int(h)},
    }


def _find_wedges(y, chart, spirals=None) -> list:
    """Find the line wedges inside the chart and measure each one."""
    import numpy as np

    try:
        import cv2
    except Exception:
        return []
    if chart is None:
        return []
    x, yy, w, h = chart["x"], chart["y"], chart["w"], chart["h"]
    roi = y[yy : yy + h, x : x + w].astype(np.float32)
    if roi.size < 1000:
        return []
    found = []
    for vertical_lines, energy in (
        (False, np.abs(cv2.Sobel(roi, cv2.CV_32F, 0, 1, ksize=3))),
        (True, np.abs(cv2.Sobel(roi, cv2.CV_32F, 1, 0, ksize=3))),
    ):
        blur = cv2.blur(energy, (15, 15))
        thr = float(np.percentile(blur, 88))
        mask = (blur > thr).astype(np.uint8) * 255
        kernel = (21, 7) if not vertical_lines else (7, 21)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones(kernel, np.uint8))
        n, _lab, stats, _ = cv2.connectedComponentsWithStats(mask)
        for i in range(1, n):
            bx, by, bw, bh, _area = [int(v) for v in stats[i]]
            long_side = max(bw, bh)
            short_side = min(bw, bh)
            if long_side < 110 or long_side > 340 or short_side < 28 or short_side > 160:
                continue
            if vertical_lines and bh < bw * 1.35:
                continue
            if (not vertical_lines) and bw < bh * 1.35:
                continue
            box = _tighten_wedge(y, (x + bx, yy + by, bw, bh), vertical_lines)
            if box is None or not _on_paper(y, box, chart, spirals):
                continue
            rec = _measure_wedge(y, box, vertical_lines)
            if rec is not None:
                found.append(rec)
    found.sort(key=lambda r: r["cy"])
    return found[:8]


def _field_map(y, spirals, measured=None) -> dict:
    """Read sharpness across the fisheye field, using the chart squares as the scale."""
    import numpy as np

    rows = []
    missed = []
    measured = measured or {}
    for i, sq in enumerate(spirals):
        rec = measured.get(id(sq))
        if rec is None:
            rec = measure_square(y, sq, "S%d" % i)
        if rec is None:
            half = 0.50 * float(sq["side"])
            missed.append({
                "zone": "outer",
                "mtf50_cy": None,
                "side": round(float(sq["side"]), 1),
                "box": {
                    "x": int(max(0, sq["cx"] - half)),
                    "y": int(max(0, sq["cy"] - half)),
                    "w": int(max(1, sq["side"])),
                    "h": int(max(1, sq["side"])),
                },
            })
            continue
        rows.append({
            "cx": float(sq["cx"]),
            "cy": float(sq["cy"]),
            "side": float(sq["side"]),
            "mtf50_cy": float(rec["mtf50_cy"]),
            "chart": float(rec["mtf50_cy"]) * float(sq["side"]),
            "box": rec["box"],
        })
    if len(rows) < 5:
        return {}
    ox = float(np.median([r["cx"] for r in rows]))
    oy = float(np.median([r["cy"] for r in rows]))
    for row in rows:
        row["radius"] = float(np.hypot(row["cx"] - ox, row["cy"] - oy))
    rows.sort(key=lambda r: r["radius"])
    center = rows[0]
    rmax = max(r["radius"] for r in rows) or 1.0
    zones = {"center": [], "mid": [], "outer": []}
    for row in rows:
        frac = row["radius"] / rmax
        if row is center or frac < 0.35:
            zone = "center"
        elif frac < 0.72:
            zone = "mid"
        else:
            zone = "outer"
        row["zone"] = zone
        zones[zone].append(row)
    def zone_med(name, key):
        vals = [r[key] for r in zones[name]]
        return None if not vals else float(_median(vals))
    center_chart = center["chart"] or 1.0
    outer_chart = zone_med("outer", "chart")
    mid_chart = zone_med("mid", "chart")
    sides = {}
    for name, pick in (
        ("left", lambda r: r["cx"] < ox - 20),
        ("right", lambda r: r["cx"] > ox + 20),
        ("top", lambda r: r["cy"] < oy - 20),
        ("bottom", lambda r: r["cy"] > oy + 20),
    ):
        vals = [r["chart"] for r in rows if pick(r)]
        sides[name] = None if len(vals) < 2 else float(_median(vals))
    tilt = 0
    for a, b in (("left", "right"), ("top", "bottom")):
        if sides[a] and sides[b]:
            ratio = min(sides[a], sides[b]) / max(sides[a], sides[b])
            if ratio < 0.75:
                tilt = 1
    outer_side = zone_med("outer", "side")
    return {
        "n": len(rows),
        "center_side": round(center["side"], 1),
        "outer_side": None if outer_side is None else round(outer_side, 1),
        "scale": None if outer_side is None else round(outer_side / center["side"], 3),
        "mid_cy": None if zone_med("mid", "mtf50_cy") is None else round(zone_med("mid", "mtf50_cy"), 4),
        "outer_cy": None if zone_med("outer", "mtf50_cy") is None else round(zone_med("outer", "mtf50_cy"), 4),
        "mid_chart": None if mid_chart is None else round(mid_chart, 1),
        "outer_chart": None if outer_chart is None else round(outer_chart, 1),
        "field": None if outer_chart is None else round(outer_chart / center_chart, 3),
        "sides": {k: None if v is None else round(v, 1) for k, v in sides.items()},
        "tilt": tilt,
        "sites": [
            {
                "zone": r["zone"],
                "mtf50_cy": round(r["mtf50_cy"], 4),
                "side": round(r["side"], 1),
                "box": r["box"],
            }
            for r in rows
        ] + missed,
    }


def _find_rise_scales(y, spirals) -> list:
    """Find the two vertical scales whose numbers rise, and measure the lines."""
    import numpy as np

    try:
        import cv2
    except Exception:
        return []
    if len(spirals) < 10:
        return []
    med = float(np.median([s["side"] for s in spirals]))
    rows = _cluster_rows(spirals, med)
    if len(rows) < 3:
        return []
    rows = sorted(rows, key=lambda row: float(np.median([s["cy"] for s in row])))
    top, mid, bot = rows[0], rows[len(rows) // 2], rows[-1]
    mid = sorted(mid, key=lambda s: s["cx"])
    if len(mid) < 5:
        return []
    y0 = int(np.median([s["cy"] + 0.58 * s["side"] for s in top]))
    y1 = int(np.median([s["cy"] - 0.58 * s["side"] for s in bot]))
    windows = (
        ("L", mid[0]["cx"] + 0.40 * mid[0]["side"], mid[1]["cx"] - 0.32 * mid[1]["side"]),
        ("R", mid[3]["cx"] + 0.32 * mid[3]["side"], mid[4]["cx"] - 0.40 * mid[4]["side"]),
    )
    found = []
    for name, x0, x1 in windows:
        box = _rise_box(y, x0, x1, y0, y1)
        if box is None:
            continue
        left_sq, right_sq = (mid[0], mid[1]) if name == "L" else (mid[3], mid[4])
        box = _clip_rise_box(y, box, left_sq, right_sq, y0, y1, name)
        if box is None:
            continue
        line_box = _rise_line_box(y, box)
        rec = _measure_wedge(y, line_box, True)
        if rec is None:
            rec = _measure_wedge(y, box, True)
        item = {
            "name": name,
            "box": {"x": int(box[0]), "y": int(box[1]), "w": int(box[2]), "h": int(box[3])},
            "lwph": None if rec is None else rec["lwph"],
            "cy": None if rec is None else rec["cy"],
            "limited": 1 if rec is None else int(rec.get("limited") or 0),
            "period_px": None if rec is None else rec.get("period_px"),
        }
        found.append(item)
    return found


def _rise_box(y, x0, x1, y0, y1):
    import numpy as np

    try:
        import cv2
    except Exception:
        return None
    x0, x1 = max(0, int(x0)), min(y.shape[1] - 1, int(x1))
    y0, y1 = max(0, int(y0)), min(y.shape[0] - 1, int(y1))
    if x1 - x0 < 36 or y1 - y0 < 180:
        return None
    roi = y[y0:y1, x0:x1]
    energy = np.abs(cv2.Sobel(roi.astype(np.float32), cv2.CV_32F, 1, 0, ksize=3))
    col = np.convolve(energy.mean(axis=0), np.ones(5) / 5.0, mode="same")
    if col.size < 8:
        return None
    peak = int(np.argmax(col))
    paper = (np.median(roi, axis=0) > 210) & (roi.std(axis=0) < 9.0)
    a, b = peak, peak + 1
    gap = 0
    while a > 0:
        if paper[a - 1]:
            gap += 1
            if gap >= 6:
                break
        else:
            gap = 0
        a -= 1
    gap = 0
    while b < roi.shape[1]:
        if paper[b]:
            gap += 1
            if gap >= 6:
                break
        else:
            gap = 0
        b += 1
    while a < b and paper[a]:
        a += 1
    while b > a and paper[b - 1]:
        b -= 1
    if b - a < 28 or b - a > 160:
        return None
    band = roi[:, a:b]
    idx = np.where(band.std(axis=1) > 8.0)[0]
    if idx.size < 80:
        return None
    return (x0 + a, y0 + int(idx[0]), b - a, int(idx[-1] - idx[0] + 1))


def _clip_rise_box(y, box, left_sq, right_sq, y_top, y_bot, name):
    """Keep the rising scale, and stop the box before the two neighboring squares."""
    import numpy as np

    x, yy, w, h = [int(v) for v in box]
    # The line fan sits toward the outer square. Leave that side more room.
    left_keep = 0.34 if name == "L" else 0.46
    right_keep = 0.34 if name == "R" else 0.46
    x0 = int(round(float(left_sq["cx"]) + left_keep * float(left_sq["side"])))
    x1 = int(round(float(right_sq["cx"]) - right_keep * float(right_sq["side"])))
    xa = max(x, x0, 0)
    xb = min(x + w, x1, y.shape[1])
    if xb - xa < 28:
        xa, xb = max(0, x), min(y.shape[1], x + w)
    ya = max(yy, int(y_top), 0)
    yb = min(yy + h, int(y_bot), y.shape[0])
    if yb - ya < 160:
        ya, yb = max(0, yy), min(y.shape[0], yy + h)
    if xb - xa < 28 or yb - ya < 160:
        return None
    band = y[ya:yb, xa:xb]
    idx = np.where(band.std(axis=1) > 8.0)[0]
    if idx.size >= 80:
        ya = ya + int(idx[0])
        yb = ya + int(idx[-1] - idx[0] + 1)
    if yb - ya < 160:
        return None
    return (xa, ya, xb - xa, yb - ya)


def _rise_line_box(y, box):
    """Keep the rising-scale box on the overlay, and measure the line fan inside it."""
    import numpy as np

    try:
        import cv2
    except Exception:
        return box
    x, yy, w, h = [int(v) for v in box]
    roi = y[yy : yy + h, x : x + w]
    if roi.size < 400:
        return box
    energy = np.abs(cv2.Sobel(roi.astype(np.float32), cv2.CV_32F, 1, 0, ksize=3)).mean(axis=0)
    if energy.size < 12:
        return box
    peak = int(np.argmax(energy))
    half = max(14, min(28, w // 3))
    a = max(0, peak - half)
    b = min(w, peak + half)
    if b - a < 24:
        return box
    return (x + a, yy, b - a, h)


def measure_eye(frame) -> dict:
    empty = {
        "ok": False,
        "mtf50_cy": None,
        "mtf50_lwph": None,
        "corner_cy": None,
        "min_cy": None,
        "field_cy": None,
        "rise_px": None,
        "n_edges": 0,
        "center": None,
        "corners": [],
        "chart": None,
        "sites": {},
    }
    use_frame(frame)
    y = frame if getattr(frame, "ndim", 0) == 2 else _y(frame)
    rgb = None if getattr(frame, "ndim", 0) == 2 else _rgb(frame)
    spirals = find_spirals(y)
    if len(spirals) < 3:
        return empty
    chart = _chart_box(spirals, y.shape[1], y.shape[0])
    sites = assign_sites(spirals, y.shape[1], y.shape[0])
    measured = {}
    by_spiral = {}
    for name, sq in sites.items():
        rec = measure_square(y, sq, name)
        if rec is not None:
            measured[name] = rec
            by_spiral[id(sq)] = rec
    field = _field_map(y, spirals, by_spiral)
    grey = _grey_ring(y, sites["C"]) if "C" in sites else {"ok": 0, "steps": 0, "resolved": 0}
    color = _color_patches(rgb, chart)
    wedges = _find_wedges(y, chart, spirals)
    rises = _find_rise_scales(y, spirals)
    line = None
    if len(wedges) >= 2:
        # A wedge that is still resolved at its fine end is a lower bound.
        # Prefer the wedges where the lines actually close.
        closed = [w for w in wedges if not w.get("limited")]
        pool = closed if len(closed) >= 2 else wedges
        line = dict(pool[len(pool) // 2])
        mid = _median([w["lwph"] for w in pool])
        line["lwph"] = int(round(mid))
        line["cy"] = round(float(mid) / (2.0 * H), 4)
        line["limited"] = int(len(closed) < 2)
        line["n"] = len(wedges)
    center = measured.get("C")
    corners = [measured[n] for n in ("TL", "TR", "BL", "BR") if n in measured]
    corner_cy = None
    if corners:
        cv = sorted(c["mtf50_cy"] for c in corners)
        corner_cy = cv[len(cv) // 2] if len(cv) % 2 else 0.5 * (cv[len(cv) // 2 - 1] + cv[len(cv) // 2])
    field_vals = [measured[n]["mtf50_cy"] for n in measured]
    field_cy = None
    min_cy = None
    if field_vals:
        fv = sorted(field_vals)
        field_cy = fv[len(fv) // 2] if len(fv) % 2 else 0.5 * (fv[len(fv) // 2 - 1] + fv[len(fv) // 2])
        min_cy = fv[0]
    cy_val = None if center is None else center["mtf50_cy"]
    n_edges = sum(measured[n]["n_edges"] for n in measured)
    return {
        "ok": cy_val is not None,
        "mtf50_cy": None if cy_val is None else round(float(cy_val), 4),
        "mtf50_lwph": None if cy_val is None else int(round(2.0 * float(cy_val) * H)),
        "corner_cy": None if corner_cy is None else round(float(corner_cy), 4),
        "min_cy": None if min_cy is None else round(float(min_cy), 4),
        "field_cy": None if field_cy is None else round(float(field_cy), 4),
        "rise_px": None if center is None else center.get("rise_px"),
        "mtf40": None if center is None else center.get("mtf40"),
        "n_edges": n_edges,
        "n_sites": len(measured),
        "center": center,
        "corners": corners,
        "chart": chart,
        "sites": {n: measured[n]["mtf50_cy"] for n in measured},
        "grey": grey,
        "color": color,
        "wedges": wedges,
        "rises": rises,
        "rise_n": len(rises),
        "rise_lwph": None if len(rises) < 2 or any(r.get("lwph") is None for r in rises) else int(round(_median([r["lwph"] for r in rises]))),
        "rise_limited": 0 if len(rises) < 2 else int(any(r.get("limited") for r in rises)),
        "line_cy": None if line is None else line["cy"],
        "line_lwph": None if line is None else line["lwph"],
        "line_limited": 0 if line is None else int(line.get("limited") or 0),
        "line_n": 0 if line is None else int(line.get("n") or 0),
        "sheet_ok": int(bool(grey.get("ok")) and bool(color.get("ok")) and line is not None and len(rises) >= 2 and all(r.get("lwph") is not None for r in rises)),
        "field_map": field,
        "mid_cy": field.get("mid_cy"),
        "outer_cy": field.get("outer_cy"),
        "field": field.get("field"),
        "scale": field.get("scale"),
        "tilt": int(field.get("tilt") or 0),
        "field_sites": field.get("sites") or [],
    }


def _median(vals):
    s = sorted(vals)
    n = len(s)
    if n == 0:
        return None
    if n % 2:
        return float(s[n // 2])
    return 0.5 * (s[n // 2 - 1] + s[n // 2])


def _grade(cy: float | None) -> str:
    if cy is None:
        return "none"
    if cy < SOFT:
        return "soft"
    if cy < GOOD:
        return "ok"
    return "good"


def _sheet_detail(left: dict, right: dict) -> str:
    def one(eye, tag):
        line = eye.get("line_lwph")
        grey = eye.get("grey") or {}
        color = eye.get("color") or {}
        line_s = "—" if line is None else (("≥%d" % line) if eye.get("line_limited") else str(line))
        grey_s = "—" if not grey.get("ok") else ("%d/20" % int(grey.get("resolved") or 0))
        color_s = "—" if not color.get("patches") else str(int(color.get("patches") or 0))
        rise = eye.get("rise_lwph")
        rise_s = "—" if rise is None else (("≥%d" % rise) if eye.get("rise_limited") else str(rise))
        squares = len(eye.get("field_sites") or [])
        return "%s squares %d/15 line %s rise %s grey %s color %s" % (tag, squares, line_s, rise_s, grey_s, color_s)

    return one(left, "L") + ". " + one(right, "R") + "."


def _hint_single(left: dict) -> tuple[str, str]:
    """Focus hint for the one SC233HGS camera."""
    lc = left.get("mtf50_cy")
    lp = left.get("peak_cy") or 0.0
    if left.get("chart") is None:
        return (
            "no_chart",
            "This test needs the ISO 12233 resolution chart (black frame, line wedges, the two rising scales, greyscale, color patches, slanted squares). Hold that printed chart at 50 cm so it fills the view.",
        )
    if lc is None:
        return (
            "no_edge",
            "Chart seen. The spiral squares are visible, but the slanted edges are not measurable yet. Fill the view and hold still.",
        )
    detail = "CAM0 center %.3f" % lc
    if left.get("mid_cy") is not None:
        detail += " mid %.3f" % left["mid_cy"]
    if left.get("outer_cy") is not None:
        detail += " outer %.3f" % left["outer_cy"]
    if left.get("field") is not None:
        detail += " field %.2f" % left["field"]
    if left.get("scale") is not None:
        detail += " scale %.2f" % left["scale"]
    detail += " cy/px."
    field_ok = (
        left.get("mid_cy") is not None
        and left.get("outer_cy") is not None
        and left.get("field") is not None
        and left.get("scale") is not None
    )
    field_held = field_ok and float(left.get("field") or 0) >= FIELD_HOLD
    near = ((lp - lc) / lp if lp > 0.05 else 0.0) < 0.08
    if (
        near
        and left.get("searched")
        and lc >= GOOD
        and left.get("sheet_ok")
        and field_held
        and not left.get("tilt")
        and left.get("samples", 0) >= 4
    ):
        return (
            "in_focus",
            "Peak focus across the fisheye field. Lock the lens ring. MTF50 %.2f cy/px. %s" % (lc, detail),
        )
    if left.get("tilt") and lc >= SOFT:
        return ("soft", "One side of the fisheye field is softer. Square the chart to the glass. %s" % detail)
    if field_ok and not left.get("tilt") and lc >= SOFT and not field_held:
        return ("soft", "CAM0 fisheye field is soft after the chart scale. Keep turning the lens. %s" % detail)
    if lc >= GOOD and not field_ok:
        return ("improving", "Center is readable. The fisheye field still needs the mid and outer squares. %s" % detail)
    if ((lp - lc) / lp if lp > 0.05 else 0.0) > 0.10:
        return ("turn_back", "Softer than the peak. Turn the lens back a little. %s" % detail)
    if lc < SOFT:
        return (
            "soft",
            "Soft. Loosen the lock ring and turn the M12 lens slowly. Watch the number climb, then lock at the peak. %s"
            % detail,
        )
    return ("improving", "Keep turning slowly. Stop when the number stops rising, then lock. %s" % detail)


def _hint(left: dict, right: dict) -> tuple[str, str]:
    lc = left.get("mtf50_cy")
    rc = right.get("mtf50_cy")
    lp = left.get("peak_cy") or 0.0
    rp = right.get("peak_cy") or 0.0
    saw_l = left.get("chart") is not None
    saw_r = right.get("chart") is not None
    if not saw_l and not saw_r:
        return (
            "no_chart",
            "This test needs the ISO 12233 resolution chart (black frame, line wedges, the two rising scales, greyscale, color patches, slanted squares). Hold that printed chart at 50 cm so it fills both views.",
        )
    if lc is None and rc is None:
        return (
            "no_edge",
            "Chart seen. The spiral squares are visible, but the slanted edges are not measurable yet. Fill both views and hold still.",
        )
    if lc is None or rc is None:
        miss = "left" if lc is None else "right"
        return (
            "one_eye",
            "Chart seen on one eye only. Center it so both cameras see the same slanted edge (%s missing)."
            % miss,
        )
    l_off = (lp - lc) / lp if lp > 0.05 else 0.0
    r_off = (rp - rc) / rp if rp > 0.05 else 0.0
    near = l_off < 0.08 and r_off < 0.08
    def field_part(eye, tag, center):
        text = "%s center %.3f" % (tag, center)
        if eye.get("mid_cy") is not None:
            text += " mid %.3f" % eye["mid_cy"]
        if eye.get("outer_cy") is not None:
            text += " outer %.3f" % eye["outer_cy"]
        if eye.get("field") is not None:
            text += " field %.2f" % eye["field"]
        if eye.get("scale") is not None:
            text += " scale %.2f" % eye["scale"]
        return text

    detail = field_part(left, "LEFT CAM0", lc) + ". " + field_part(right, "RIGHT CAM1", rc) + " cy/px."
    detail += " " + _sheet_detail(left, right)
    searched = bool(left.get("searched")) and bool(right.get("searched"))
    sheet = bool(left.get("sheet_ok")) and bool(right.get("sheet_ok"))
    field_ok = (
        left.get("mid_cy") is not None
        and right.get("mid_cy") is not None
        and left.get("outer_cy") is not None
        and right.get("outer_cy") is not None
        and left.get("field") is not None
        and right.get("field") is not None
        and left.get("scale") is not None
        and right.get("scale") is not None
    )
    tilted = bool(left.get("tilt")) or bool(right.get("tilt"))
    field_held = field_ok and float(left.get("field") or 0) >= FIELD_HOLD and float(right.get("field") or 0) >= FIELD_HOLD
    if near and searched and lc >= GOOD and rc >= GOOD and sheet and field_held and not tilted and left.get("samples", 0) >= 4 and right.get("samples", 0) >= 4:
        return (
            "in_focus",
            "Peak focus across the fisheye field. Lock the lens ring on both eyes. MTF50 L %.2f  R %.2f cy/px. %s"
            % (lc, rc, detail),
        )
    if tilted and lc >= SOFT and rc >= SOFT:
        return (
            "soft",
            "One side of the fisheye field is softer. Square the chart to the glasses. %s"
            % detail,
        )
    if field_ok and not tilted and lc >= SOFT and rc >= SOFT and not field_held:
        weak = []
        if float(left.get("field") or 0) < FIELD_HOLD:
            weak.append("LEFT CAM0")
        if float(right.get("field") or 0) < FIELD_HOLD:
            weak.append("RIGHT CAM1")
        if len(weak) > 1:
            text = "LEFT CAM0 and RIGHT CAM1 fisheye fields are soft after the chart scale. Keep turning both lenses. %s"
        else:
            text = "%s fisheye field is soft after the chart scale. Keep turning that lens. %%s" % weak[0]
        return ("soft", text % detail)
    if lc >= GOOD and rc >= GOOD and not field_ok:
        return (
            "improving",
            "Center is readable. The fisheye field still needs the mid and outer squares. %s"
            % detail,
        )
    if lc >= GOOD and rc >= GOOD and not sheet:
        return (
            "improving",
            "Center is readable. Confirm the line wedges, the two rising scales, the greyscale, and the color patches. %s"
            % detail,
        )
    if l_off > 0.10 or r_off > 0.10:
        which = []
        if l_off > 0.10:
            which.append("left")
        if r_off > 0.10:
            which.append("right")
        return (
            "turn_back",
            "Softer than the peak on %s. Turn the lens back a little. %s"
            % (" and ".join(which), detail),
        )
    if lc < SOFT or rc < SOFT:
        return (
            "soft",
            "Soft. Loosen the lock ring and turn the M12 lens slowly. Watch the number climb, then lock at the peak. %s"
            % detail,
        )
    return (
        "improving",
        "Keep turning slowly. Stop when both numbers stop rising, then lock. %s" % detail,
    )


class FocusMeter:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.running = False
        self.distance_mm = DISTANCE_MM
        self.left: dict = {}
        self.right: dict = {}
        self.hint = ""
        self.verdict = "idle"
        self.t = 0.0
        self._hist_l = deque(maxlen=HIST)
        self._hist_r = deque(maxlen=HIST)
        self._peak_l = 0.0
        self._peak_r = 0.0
        self._prev_l = None
        self._prev_r = None
        self._hold_l = None
        self._hold_r = None
        self._samples = 0
        self._site_l = {name: deque(maxlen=HIST) for name in ("C", "TL", "TR", "BL", "BR")}
        self._site_r = {name: deque(maxlen=HIST) for name in ("C", "TL", "TR", "BL", "BR")}
        self._zone_l = {name: deque(maxlen=HIST) for name in ("mid", "outer", "field")}
        self._zone_r = {name: deque(maxlen=HIST) for name in ("mid", "outer", "field")}
        self._tilt_l = deque(maxlen=HIST)
        self._tilt_r = deque(maxlen=HIST)
        self._searched_l = False
        self._searched_r = False

    def status(self) -> dict:
        with self.lock:
            return {
                "running": self.running,
                "chart": "ISO12233",
                "method": "fisheye field SFR, line wedges, greyscale, color",
                "distance_mm": self.distance_mm,
                "cap_w": W,
                "cap_h": H,
                "left": dict(self.left),
                "right": dict(self.right),
                "hint": self.hint,
                "verdict": self.verdict,
                "t": self.t,
                "soft": SOFT,
                "good": GOOD,
            }

    def start(self) -> dict:
        with self.lock:
            self.running = True
            self._hist_l.clear()
            self._hist_r.clear()
            for hist in list(self._site_l.values()) + list(self._site_r.values()) + list(self._zone_l.values()) + list(self._zone_r.values()):
                hist.clear()
            self._tilt_l.clear()
            self._tilt_r.clear()
            self._peak_l = self._peak_r = 0.0
            self._searched_l = self._searched_r = False
            self._prev_l = self._prev_r = None
            self._hold_l = self._hold_r = None
            self._samples = 0
            self.left = {}
            self.right = {}
            self.verdict = "no_chart"
            self.hint = (
                "Hold the ISO 12233 chart at 50 cm. It looks like the picture "
                "on the left: black frame, line wedges, the two rising scales, greyscale, color patches, slanted squares."
            )
        return self.status()

    def stop(self) -> dict:
        st = self.status()
        with self.lock:
            self.running = False
        try:
            tmp = FOCUS_PATH + ".tmp"
            with open(tmp, "w") as fh:
                json.dump(st, fh, indent=2)
            os.replace(tmp, FOCUS_PATH)
            st["saved"] = FOCUS_PATH
        except OSError:
            st["saved"] = ""
        st["running"] = False
        return st

    def _smooth_sites(self, hist, raw):
        sites = dict(raw.get("sites") or {})
        if not sites:
            return raw
        out = {}
        for name, val in sites.items():
            bucket = hist.get(name)
            if bucket is None or val is None:
                continue
            bucket.append(float(val))
            out[name] = round(float(_median(list(bucket))), 4)
        if not out:
            return raw
        raw = dict(raw)
        raw["sites"] = out
        corners = [out[name] for name in ("TL", "TR", "BL", "BR") if name in out]
        field = list(out.values())
        if corners:
            raw["corner_cy"] = round(float(_median(corners)), 4)
        if field:
            raw["min_cy"] = round(float(min(field)), 4)
        if raw.get("center") and "C" in out:
            center = dict(raw["center"])
            center["mtf50_cy"] = out["C"]
            center["mtf50_lwph"] = int(round(2.0 * out["C"] * H))
            raw["center"] = center
        smoothed = []
        for corner in raw.get("corners") or []:
            corner = dict(corner)
            name = corner.get("name")
            if name in out:
                corner["mtf50_cy"] = out[name]
                corner["mtf50_lwph"] = int(round(2.0 * out[name] * H))
            smoothed.append(corner)
        raw["corners"] = smoothed
        return raw

    def _smooth_field(self, hist, raw):
        raw = dict(raw)
        for key, out_key in (("mid", "mid_cy"), ("outer", "outer_cy"), ("field", "field")):
            val = raw.get(out_key)
            if val is None:
                continue
            hist[key].append(float(val))
            raw[out_key] = round(float(_median(list(hist[key]))), 4 if key != "field" else 3)
        return raw

    def _smooth_tilt(self, hist, raw):
        raw = dict(raw)
        hist.append(int(raw.get("tilt") or 0))
        # One bowed edge can drop a side for a single frame. Keep the chart-square call only when it repeats.
        raw["tilt"] = 1 if len(hist) >= 3 and sum(hist) >= 3 else 0
        return raw

    def _stable(self, hist, raw, hold):
        cy = raw.get("mtf50_cy")
        now = time.monotonic()
        if cy is not None:
            hist.append(float(cy))
            hold = (now, dict(raw), _median(list(hist)))
        elif hold is not None and now - hold[0] < 1.2:
            raw = dict(hold[1])
            raw["held"] = 1
        else:
            hist.clear()
            hold = None
        med = None if hold is None else hold[2]
        return raw, med, hold

    def update(self, nv_left, nv_right=None) -> dict:
        if not self.running:
            return self.status()
        if nv_right is None:
            return self._update_single(nv_left)
        try:
            raw_l = measure_eye(nv_left)
            raw_r = measure_eye(nv_right)
        except Exception as exc:
            with self.lock:
                self.hint = "MTF error: %s" % exc
                self.verdict = "error"
            return self.status()
        with self.lock:
            raw_l = self._smooth_sites(self._site_l, raw_l)
            raw_r = self._smooth_sites(self._site_r, raw_r)
            raw_l = self._smooth_field(self._zone_l, raw_l)
            raw_r = self._smooth_field(self._zone_r, raw_r)
            raw_l = self._smooth_tilt(self._tilt_l, raw_l)
            raw_r = self._smooth_tilt(self._tilt_r, raw_r)
            raw_l, med_l, self._hold_l = self._stable(self._hist_l, raw_l, self._hold_l)
            raw_r, med_r, self._hold_r = self._stable(self._hist_r, raw_r, self._hold_r)
            if med_l is not None:
                if self._peak_l > 0.05 and med_l < self._peak_l - 0.02:
                    self._searched_l = True
                self._peak_l = max(self._peak_l, med_l)
            if med_r is not None:
                if self._peak_r > 0.05 and med_r < self._peak_r - 0.02:
                    self._searched_r = True
                self._peak_r = max(self._peak_r, med_r)
            left = dict(raw_l)
            right = dict(raw_r)
            left["mtf50_cy"] = None if med_l is None else round(med_l, 4)
            right["mtf50_cy"] = None if med_r is None else round(med_r, 4)
            if left["mtf50_cy"] is not None:
                left["mtf50_lwph"] = int(round(2.0 * left["mtf50_cy"] * H))
            if right["mtf50_cy"] is not None:
                right["mtf50_lwph"] = int(round(2.0 * right["mtf50_cy"] * H))
            left["peak_cy"] = round(self._peak_l, 4)
            right["peak_cy"] = round(self._peak_r, 4)
            left["searched"] = int(self._searched_l)
            right["searched"] = int(self._searched_r)
            left["grade"] = _grade(left["mtf50_cy"])
            right["grade"] = _grade(right["mtf50_cy"])
            left["rising"] = int(
                self._prev_l is not None
                and left["mtf50_cy"] is not None
                and left["mtf50_cy"] > self._prev_l + 0.004
            )
            right["rising"] = int(
                self._prev_r is not None
                and right["mtf50_cy"] is not None
                and right["mtf50_cy"] > self._prev_r + 0.004
            )
            self._prev_l = left["mtf50_cy"]
            self._prev_r = right["mtf50_cy"]
            self._samples += 1
            left["samples"] = self._samples
            right["samples"] = self._samples
            left["limited"] = int(left.get("mtf50_cy") is not None and left["mtf50_cy"] >= 0.495)
            right["limited"] = int(right.get("mtf50_cy") is not None and right["mtf50_cy"] >= 0.495)
            self.left = left
            self.right = right
            self.verdict, self.hint = _hint(left, right)
            self.t = time.monotonic()
        return self.status()

    def _update_single(self, nv_left) -> dict:
        try:
            raw_l = measure_eye(nv_left)
        except Exception as exc:
            with self.lock:
                self.hint = "MTF error: %s" % exc
                self.verdict = "error"
            return self.status()
        with self.lock:
            raw_l = self._smooth_sites(self._site_l, raw_l)
            raw_l = self._smooth_field(self._zone_l, raw_l)
            raw_l = self._smooth_tilt(self._tilt_l, raw_l)
            raw_l, med_l, self._hold_l = self._stable(self._hist_l, raw_l, self._hold_l)
            if med_l is not None:
                if self._peak_l > 0.05 and med_l < self._peak_l - 0.02:
                    self._searched_l = True
                self._peak_l = max(self._peak_l, med_l)
            left = dict(raw_l)
            left["mtf50_cy"] = None if med_l is None else round(med_l, 4)
            if left["mtf50_cy"] is not None:
                left["mtf50_lwph"] = int(round(2.0 * left["mtf50_cy"] * H))
            left["peak_cy"] = round(self._peak_l, 4)
            left["searched"] = int(self._searched_l)
            left["grade"] = _grade(left["mtf50_cy"])
            left["rising"] = int(
                self._prev_l is not None
                and left["mtf50_cy"] is not None
                and left["mtf50_cy"] > self._prev_l + 0.004
            )
            self._prev_l = left["mtf50_cy"]
            self._samples += 1
            left["samples"] = self._samples
            left["limited"] = int(left.get("mtf50_cy") is not None and left["mtf50_cy"] >= 0.495)
            self.left = left
            self.right = {}
            self.verdict, self.hint = _hint_single(left)
            self.t = time.monotonic()
        return self.status()
