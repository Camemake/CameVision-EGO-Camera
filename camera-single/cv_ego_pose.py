#!/usr/bin/env python3
"""Elbow, wrist, hand, and finger pose on the CameVision NPU.

Top mode uses the body model for each elbow and wrist, then the hand
landmark model for the fingers. Wrist mode is for a camera hanging under
the wrist: the elbow is out of view, so the palm model and the hand
landmark model follow the fingers, including when a grab hides part of
the hand.
"""
from __future__ import annotations

import ctypes
import os
from ctypes import POINTER, Structure, byref, c_int, c_ubyte, c_uint8, c_uint32, c_uint64, c_void_p

import cv2
import numpy as np

POSE_PATH = "/userdata/models/yolov8n-pose.rknn"
PALM_PATH = "/userdata/models/palm_detection.rknn"
HAND_PATH = "/userdata/models/handpose.rknn"
POSE_SIZE = 640
PALM_SIZE = 192
HAND_SIZE = 224
TIPS = (
    (4, "thumb"),
    (8, "index"),
    (12, "middle"),
    (16, "ring"),
    (20, "pinky"),
)
HAND_BONES = (
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (0, 9), (9, 10), (10, 11), (11, 12),
    (0, 13), (13, 14), (14, 15), (15, 16),
    (0, 17), (17, 18), (18, 19), (19, 20),
    (5, 9), (9, 13), (13, 17),
)


def _palm_anchors() -> np.ndarray:
    anchors = []
    for stride, count in ((8, 2), (16, 6)):
        grid = PALM_SIZE // stride
        for y in range(grid):
            for x in range(grid):
                cx = (x + 0.5) / grid
                cy = (y + 0.5) / grid
                for _ in range(count):
                    anchors.append((cx, cy))
    return np.asarray(anchors, dtype=np.float32)


class _In(Structure):
    _fields_ = [
        ("index", c_uint32),
        ("buf", c_void_p),
        ("size", c_uint32),
        ("pass_through", c_uint8),
        ("_pad", c_uint8 * 3),
        ("type", c_uint32),
        ("fmt", c_uint32),
    ]


class _Out(Structure):
    _fields_ = [
        ("want_float", c_uint8),
        ("is_prealloc", c_uint8),
        ("index", c_uint32),
        ("buf", c_void_p),
        ("size", c_uint32),
    ]


class _Rknn:
    def __init__(self, path: str, out_shapes: list[tuple]):
        self.lib = ctypes.CDLL("/oem/usr/lib/librknnrt.so")
        self.lib.rknn_init.argtypes = [POINTER(c_uint64), c_void_p, c_uint32, c_uint32, c_void_p]
        self.lib.rknn_init.restype = c_int
        self.lib.rknn_inputs_set.argtypes = [c_uint64, c_uint32, c_void_p]
        self.lib.rknn_inputs_set.restype = c_int
        self.lib.rknn_run.argtypes = [c_uint64, c_void_p]
        self.lib.rknn_run.restype = c_int
        self.lib.rknn_outputs_get.argtypes = [c_uint64, c_uint32, c_void_p, c_void_p]
        self.lib.rknn_outputs_get.restype = c_int
        self.lib.rknn_outputs_release.argtypes = [c_uint64, c_uint32, c_void_p]
        self.lib.rknn_outputs_release.restype = c_int
        self.lib.rknn_destroy.argtypes = [c_uint64]
        data = open(path, "rb").read()
        self.blob = (c_ubyte * len(data)).from_buffer_copy(data)
        self.ctx = c_uint64()
        if self.lib.rknn_init(byref(self.ctx), self.blob, c_uint32(len(data)), c_uint32(0), None) != 0:
            raise RuntimeError("npu model did not start: " + path)
        self.outs = [np.empty(shape, np.float32) for shape in out_shapes]

    def run(self, rgb: np.ndarray) -> list[np.ndarray]:
        sample = np.ascontiguousarray(rgb)
        entered = _In()
        entered.index = 0
        entered.buf = sample.ctypes.data
        entered.size = sample.nbytes
        entered.pass_through = 0
        entered.type = 3
        entered.fmt = 1
        if self.lib.rknn_inputs_set(self.ctx, 1, byref(entered)) != 0 or self.lib.rknn_run(self.ctx, None) != 0:
            raise RuntimeError("npu run failed")
        slots = (_Out * len(self.outs))()
        for i, dest in enumerate(self.outs):
            slots[i].want_float = 1
            slots[i].is_prealloc = 1
            slots[i].index = i
            slots[i].buf = dest.ctypes.data
            slots[i].size = dest.nbytes
        if self.lib.rknn_outputs_get(self.ctx, len(self.outs), slots, None) != 0:
            raise RuntimeError("npu output failed")
        self.lib.rknn_outputs_release(self.ctx, len(self.outs), slots)
        return self.outs


def _letterbox(bgr, size: int, pad: int = 114):
    h, w = bgr.shape[:2]
    scale = min(size / float(w), size / float(h))
    nw, nh = int(round(w * scale)), int(round(h * scale))
    canvas = np.full((size, size, 3), pad, np.uint8)
    ox, oy = (size - nw) // 2, (size - nh) // 2
    canvas[oy : oy + nh, ox : ox + nw] = cv2.resize(bgr, (nw, nh))
    return canvas, scale, ox, oy


def _sigmoid(x):
    return 1.0 / (1.0 + np.exp(-np.clip(x, -40.0, 40.0)))


def _nms(boxes, scores, thresh: float):
    if len(boxes) == 0:
        return []
    order = np.argsort(scores)[::-1]
    keep = []
    while order.size:
        i = int(order[0])
        keep.append(i)
        if order.size == 1:
            break
        rest = order[1:]
        xx1 = np.maximum(boxes[i, 0], boxes[rest, 0])
        yy1 = np.maximum(boxes[i, 1], boxes[rest, 1])
        xx2 = np.minimum(boxes[i, 2], boxes[rest, 2])
        yy2 = np.minimum(boxes[i, 3], boxes[rest, 3])
        inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
        area_i = max(0.0, boxes[i, 2] - boxes[i, 0]) * max(0.0, boxes[i, 3] - boxes[i, 1])
        area_r = np.maximum(0.0, boxes[rest, 2] - boxes[rest, 0]) * np.maximum(0.0, boxes[rest, 3] - boxes[rest, 1])
        iou = inter / np.maximum(area_i + area_r - inter, 1e-6)
        order = rest[iou <= thresh]
    return keep


def _decode_pose(heads, keypoints, score_thr: float = 0.35):
    boxes = []
    scores = []
    indexes = []
    strides = (8, 16, 32)
    offset = 0
    bins = np.arange(16, dtype=np.float32)
    for head, stride in zip(heads, strides):
        feat = head[0]
        conf = _sigmoid(feat[64])
        grid_h, grid_w = conf.shape
        ys, xs = np.where(conf >= score_thr)
        if ys.size:
            dfl = feat[:64, ys, xs].reshape(ys.size, 4, 16)
            dfl = dfl - dfl.max(axis=2, keepdims=True)
            prob = np.exp(dfl)
            prob /= np.maximum(prob.sum(axis=2, keepdims=True), 1e-6)
            dist = (prob * bins).sum(axis=2)
            cx = (xs.astype(np.float32) + 0.5) * stride
            cy = (ys.astype(np.float32) + 0.5) * stride
            boxes.append(
                np.stack(
                    (
                        cx - dist[:, 0] * stride,
                        cy - dist[:, 1] * stride,
                        cx + dist[:, 2] * stride,
                        cy + dist[:, 3] * stride,
                    ),
                    axis=1,
                )
            )
            scores.append(conf[ys, xs].astype(np.float32))
            indexes.append(offset + ys * grid_w + xs)
        offset += grid_h * grid_w
    if not boxes:
        return []
    boxes = np.concatenate(boxes, axis=0)
    scores = np.concatenate(scores, axis=0)
    indexes = np.concatenate(indexes, axis=0)
    keep = _nms(boxes, scores, 0.45)
    kpt = keypoints[0]
    people = []
    for i in keep:
        pts = np.array(kpt[:, :, int(indexes[i])], dtype=np.float32, copy=True)
        if pts.shape != (17, 3):
            pts = pts.reshape(17, 3)
        people.append({"score": float(scores[i]), "box": boxes[i], "kpt": pts})
    return people


class PoseNpu:
    def __init__(self):
        pose = POSE_PATH
        if not os.path.isfile(pose) and os.path.isfile("/userdata/models/yolov8n-pose-zoo.rknn"):
            pose = "/userdata/models/yolov8n-pose-zoo.rknn"
        self.pose = _Rknn(pose, [(1, 65, 80, 80), (1, 65, 40, 40), (1, 65, 20, 20), (1, 17, 3, 8400)])
        self.palm = _Rknn(PALM_PATH, [(1, 2016, 18), (1, 2016, 1)])
        self.hand = _Rknn(HAND_PATH, [(1, 63), (1, 1), (1, 1), (1, 63)])
        self.anchors = _palm_anchors()
        self.last_rot = {}
        self.tracks = {}
        self.stats = {}
        self.body_hold = 0
        self.held_people = []
        self.wrist_hold = None
        self.wrist_miss = 0
        self.wrist_skip = 0
        self.last_arms = {}
        self.fit_arms = []
        self.mode = "top"
        self.prev_gray = None
        self.published = None
        self.motion_mean = 99.0
        self.motion_local = 99.0
        self.palm_tick = 0

    def reset(self) -> None:
        self.last_rot = {}
        self.tracks = {}
        self.body_hold = 0
        self.held_people = []
        self.wrist_hold = None
        self.wrist_miss = 0
        self.wrist_skip = 0
        self.last_arms = {}
        self.fit_arms = []
        self.prev_gray = None
        self.published = None
        self.motion_mean = 99.0
        self.motion_local = 99.0
        self.palm_tick = 0

    def _frame_motion(self, bgr):
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        small = cv2.resize(gray, (160, 100), interpolation=cv2.INTER_AREA)
        if self.prev_gray is None:
            self.prev_gray = small
            self.motion_mean = 99.0
            self.motion_local = 99.0
            return self.motion_mean, self.motion_local
        delta = np.abs(small.astype(np.int16) - self.prev_gray.astype(np.int16))
        self.prev_gray = small
        self.motion_mean = float(delta.mean())
        blocks = delta.reshape(10, 10, 16, 10).mean(axis=(1, 3))
        self.motion_local = float(blocks.max())
        return self.motion_mean, self.motion_local

    def _still_scene(self) -> bool:
        return self.motion_mean < 1.4 and self.motion_local < 8.0

    def _copy_pose(self, pose: dict) -> dict:
        arms = []
        for arm in pose.get("arms") or []:
            arms.append(
                {
                    "side": arm["side"],
                    "elbow": list(arm["elbow"]),
                    "wrist": list(arm["wrist"]),
                }
            )
        hands = []
        for hand in pose.get("hands") or []:
            hands.append(
                {
                    "score": hand.get("score"),
                    "handed": hand.get("handed"),
                    "wrist": list(hand.get("wrist") or []),
                    "landmarks": [list(pt) for pt in hand.get("landmarks") or []],
                    "tips": [dict(tip) for tip in hand.get("tips") or []],
                    "rot": hand.get("rot"),
                }
            )
        return {
            "arms": arms,
            "hands": hands,
            "people": pose.get("people") or 0,
            "mode": pose.get("mode") or self.mode,
            "stats": dict(pose.get("stats") or {}),
        }

    def _blend_value(self, old, new, dead: float = 2.4, alpha: float = 0.82) -> float:
        if old is None:
            return float(new)
        if self.motion_mean >= 2.0 or self.motion_local >= 10.0:
            dead = 1.0
            alpha = 0.96
        if abs(float(new) - float(old)) < dead:
            return float(old)
        return float(old) + alpha * (float(new) - float(old))

    def _stabilize(self, pose: dict) -> dict:
        last = self.published
        if not last:
            return pose
        used = set()
        for hand in pose.get("hands") or []:
            best = None
            best_gap = 1e9
            for i, prev in enumerate(last.get("hands") or []):
                if i in used:
                    continue
                gap = float(
                    np.hypot(
                        float(hand["wrist"][0]) - float(prev["wrist"][0]),
                        float(hand["wrist"][1]) - float(prev["wrist"][1]),
                    )
                )
                if gap < best_gap:
                    best_gap = gap
                    best = (i, prev)
            if best is None or best_gap > 80.0:
                continue
            used.add(best[0])
            prev = best[1]
            marks = []
            for i, pt in enumerate(hand.get("landmarks") or []):
                old = prev["landmarks"][i] if i < len(prev.get("landmarks") or []) else pt
                marks.append(
                    [
                        round(self._blend_value(old[0], pt[0]), 1),
                        round(self._blend_value(old[1], pt[1]), 1),
                    ]
                )
            hand["landmarks"] = marks
            if marks:
                hand["wrist"] = [marks[0][0], marks[0][1]]
            tips = []
            for tip in hand.get("tips") or []:
                idx = {"thumb": 4, "index": 8, "middle": 12, "ring": 16, "pinky": 20}.get(tip.get("name"))
                if idx is not None and idx < len(marks):
                    tips.append({"name": tip["name"], "x": marks[idx][0], "y": marks[idx][1]})
                else:
                    tips.append(dict(tip))
            hand["tips"] = tips
        used_arms = set()
        for arm in pose.get("arms") or []:
            best = None
            best_gap = 1e9
            for i, prev in enumerate(last.get("arms") or []):
                if i in used_arms or prev.get("side") != arm.get("side"):
                    continue
                gap = float(
                    np.hypot(
                        float(arm["wrist"][0]) - float(prev["wrist"][0]),
                        float(arm["wrist"][1]) - float(prev["wrist"][1]),
                    )
                )
                if gap < best_gap:
                    best_gap = gap
                    best = (i, prev)
            if best is None or best_gap > 80.0:
                continue
            used_arms.add(best[0])
            prev = best[1]
            arm["elbow"] = [
                round(self._blend_value(prev["elbow"][0], arm["elbow"][0]), 1),
                round(self._blend_value(prev["elbow"][1], arm["elbow"][1]), 1),
                arm["elbow"][2],
            ]
            arm["wrist"] = [
                round(self._blend_value(prev["wrist"][0], arm["wrist"][0]), 1),
                round(self._blend_value(prev["wrist"][1], arm["wrist"][1]), 1),
                arm["wrist"][2],
            ]
        return pose

    def _rot_order(self, last: int) -> list[int]:
        last = int(last) % 4
        return [last, (last + 2) % 4, (last + 1) % 4, (last + 3) % 4]

    def _dedup_people(self, people):
        kept = []
        for person in people:
            wrists = [person["kpt"][idx] for idx in (9, 10) if float(person["kpt"][idx][2]) >= 0.18]
            duplicate = False
            for other in kept:
                for idx in (9, 10):
                    other_wrist = other["kpt"][idx]
                    if float(other_wrist[2]) < 0.18:
                        continue
                    for wrist in wrists:
                        if float(np.hypot(float(wrist[0]) - float(other_wrist[0]), float(wrist[1]) - float(other_wrist[1]))) < 90.0:
                            duplicate = True
                            break
                    if duplicate:
                        break
                if duplicate:
                    break
            if not duplicate:
                kept.append(person)
        return kept

    def infer(self, bgr: np.ndarray, mode: str = "top") -> dict:
        mode = "wrist" if str(mode) == "wrist" else "top"
        if mode != self.mode:
            self.reset()
            self.mode = mode
        self._frame_motion(bgr)
        still = self._still_scene()
        ready = False
        if self.published is not None:
            if mode == "wrist":
                hands = self.published.get("hands") or []
                ready = bool(hands) and all(float(hand.get("score") or 0.0) >= 0.55 for hand in hands)
            else:
                arms = self.published.get("arms") or []
                hands = self.published.get("hands") or []
                ready = (
                    bool(arms)
                    and len(hands) >= min(2, max(1, len(arms)))
                    and all(float(hand.get("score") or 0.0) >= 0.24 for hand in hands)
                    and self._pose_hands_fit(self.published)
                )
        if still and ready:
            frozen = self._copy_pose(self.published)
            frozen["stats"] = {
                "still": 1,
                "held": 1,
                "motion": round(self.motion_mean, 3),
                "local": round(self.motion_local, 3),
                "hand_runs": 0,
                "track": 0,
                "search": 0,
                "palm": 0,
            }
            return frozen
        pose = self._infer_wrist(bgr) if mode == "wrist" else self._infer_top(bgr)
        pose = self._stabilize(pose)
        pose.setdefault("stats", {})
        pose["stats"]["still"] = 0
        pose["stats"]["motion"] = round(self.motion_mean, 3)
        pose["stats"]["local"] = round(self.motion_local, 3)
        self.published = self._copy_pose(pose)
        return pose

    def _infer_top(self, bgr: np.ndarray) -> dict:
        import time

        t0 = time.monotonic()
        self.stats = {"hand_runs": 0, "track": 0, "search": 0, "palm": 0, "held": 0}
        if self.motion_local >= 10.0 or self.motion_mean >= 2.0:
            self.body_hold = 0
        if self.body_hold > 0 and self.held_people:
            people = self._held_people(bgr)
            self.body_hold -= 1
            self.stats["held"] = 1
        else:
            people = [person for person in self._people(bgr) if float(person.get("score") or 0.0) >= 0.35]
            people.sort(key=lambda person: float(person.get("score") or 0.0), reverse=True)
            people = self._dedup_people(people)[:2]
            self._hold_people(bgr, people)
            self.body_hold = 0
        self.stats["people_ms"] = round((time.monotonic() - t0) * 1000.0, 1)
        arms = []
        hands = []
        pending = []
        for person_i, person in enumerate(people):
            found = []
            for side, elbow_i, wrist_i in (("left", 7, 9), ("right", 8, 10)):
                elbow = person["kpt"][elbow_i]
                wrist = person["kpt"][wrist_i]
                if float(wrist[2]) < 0.18:
                    continue
                if float(elbow[2]) < 0.15:
                    held = self.last_arms.get("%d:%s" % (person_i, side))
                    if not held:
                        continue
                    elbow = held["elbow"]
                found.append((side, elbow, wrist))
            close = False
            if len(found) == 2:
                gap = float(np.hypot(found[0][2][0] - found[1][2][0], found[0][2][1] - found[1][2][1]))
                close = gap < max(70.0, 0.12 * float(bgr.shape[1]))
            for side, elbow, wrist in found:
                key = "%d:%s" % (person_i, side)
                arms.append(
                    {
                        "side": side,
                        "key": key,
                        "elbow": [round(float(elbow[0]), 1), round(float(elbow[1]), 1), round(float(elbow[2]), 3)],
                        "wrist": [round(float(wrist[0]), 1), round(float(wrist[1]), 1), round(float(wrist[2]), 3)],
                    }
                )
                wrist_inside = (
                    8.0 <= float(wrist[0]) < float(bgr.shape[1] - 8)
                    and 8.0 <= float(wrist[1]) < float(bgr.shape[0] - 8)
                )
                track_key = self._track_side(key, wrist) if wrist_inside else key
                hand = self._track_hand(bgr, elbow, wrist, track_key) if wrist_inside else None
                if hand is not None:
                    self.stats["track"] = int(self.stats.get("track") or 0) + 1
                pending.append([float(wrist[0]), float(wrist[1]), hand, close, elbow, wrist, side, key, wrist_inside])
        unlocked = [item for item in pending if item[2] is None and item[8]]
        unlocked.sort(key=lambda item: float(item[5][2]), reverse=True)
        unlocked = unlocked[:2]
        search_cap = 4 if not self.tracks else 6
        search_runs = 0
        for n, item in enumerate(unlocked):
            if search_runs >= search_cap:
                break
            remain_arms = len(unlocked) - n
            remain_runs = search_cap - search_runs
            share = max(2, remain_runs // max(remain_arms, 1))
            self.stats["search"] = int(self.stats.get("search") or 0) + 1
            before = int(self.stats.get("hand_runs") or 0)
            item[2] = self._hand_from_arm(bgr, item[4], item[5], item[7], run_limit=share)
            search_runs += int(self.stats.get("hand_runs") or 0) - before
        pending = [tuple(item[:8]) for item in pending]
        pending.sort(key=lambda item: 0.0 if item[2] is None else -float(item[2]["score"]))
        claimed = []
        locked_keys = set()
        for _wx, _wy, hand, close, elbow, wrist, side, key in pending:
            picked = self._pick_hand(hands, [hand] if hand is not None else [])
            if picked is not None:
                ref = wrist
                last = self.tracks.get(key)
                if last and last.get("hand"):
                    ref = last["hand"].get("wrist") or wrist
                gap = float(np.hypot(float(picked["wrist"][0]) - float(ref[0]), float(picked["wrist"][1]) - float(ref[1])))
                arm_gap = float(np.hypot(float(picked["wrist"][0]) - float(wrist[0]), float(picked["wrist"][1]) - float(wrist[1])))
                length = float(np.hypot(float(wrist[0]) - float(elbow[0]), float(wrist[1]) - float(elbow[1])))
                if gap > max(72.0, 0.70 * length) or arm_gap > max(110.0, 1.15 * length):
                    picked = None
            if picked is not None:
                picked["handed"] = side
                hands.append(picked)
                claimed.append(key)
                locked_keys.add(key)
                self._save_track(bgr, key, picked)
        extra = self._track_extra(bgr)
        if extra is not None and all(
            float(np.hypot(float(extra["wrist"][0]) - float(hand["wrist"][0]), float(extra["wrist"][1]) - float(hand["wrist"][1]))) >= 80.0
            for hand in hands
        ):
            best_arm = None
            best_gap = 1e9
            for arm in arms:
                if arm["key"] in locked_keys:
                    continue
                gap = float(np.hypot(float(extra["wrist"][0]) - float(arm["wrist"][0]), float(extra["wrist"][1]) - float(arm["wrist"][1])))
                if gap < best_gap:
                    best_gap = gap
                    best_arm = arm
            if best_arm is not None and best_gap < 160.0:
                elbow = best_arm["elbow"]
                wrist = best_arm["wrist"]
                length = float(np.hypot(float(wrist[0]) - float(elbow[0]), float(wrist[1]) - float(elbow[1])))
                marks = np.asarray(extra.get("landmarks") or [], dtype=np.float32)
                if self._hand_fits_arm(marks, elbow, wrist, length):
                    extra["handed"] = best_arm["side"]
                    hands.append(extra)
                    claimed.append(best_arm["key"])
                    locked_keys.add(best_arm["key"])
                    if extra.get("rot") is not None:
                        self.last_rot[best_arm["key"]] = int(extra.get("rot"))
                    self._save_track(bgr, best_arm["key"], extra)
        missing = [arm for arm in arms if arm["key"] not in locked_keys]
        self.palm_tick = int(self.palm_tick) + 1
        if missing and int(self.stats.get("hand_runs") or 0) < 6 and (self.palm_tick % 4 == 1):
            self.stats["palm"] = 1
            for palm in self._palms(bgr, 0.28):
                hand = self._hand(bgr, palm)
                if hand is None:
                    hand = self._hand_from_palm(bgr, palm)
                if hand is None:
                    continue
                if any(
                    float(np.hypot(float(hand["wrist"][0]) - float(other["wrist"][0]), float(hand["wrist"][1]) - float(other["wrist"][1]))) < 80.0
                    for other in hands
                ):
                    continue
                best_arm = None
                best_gap = 1e9
                for arm in missing:
                    gap = float(np.hypot(float(hand["wrist"][0]) - float(arm["wrist"][0]), float(hand["wrist"][1]) - float(arm["wrist"][1])))
                    if gap < best_gap:
                        best_gap = gap
                        best_arm = arm
                if best_arm is not None and best_gap < 120.0:
                    elbow = best_arm["elbow"]
                    wrist = best_arm["wrist"]
                    length = float(np.hypot(float(wrist[0]) - float(elbow[0]), float(wrist[1]) - float(elbow[1])))
                    marks = np.asarray(hand.get("landmarks") or [], dtype=np.float32)
                    if not self._hand_fits_arm(marks, elbow, wrist, length):
                        continue
                    hand["handed"] = best_arm["side"]
                    hands.append(hand)
                    claimed.append(best_arm["key"])
                    locked_keys.add(best_arm["key"])
                    if hand.get("rot") is not None:
                        self.last_rot[best_arm["key"]] = int(hand.get("rot"))
                    self._save_track(bgr, best_arm["key"], hand)
                    missing = [arm for arm in missing if arm["key"] != best_arm["key"]]
                if not missing:
                    break
        for key in list(self.tracks):
            if key not in claimed:
                self.tracks.pop(key, None)
        # Freeze must judge the lock against the body wrists, not the followed wrists.
        self.fit_arms = [
            {
                "side": arm["side"],
                "elbow": list(arm["elbow"]),
                "wrist": list(arm["wrist"]),
            }
            for arm in arms
        ]
        arms = self._follow_arms(arms, hands)
        published = []
        for arm in arms:
            published.append(
                {
                    "side": arm["side"],
                    "elbow": arm["elbow"],
                    "wrist": arm["wrist"],
                }
            )
        self.last_arms = {arm["key"]: arm for arm in arms}
        if not arms:
            self.tracks = {}
        if not self.stats.get("held"):
            self.body_hold = 3 if self.tracks else 0
        elif not self.tracks:
            self.body_hold = 0
        self.stats["total_ms"] = round((time.monotonic() - t0) * 1000.0, 1)
        self.stats["tracks"] = len(self.tracks)
        return {"arms": published, "hands": hands, "people": len(people), "mode": "top", "stats": dict(self.stats)}

    def _infer_wrist(self, bgr: np.ndarray) -> dict:
        import time

        t0 = time.monotonic()
        self.stats = {"hand_runs": 0, "track": 0, "search": 0, "palm": 0, "held": 0}
        hand = self._track_wrist(bgr)
        if hand is not None:
            self.stats["track"] = 1
            self.wrist_skip = 0
        else:
            self.stats["search"] = 1
            hand = self._search_wrist(bgr)
        if hand is not None:
            self.wrist_hold = hand
            self.wrist_miss = 0
            self.wrist_skip = 0
            self._save_track(bgr, "wrist", hand)
        else:
            self.wrist_hold = None
            self.wrist_miss = 0
            self.wrist_skip = 0
            self.tracks.pop("wrist", None)
        hands = [hand] if hand is not None else []
        self.stats["total_ms"] = round((time.monotonic() - t0) * 1000.0, 1)
        self.stats["tracks"] = len(self.tracks)
        return {"arms": [], "hands": hands, "people": 1 if hands else 0, "mode": "wrist", "stats": dict(self.stats)}

    def _track_wrist(self, bgr):
        last = self.tracks.get("wrist")
        if not last:
            return None
        h, w = bgr.shape[:2]
        pts = np.asarray(last["landmarks"], dtype=np.float32)
        pts[:, 0] *= float(w)
        pts[:, 1] *= float(h)
        mn = pts.min(axis=0)
        mx = pts.max(axis=0)
        center = 0.5 * (mn + mx)
        half = max(80.0, 1.05 * float(max(mx[0] - mn[0], mx[1] - mn[1], 64.0)))
        crop, x0, y0 = self._square_crop(bgr, center[0], center[1], half)
        if crop is None:
            return None
        last_rot = int(last.get("rot") or self.last_rot.get("wrist", 0))
        best = None
        for rot in self._rot_order(last_rot):
            hit = self._eval_wrist_crop(crop, rot, x0, y0, 0.32)
            if hit is None:
                continue
            score, mapped, rot = hit
            span = float(max(mapped[:, 0].max() - mapped[:, 0].min(), mapped[:, 1].max() - mapped[:, 1].min()))
            if span < max(48.0, 0.20 * float(min(h, w))):
                continue
            if best is None or score > best[0]:
                best = (score, mapped, rot)
            if score >= 0.62:
                break
        if best is None:
            return None
        score, mapped, rot = best
        return self._pack_hand("wrist", score, mapped, rot)

    def _search_wrist(self, bgr):
        h, w = bgr.shape[:2]
        long_side = float(max(h, w))
        ordered = [
            (0.50 * w, 0.50 * h, 0.36 * long_side),
            (0.50 * w, 0.58 * h, 0.48 * long_side),
            (0.62 * w, 0.42 * h, 0.38 * long_side),
            (0.55 * w, 0.70 * h, 0.42 * long_side),
            (0.38 * w, 0.50 * h, 0.36 * long_side),
        ]
        skin = self._skin_box(bgr)
        if skin is not None:
            ordered.append(skin)
        self.stats["palm"] = 1
        for palm in self._palms(bgr, 0.18):
            box = palm[0:4].reshape(2, 2)
            center = box.mean(axis=0)
            half = max(72.0, 0.85 * float(max(box[1, 0] - box[0, 0], box[1, 1] - box[0, 1], 48.0)))
            ordered.append((float(center[0]), float(center[1]), half))
        best = None
        runs = 0
        last = int(self.last_rot.get("wrist", 0))
        rotations = [last, 0, 2]
        seen = []
        for rot in rotations:
            if rot not in seen:
                seen.append(rot)
        min_span = max(48.0, 0.20 * float(min(h, w)))
        for cx, cy, half in ordered:
            crop, x0, y0 = self._square_crop(bgr, cx, cy, half)
            if crop is None:
                continue
            for rot in seen:
                if runs >= 8:
                    break
                runs += 1
                hit = self._eval_wrist_crop(crop, rot, x0, y0, 0.34)
                if hit is None:
                    continue
                score, mapped, rot = hit
                span = float(max(mapped[:, 0].max() - mapped[:, 0].min(), mapped[:, 1].max() - mapped[:, 1].min()))
                tips = mapped[[4, 8, 12, 16, 20], :2]
                tip_span = float(max(tips[:, 0].max() - tips[:, 0].min(), tips[:, 1].max() - tips[:, 1].min()))
                if span < min_span or tip_span < 0.45 * min_span:
                    continue
                rank = score + 0.0003 * span
                if best is None or rank > best[0]:
                    best = (rank, score, mapped, rot)
                if score >= 0.80 and span >= min_span * 1.6:
                    break
            if best is not None and best[1] >= 0.80:
                break
            if runs >= 8:
                break
        if best is None:
            return None
        _rank, score, mapped, rot = best
        return self._pack_hand("wrist", score, mapped, rot)

    def _eval_wrist_crop(self, crop, rot, x0, y0, min_score: float):
        turned = np.ascontiguousarray(np.rot90(crop, rot))
        rgb = cv2.cvtColor(cv2.resize(turned, (HAND_SIZE, HAND_SIZE)), cv2.COLOR_BGR2RGB)
        landmarks, conf, _handed, _world = self.hand.run(rgb)
        self.stats["hand_runs"] = int(self.stats.get("hand_runs") or 0) + 1
        score = float(conf.reshape(-1)[0])
        if score < float(min_score):
            return None
        mapped = self._map_hand(landmarks.reshape(21, 3).copy(), rot, crop.shape[0], crop.shape[1], x0, y0)
        span = float(max(mapped[:, 0].max() - mapped[:, 0].min(), mapped[:, 1].max() - mapped[:, 1].min()))
        if span < 28.0:
            return None
        return score, mapped, rot

    def _square_crop(self, bgr, cx, cy, half):
        h, w = bgr.shape[:2]
        x0 = int(round(float(cx) - float(half)))
        y0 = int(round(float(cy) - float(half)))
        x1 = int(round(float(cx) + float(half)))
        y1 = int(round(float(cy) + float(half)))
        pad_l, pad_t = max(0, -x0), max(0, -y0)
        pad_r, pad_b = max(0, x1 - w), max(0, y1 - h)
        crop = bgr[max(0, y0) : min(h, y1), max(0, x0) : min(w, x1)]
        if crop.size == 0:
            return None, 0, 0
        if pad_l or pad_t or pad_r or pad_b:
            crop = cv2.copyMakeBorder(crop, pad_t, pad_b, pad_l, pad_r, cv2.BORDER_REPLICATE)
        return crop, x0, y0

    def _skin_box(self, bgr):
        h, w = bgr.shape[:2]
        ycrcb = cv2.cvtColor(bgr, cv2.COLOR_BGR2YCrCb)
        mask = cv2.inRange(ycrcb, (0, 130, 70), (255, 180, 135))
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = cv2.bitwise_or(mask, cv2.inRange(hsv, (0, 30, 40), (25, 180, 255)))
        mask = cv2.medianBlur(mask, 7)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None
        contour = max(contours, key=cv2.contourArea)
        area = float(cv2.contourArea(contour))
        if area < 0.02 * float(h * w):
            return None
        x, y, bw, bh = cv2.boundingRect(contour)
        cx = x + 0.5 * bw
        cy = y + 0.5 * bh
        half = max(72.0, 0.62 * float(max(bw, bh)))
        return (float(cx), float(cy), float(half))

    def _hand_xy(self, mapped):
        pts = np.asarray(mapped, dtype=np.float32)
        if pts.ndim != 2 or pts.shape[0] < 21 or pts.shape[1] < 2:
            return None
        return pts[:, :2]

    def _hand_fits_arm(self, mapped, elbow, wrist, length) -> bool:
        xy = self._hand_xy(mapped)
        if xy is None or float(length) < 12.0:
            return False
        wrist_err = float(np.hypot(float(xy[0, 0]) - float(wrist[0]), float(xy[0, 1]) - float(wrist[1])))
        if wrist_err > max(56.0, 0.55 * float(length)):
            return False
        elbow_xy = np.array([float(elbow[0]), float(elbow[1])], np.float32)
        wrist_xy = xy[0]
        body_wrist = np.array([float(wrist[0]), float(wrist[1])], np.float32)
        # Use the body forearm, not the landmark wrist: a shifted wrist tilts the axis
        # and makes a compact hand look splayed.
        arm = body_wrist - elbow_xy
        arm_n = float(np.linalg.norm(arm))
        if arm_n < 8.0:
            return False
        arm /= arm_n
        span = float(max(xy[:, 0].max() - xy[:, 0].min(), xy[:, 1].max() - xy[:, 1].min()))
        if span > max(88.0, 1.20 * float(length)):
            return False
        tips = xy[[4, 8, 12, 16, 20]]
        tip_span = float(max(tips[:, 0].max() - tips[:, 0].min(), tips[:, 1].max() - tips[:, 1].min()))
        palm = float(np.hypot(float(xy[5, 0] - xy[17, 0]), float(xy[5, 1] - xy[17, 1])))
        if tip_span > max(48.0, 0.58 * float(length)):
            return False
        if palm >= 8.0 and tip_span > 2.15 * palm:
            return False
        # A stretched crop can score high while the fingertips splay off the real hand.
        lat = 0.0
        reach = 0.0
        for tip in tips:
            vec = tip - wrist_xy
            lat = max(lat, abs(float(vec[0] * arm[1] - vec[1] * arm[0])))
            reach = max(reach, float(np.hypot(float(vec[0]), float(vec[1]))))
        if lat > max(34.0, 0.32 * float(length)):
            return False
        if reach > max(68.0, 1.00 * float(length)):
            return False
        tip_mid = tips.mean(axis=0)
        if float(np.dot(tip_mid - wrist_xy, arm)) < 8.0:
            return False
        if float(np.linalg.norm(tip_mid - elbow_xy)) < float(np.linalg.norm(body_wrist - elbow_xy)) + 8.0:
            return False
        away = 0
        for tip, mcp in ((4, 2), (8, 5), (12, 9), (16, 13), (20, 17)):
            vec = xy[tip] - xy[mcp]
            finger = float(np.linalg.norm(vec))
            if finger >= 6.0 and float(np.dot(vec / finger, arm)) > 0.25:
                away += 1
        return away >= 3

    def _pose_hands_fit(self, pose: dict) -> bool:
        arms = self.fit_arms or pose.get("arms") or []
        hands = pose.get("hands") or []
        if not arms or not hands:
            return False
        used = set()
        for hand in hands:
            best = None
            best_gap = 1e9
            for i, arm in enumerate(arms):
                if i in used:
                    continue
                gap = float(
                    np.hypot(
                        float(hand["wrist"][0]) - float(arm["wrist"][0]),
                        float(hand["wrist"][1]) - float(arm["wrist"][1]),
                    )
                )
                if gap < best_gap:
                    best_gap = gap
                    best = (i, arm)
            if best is None:
                return False
            used.add(best[0])
            arm = best[1]
            length = float(
                np.hypot(
                    float(arm["wrist"][0]) - float(arm["elbow"][0]),
                    float(arm["wrist"][1]) - float(arm["elbow"][1]),
                )
            )
            if not self._hand_fits_arm(hand.get("landmarks") or [], arm["elbow"], arm["wrist"], length):
                return False
        return True

    def _follow_arms(self, arms, hands):
        used = set()
        followed = []
        for arm in arms:
            best = None
            best_gap = 1e9
            for i, hand in enumerate(hands):
                if i in used:
                    continue
                gap = float(
                    np.hypot(
                        float(hand["wrist"][0]) - float(arm["wrist"][0]),
                        float(hand["wrist"][1]) - float(arm["wrist"][1]),
                    )
                )
                if gap < best_gap:
                    best_gap = gap
                    best = (i, hand)
            if best is None or best_gap > 140.0:
                followed.append(arm)
                continue
            used.add(best[0])
            hand = best[1]
            dx = float(hand["wrist"][0]) - float(arm["wrist"][0])
            dy = float(hand["wrist"][1]) - float(arm["wrist"][1])
            followed.append(
                {
                    "side": arm["side"],
                    "key": arm.get("key"),
                    "elbow": [
                        round(float(arm["elbow"][0]) + 0.35 * dx, 1),
                        round(float(arm["elbow"][1]) + 0.35 * dy, 1),
                        arm["elbow"][2],
                    ],
                    "wrist": [
                        round(float(hand["wrist"][0]), 1),
                        round(float(hand["wrist"][1]), 1),
                        arm["wrist"][2],
                    ],
                }
            )
        return followed

    def _hold_people(self, bgr, people) -> None:
        h, w = bgr.shape[:2]
        held = []
        for person in people:
            kpt = np.array(person["kpt"], dtype=np.float32, copy=True)
            kpt[:, 0] /= float(w)
            kpt[:, 1] /= float(h)
            held.append({"score": float(person.get("score") or 0.0), "kpt": kpt})
        self.held_people = held

    def _held_people(self, bgr):
        h, w = bgr.shape[:2]
        people = []
        for person in self.held_people:
            kpt = np.array(person["kpt"], dtype=np.float32, copy=True)
            kpt[:, 0] *= float(w)
            kpt[:, 1] *= float(h)
            people.append({"score": person["score"], "kpt": kpt, "box": np.zeros(4, np.float32)})
        return people

    def _pick_hand(self, hands, choices):
        for choice in choices:
            if choice is None:
                continue
            palm = np.mean(np.asarray(choice["landmarks"], dtype=np.float32), axis=0)
            if any(
                float(
                    np.hypot(
                        palm[0] - np.mean(np.asarray(other["landmarks"], dtype=np.float32), axis=0)[0],
                        palm[1] - np.mean(np.asarray(other["landmarks"], dtype=np.float32), axis=0)[1],
                    )
                )
                < 70.0
                for other in hands
            ):
                continue
            return choice
        return None

    def _save_track(self, bgr, side: str, hand: dict) -> None:
        h, w = bgr.shape[:2]
        wrist = hand.get("wrist") or [0.0, 0.0]
        prev = self.tracks.get(side) or {}
        prev_wrist = prev.get("wrist_px")
        vel = [0.0, 0.0]
        if prev_wrist:
            vel = [float(wrist[0]) - float(prev_wrist[0]), float(wrist[1]) - float(prev_wrist[1])]
        self.tracks[side] = {
            "landmarks": [[float(x) / float(w), float(y) / float(h)] for x, y in hand["landmarks"]],
            "rot": int(hand.get("rot") if hand.get("rot") is not None else self.last_rot.get(side, 0)),
            "miss": 0,
            "wrist_px": [float(wrist[0]), float(wrist[1])],
            "vel": vel,
            "hand": {
                "score": hand.get("score"),
                "handed": hand.get("handed"),
                "wrist": list(hand.get("wrist") or []),
                "landmarks": [list(pt) for pt in hand.get("landmarks") or []],
                "tips": [dict(tip) for tip in hand.get("tips") or []],
                "rot": int(hand.get("rot") if hand.get("rot") is not None else self.last_rot.get(side, 0)),
            },
        }

    def _held_hand(self, bgr, side: str):
        last = self.tracks.get(side)
        if not last or not last.get("hand"):
            return None
        miss = int(last.get("miss") or 0) + 1
        if miss > 2:
            return None
        last["miss"] = miss
        held = last["hand"]
        return {
            "score": held.get("score"),
            "handed": held.get("handed"),
            "wrist": list(held.get("wrist") or []),
            "landmarks": [list(pt) for pt in held.get("landmarks") or []],
            "tips": [dict(tip) for tip in held.get("tips") or []],
            "rot": held.get("rot"),
        }

    def _pack_hand(self, side: str, score: float, pts, rot: int) -> dict:
        self.last_rot[side] = int(rot)
        tips = []
        for idx, name in TIPS:
            tips.append({"name": name, "x": round(float(pts[idx, 0]), 1), "y": round(float(pts[idx, 1]), 1)})
        return {
            "score": round(score, 3),
            "handed": side,
            "wrist": [round(float(pts[0, 0]), 1), round(float(pts[0, 1]), 1)],
            "landmarks": [[round(float(x), 1), round(float(y), 1)] for x, y, _z in pts],
            "tips": tips,
            "rot": int(rot),
        }

    def _eval_crop(self, crop, rot, x0, y0, elbow, wrist, length, min_score: float = 0.50, wrist_scale: float = 0.45):
        turned = np.ascontiguousarray(np.rot90(crop, rot))
        rgb = cv2.cvtColor(cv2.resize(turned, (HAND_SIZE, HAND_SIZE)), cv2.COLOR_BGR2RGB)
        landmarks, conf, _handed, _world = self.hand.run(rgb)
        self.stats["hand_runs"] = int(self.stats.get("hand_runs") or 0) + 1
        score = float(conf.reshape(-1)[0])
        if score < float(min_score):
            return None
        pts = landmarks.reshape(21, 3).copy()
        mapped = self._map_hand(pts, rot, crop.shape[0], crop.shape[1], x0, y0)
        wrist_err = float(np.hypot(mapped[0, 0] - float(wrist[0]), mapped[0, 1] - float(wrist[1])))
        if score < 0.70 and wrist_err > max(48.0, float(wrist_scale) * length):
            return None
        if score >= 0.70 and wrist_err > max(72.0, 0.85 * length):
            return None
        if not self._hand_fits_arm(mapped, elbow, wrist, length):
            return None
        return score, mapped, rot, wrist_err

    def _track_side(self, key: str, wrist) -> str:
        if key in self.tracks:
            return key
        best = None
        best_gap = 1e9
        for other, last in self.tracks.items():
            px = last.get("wrist_px") or (last.get("hand") or {}).get("wrist")
            if not px:
                continue
            gap = float(np.hypot(float(px[0]) - float(wrist[0]), float(px[1]) - float(wrist[1])))
            if gap < best_gap:
                best_gap = gap
                best = other
        if best is not None and best_gap <= 180.0:
            return best
        return key

    def _track_hand(self, bgr, elbow, wrist, side: str):
        last = self.tracks.get(side)
        if not last:
            return None
        h, w = bgr.shape[:2]
        pts = np.asarray(last["landmarks"], dtype=np.float32)
        pts[:, 0] *= float(w)
        pts[:, 1] *= float(h)
        direc = np.array([float(wrist[0] - elbow[0]), float(wrist[1] - elbow[1])], np.float32)
        length = float(np.linalg.norm(direc))
        if length < 12:
            return None
        vel = last.get("vel") or [0.0, 0.0]
        wrist_xy = np.array([float(wrist[0]), float(wrist[1])], np.float32)
        pred = np.array([float(pts[0, 0]) + float(vel[0]), float(pts[0, 1]) + float(vel[1])], np.float32)
        mn = pts.min(axis=0)
        mx = pts.max(axis=0)
        center = 0.5 * (mn + mx) + np.array([float(vel[0]), float(vel[1])], np.float32)
        # Follow the current wrist. A crop wide enough to cover a jump makes the hand too small.
        if float(np.hypot(float(wrist_xy[0] - pred[0]), float(wrist_xy[1] - pred[1]))) > 28.0:
            center = 0.35 * center + 0.65 * wrist_xy
            pred = wrist_xy
        half = max(56.0, 1.10 * float(max(mx[0] - mn[0], mx[1] - mn[1], 40.0)))
        crop, x0, y0 = self._square_crop(bgr, float(center[0]), float(center[1]), half)
        if crop is None:
            return None
        last_rot = int(last.get("rot") or 0)
        max_jump = max(72.0, 0.70 * length)
        for rot in (last_rot, 0, (last_rot + 2) % 4):
            hit = self._eval_track(crop, rot, x0, y0, pred, max_jump)
            if hit is None:
                continue
            score, mapped, rot = hit
            return self._pack_hand(side, score, mapped, rot)
        return None

    def _eval_track(self, crop, rot, x0, y0, pred, max_jump: float):
        turned = np.ascontiguousarray(np.rot90(crop, rot))
        rgb = cv2.cvtColor(cv2.resize(turned, (HAND_SIZE, HAND_SIZE)), cv2.COLOR_BGR2RGB)
        landmarks, conf, _handed, _world = self.hand.run(rgb)
        self.stats["hand_runs"] = int(self.stats.get("hand_runs") or 0) + 1
        score = float(conf.reshape(-1)[0])
        if score < 0.22:
            return None
        mapped = self._map_hand(landmarks.reshape(21, 3).copy(), rot, crop.shape[0], crop.shape[1], x0, y0)
        jump = float(np.hypot(float(mapped[0, 0]) - float(pred[0]), float(mapped[0, 1]) - float(pred[1])))
        if jump > float(max_jump):
            return None
        span = float(max(mapped[:, 0].max() - mapped[:, 0].min(), mapped[:, 1].max() - mapped[:, 1].min()))
        if span < 18.0 or span > 150.0:
            return None
        return score, mapped, rot

    def _track_extra(self, bgr):
        last = self.tracks.get("extra")
        if not last:
            return None
        h, w = bgr.shape[:2]
        pts = np.asarray(last["landmarks"], dtype=np.float32)
        pts[:, 0] *= float(w)
        pts[:, 1] *= float(h)
        mn = pts.min(axis=0)
        mx = pts.max(axis=0)
        center = 0.5 * (mn + mx)
        half = max(64.0, 0.95 * float(max(mx[0] - mn[0], mx[1] - mn[1], 48.0)))
        x0 = int(round(center[0] - half))
        y0 = int(round(center[1] - half))
        x1 = int(round(center[0] + half))
        y1 = int(round(center[1] + half))
        pad_l, pad_t = max(0, -x0), max(0, -y0)
        pad_r, pad_b = max(0, x1 - w), max(0, y1 - h)
        crop = bgr[max(0, y0) : min(h, y1), max(0, x0) : min(w, x1)]
        if crop.size == 0:
            return None
        if pad_l or pad_t or pad_r or pad_b:
            crop = cv2.copyMakeBorder(crop, pad_t, pad_b, pad_l, pad_r, cv2.BORDER_REPLICATE)
        last_rot = int(last.get("rot") or self.last_rot.get("extra", 0))
        best = None
        for rot in self._rot_order(last_rot):
            turned = np.ascontiguousarray(np.rot90(crop, rot))
            rgb = cv2.cvtColor(cv2.resize(turned, (HAND_SIZE, HAND_SIZE)), cv2.COLOR_BGR2RGB)
            landmarks, conf, _handed, _world = self.hand.run(rgb)
            self.stats["hand_runs"] = int(self.stats.get("hand_runs") or 0) + 1
            score = float(conf.reshape(-1)[0])
            if score < 0.40:
                continue
            mapped = self._map_hand(landmarks.reshape(21, 3).copy(), rot, crop.shape[0], crop.shape[1], x0, y0)
            if best is None or score > best[0]:
                best = (score, mapped, rot)
            if score >= 0.55:
                break
        if best is None:
            return None
        score, mapped, rot = best
        return self._pack_hand("extra", score, mapped, rot)

    def _hand_from_arm(self, bgr, elbow, wrist, side: str, side_shift: float = 0.0, run_limit=None):
        h, w = bgr.shape[:2]
        direc = np.array([float(wrist[0] - elbow[0]), float(wrist[1] - elbow[1])], np.float32)
        length = float(np.linalg.norm(direc))
        if length < 12:
            return None
        direc /= length
        perp = np.array([-direc[1], direc[0]], np.float32)
        found = []
        last = int(self.last_rot.get(side, 2))
        runs = 0
        wrist_xy = np.array([float(wrist[0]), float(wrist[1])], np.float32)
        crops = (
            (wrist_xy + direc * (0.38 * length) + perp * (side_shift * length), max(48.0, 0.55 * length)),
            (wrist_xy, max(52.0, 0.50 * length)),
            (wrist_xy + direc * (0.55 * length) + perp * (side_shift * length), max(52.0, 0.58 * length)),
        )
        # A desk hand is often upright. Try 0° first, then the last rotation and 180°.
        rot_pass = []
        for rot in (0, last, 2, 1, 3):
            if rot not in rot_pass:
                rot_pass.append(rot)
        max_runs = 6 if run_limit is None else max(3, min(6, int(run_limit)))
        run_cap = 8 if run_limit is None else min(8, int(self.stats.get("hand_runs") or 0) + max(1, int(run_limit)))
        for rot in rot_pass:
            for center, half in crops:
                crop, x0, y0 = self._square_crop(bgr, float(center[0]), float(center[1]), half)
                if crop is None:
                    continue
                if runs >= max_runs or int(self.stats.get("hand_runs") or 0) >= run_cap:
                    break
                runs += 1
                hit = self._eval_crop(crop, rot, x0, y0, elbow, wrist, length, 0.24, 0.62)
                if hit is None:
                    continue
                score, mapped, rot, wrist_err = hit
                tips = mapped[[4, 8, 12, 16, 20], :2]
                wrist_pt = mapped[0, :2]
                lat = 0.0
                reach = 0.0
                for tip in tips:
                    vec = tip - wrist_pt
                    lat = max(lat, abs(float(vec[0] * perp[0] + vec[1] * perp[1])))
                    reach = max(reach, float(np.hypot(float(vec[0]), float(vec[1]))))
                tip_span = float(max(tips[:, 0].max() - tips[:, 0].min(), tips[:, 1].max() - tips[:, 1].min()))
                rank = (
                    score
                    - 0.006 * wrist_err
                    - 0.70 * (lat / max(length, 1.0))
                    - 0.25 * (reach / max(length, 1.0))
                    - 0.15 * (tip_span / max(length, 1.0))
                )
                compact = lat <= 0.34 * length and reach <= 1.00 * length
                found.append((compact, rank, score, mapped, rot))
                if compact and score >= 0.28:
                    break
            if any(item[0] and item[2] >= 0.28 for item in found):
                break
            if runs >= max_runs or int(self.stats.get("hand_runs") or 0) >= run_cap:
                break
        if not found:
            return None
        compact = [item for item in found if item[0]]
        pool = compact if compact else found
        pool.sort(key=lambda item: item[1], reverse=True)
        _compact, _rank, score, pts, rot = pool[0]
        if score < 0.24:
            return None
        return self._pack_hand(side, score, pts, rot)

    def _map_hand(self, pts, rot, ch, cw, x0, y0):
        rot_h, rot_w = (cw, ch) if rot % 2 else (ch, cw)
        pts = np.array(pts, dtype=np.float32, copy=True)
        pts[:, 0] *= rot_w / float(HAND_SIZE)
        pts[:, 1] *= rot_h / float(HAND_SIZE)
        for i in range(21):
            x, y = float(pts[i, 0]), float(pts[i, 1])
            if rot == 1:
                x, y = (rot_h - 1) - y, x
            elif rot == 2:
                x, y = (cw - 1) - x, (ch - 1) - y
            elif rot == 3:
                x, y = y, (rot_w - 1) - x
            pts[i, 0] = x + x0
            pts[i, 1] = y + y0
        return pts

    def _people(self, bgr):
        import time

        t0 = time.monotonic()
        canvas, scale, ox, oy = _letterbox(bgr, POSE_SIZE)
        rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
        t1 = time.monotonic()
        heads = self.pose.run(rgb)
        t2 = time.monotonic()
        people = _decode_pose(heads[:3], heads[3], 0.35)
        t3 = time.monotonic()
        self.stats["letter_ms"] = round((t1 - t0) * 1000.0, 1)
        self.stats["pose_npu_ms"] = round((t2 - t1) * 1000.0, 1)
        self.stats["decode_ms"] = round((t3 - t2) * 1000.0, 1)
        h, w = bgr.shape[:2]
        for person in people:
            box = person["box"]
            box[0] = (box[0] - ox) / scale
            box[1] = (box[1] - oy) / scale
            box[2] = (box[2] - ox) / scale
            box[3] = (box[3] - oy) / scale
            person["kpt"][:, 0] = (person["kpt"][:, 0] - ox) / scale
            person["kpt"][:, 1] = (person["kpt"][:, 1] - oy) / scale
            person["kpt"][:, 0] = np.clip(person["kpt"][:, 0], 0, w - 1)
            person["kpt"][:, 1] = np.clip(person["kpt"][:, 1], 0, h - 1)
        return people

    def _palms(self, bgr, min_score: float = 0.45):
        h, w = bgr.shape[:2]
        canvas, scale, ox, oy = _letterbox(bgr, PALM_SIZE, 0)
        rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
        box_delta, score_logit = self.palm.run(rgb)
        score = _sigmoid(score_logit[0, :, 0].astype(np.float64))
        delta = box_delta[0]
        cxy = delta[:, :2] / PALM_SIZE
        wh = delta[:, 2:4] / PALM_SIZE
        scale_px = float(max(h, w))
        xy1 = (cxy - wh / 2.0 + self.anchors) * scale_px
        xy2 = (cxy + wh / 2.0 + self.anchors) * scale_px
        boxes = np.concatenate([xy1, xy2], axis=1)
        boxes -= [ox / scale, oy / scale, ox / scale, oy / scale]
        keep = np.where(score >= float(min_score))[0]
        if keep.size == 0:
            return []
        boxes = boxes[keep]
        score = score[keep]
        marks = delta[keep, 4:].reshape(-1, 7, 2) / PALM_SIZE
        marks = (marks + self.anchors[keep][:, None, :]) * scale_px
        marks -= [ox / scale, oy / scale]
        chosen = _nms(boxes, score, 0.3)
        palms = []
        for i in chosen[:4]:
            palm = np.zeros(19, np.float32)
            palm[0:4] = boxes[i]
            palm[4:18] = marks[i].reshape(-1)
            palm[18] = score[i]
            palms.append(palm)
        return palms

    def _hand(self, bgr, palm):
        crop, meta = _crop_hand(bgr, palm)
        if crop is None:
            return None
        rgb = cv2.cvtColor(cv2.resize(crop, (HAND_SIZE, HAND_SIZE)), cv2.COLOR_BGR2RGB)
        landmarks, conf, handed, _world = self.hand.run(rgb)
        score = float(conf.reshape(-1)[0])
        if score < 0.42:
            return None
        pts = landmarks.reshape(21, 3).copy()
        pts = _undo_hand(pts, meta)
        tips = []
        for idx, name in TIPS:
            tips.append(
                {
                    "name": name,
                    "x": round(float(pts[idx, 0]), 1),
                    "y": round(float(pts[idx, 1]), 1),
                }
            )
        return {
            "score": round(score, 3),
            "handed": "right" if float(handed.reshape(-1)[0]) >= 0.5 else "left",
            "wrist": [round(float(pts[0, 0]), 1), round(float(pts[0, 1]), 1)],
            "landmarks": [[round(float(x), 1), round(float(y), 1)] for x, y, _z in pts],
            "tips": tips,
        }

    def _hand_from_palm(self, bgr, palm):
        box = palm[0:4].reshape(2, 2)
        center = box.mean(axis=0)
        half = max(72.0, 0.95 * float(max(box[1, 0] - box[0, 0], box[1, 1] - box[0, 1], 48.0)))
        crop, x0, y0 = self._square_crop(bgr, float(center[0]), float(center[1]), half)
        if crop is None:
            return None
        best = None
        last = int(self.last_rot.get("extra", 2))
        for rot in self._rot_order(last):
            turned = np.ascontiguousarray(np.rot90(crop, rot))
            rgb = cv2.cvtColor(cv2.resize(turned, (HAND_SIZE, HAND_SIZE)), cv2.COLOR_BGR2RGB)
            landmarks, conf, handed, _world = self.hand.run(rgb)
            self.stats["hand_runs"] = int(self.stats.get("hand_runs") or 0) + 1
            score = float(conf.reshape(-1)[0])
            if score < 0.38:
                continue
            mapped = self._map_hand(landmarks.reshape(21, 3).copy(), rot, crop.shape[0], crop.shape[1], x0, y0)
            if best is None or score > best[0]:
                best = (score, mapped, rot, handed)
            if score >= 0.55:
                break
        if best is None:
            return None
        score, mapped, rot, handed = best
        side = "right" if float(handed.reshape(-1)[0]) >= 0.5 else "left"
        return self._pack_hand(side, score, mapped, rot)


def _crop_hand(bgr, palm):
    h, w = bgr.shape[:2]
    box = palm[0:4].reshape(2, 2).astype(np.float32)
    wh = box[1] - box[0]
    box = box + np.array([0.0, 0.0], np.float32) * wh
    center = box.mean(axis=0)
    half = wh * 4.0 / 2.0
    box = np.stack([center - half, center + half]).astype(np.int32)
    box[:, 0] = np.clip(box[:, 0], 0, w)
    box[:, 1] = np.clip(box[:, 1], 0, h)
    image = bgr[box[0, 1] : box[1, 1], box[0, 0] : box[1, 0]]
    if image.size == 0:
        return None, None
    side = int(np.linalg.norm(image.shape[:2]))
    pad_h = side - image.shape[0]
    pad_w = side - image.shape[1]
    top, left = pad_h // 2, pad_w // 2
    image = cv2.copyMakeBorder(image, top, pad_h - top, left, pad_w - left, cv2.BORDER_CONSTANT)
    bias = box[0] - [left, top]
    marks = palm[4:18].reshape(7, 2) - bias
    p1 = marks[0]
    p2 = marks[2]
    radians = np.pi / 2 - np.arctan2(-(p2[1] - p1[1]), p2[0] - p1[0])
    radians = radians - 2 * np.pi * np.floor((radians + np.pi) / (2 * np.pi))
    angle = float(np.rad2deg(radians))
    local_box = box.astype(np.float32) - bias
    rot_center = local_box.mean(axis=0)
    matrix = cv2.getRotationMatrix2D(tuple(rot_center), angle, 1.0)
    rotated = cv2.warpAffine(image, matrix, (image.shape[1], image.shape[0]))
    ones = np.c_[marks, np.ones(marks.shape[0])]
    rotated_marks = np.stack([ones @ matrix[0], ones @ matrix[1]], axis=1)
    rbox = np.stack([rotated_marks.min(axis=0), rotated_marks.max(axis=0)])
    rwh = rbox[1] - rbox[0]
    rbox = rbox + np.array([0.0, -0.4], np.float32) * rwh
    rcenter = rbox.mean(axis=0)
    rhalf = (rbox[1] - rbox[0]) * 3.0 / 2.0
    rbox = np.stack([rcenter - rhalf, rcenter + rhalf]).astype(np.int32)
    rbox[:, 0] = np.clip(rbox[:, 0], 0, rotated.shape[1])
    rbox[:, 1] = np.clip(rbox[:, 1], 0, rotated.shape[0])
    crop = rotated[rbox[0, 1] : rbox[1, 1], rbox[0, 0] : rbox[1, 0]]
    if crop.size == 0:
        return None, None
    side = max(crop.shape[:2])
    pad_h = side - crop.shape[0]
    pad_w = side - crop.shape[1]
    top, left = pad_h // 2, pad_w // 2
    crop = cv2.copyMakeBorder(crop, top, pad_h - top, left, pad_w - left, cv2.BORDER_CONSTANT)
    meta = {
        "angle": angle,
        "matrix": matrix,
        "bias": bias,
        "rbox": rbox,
        "pad": np.array([left, top], np.float32),
        "side": float(side),
    }
    return crop, meta


def _undo_hand(pts, meta):
    rbox = meta["rbox"].astype(np.float32)
    wh = rbox[1] - rbox[0]
    scale = float(max(wh) / HAND_SIZE) if max(wh) > 1 else meta["side"] / HAND_SIZE
    pts[:, :2] = (pts[:, :2] - HAND_SIZE / 2.0) * scale
    rot = cv2.getRotationMatrix2D((0, 0), meta["angle"], 1.0)
    xy = pts[:, :2] @ rot[:, :2].T
    matrix = meta["matrix"]
    rotation = np.array([[matrix[0, 0], matrix[1, 0]], [matrix[0, 1], matrix[1, 1]]])
    translation = np.array([matrix[0, 2], matrix[1, 2]])
    inv_t = np.array([-rotation[0] @ translation, -rotation[1] @ translation])
    inverse = np.c_[rotation, inv_t]
    center = np.append(rbox.mean(axis=0), 1.0)
    original = np.array([center @ inverse[0], center @ inverse[1]])
    pts[:, 0] = xy[:, 0] + original[0] + meta["bias"][0]
    pts[:, 1] = xy[:, 1] + original[1] + meta["bias"][1]
    return pts


def draw_pose(bgr, pose: dict):
    out = bgr.copy()
    glow = out.copy()
    finger_colors = (
        (74, 107, 255),
        (102, 209, 255),
        (166, 230, 46),
        (240, 201, 76),
        (255, 140, 208),
    )
    finger_bones = (
        ((0, 1), (1, 2), (2, 3), (3, 4)),
        ((0, 5), (5, 6), (6, 7), (7, 8)),
        ((0, 9), (9, 10), (10, 11), (11, 12)),
        ((0, 13), (13, 14), (14, 15), (15, 16)),
        ((0, 17), (17, 18), (18, 19), (19, 20)),
    )
    for arm in pose.get("arms") or []:
        elbow = (int(arm["elbow"][0]), int(arm["elbow"][1]))
        wrist = (int(arm["wrist"][0]), int(arm["wrist"][1]))
        cv2.line(glow, elbow, wrist, (255, 240, 60), 10, cv2.LINE_AA)
        cv2.line(out, elbow, wrist, (255, 240, 60), 4, cv2.LINE_AA)
        cv2.circle(out, elbow, 8, (255, 240, 60), -1, cv2.LINE_AA)
        cv2.circle(out, elbow, 4, (255, 255, 255), -1, cv2.LINE_AA)
        cv2.circle(out, wrist, 7, (138, 224, 255), -1, cv2.LINE_AA)
        cv2.circle(out, wrist, 3, (255, 255, 255), -1, cv2.LINE_AA)
    for hand in pose.get("hands") or []:
        pts = [(int(x), int(y)) for x, y in hand["landmarks"]]
        if len(pts) >= 21:
            palm = np.array([pts[0], pts[5], pts[9], pts[13], pts[17]], np.int32)
            cv2.fillConvexPoly(glow, palm, (255, 220, 90))
        for bones, color in zip(finger_bones, finger_colors):
            for a, b in bones:
                cv2.line(glow, pts[a], pts[b], color, 8, cv2.LINE_AA)
                cv2.line(out, pts[a], pts[b], color, 3, cv2.LINE_AA)
        for a, b in ((5, 9), (9, 13), (13, 17)):
            cv2.line(out, pts[a], pts[b], (255, 231, 155), 2, cv2.LINE_AA)
        for i, tip in enumerate(hand["tips"]):
            p = (int(tip["x"]), int(tip["y"]))
            color = finger_colors[i] if i < len(finger_colors) else (255, 255, 255)
            cv2.circle(glow, p, 10, color, -1, cv2.LINE_AA)
            cv2.circle(out, p, 6, color, -1, cv2.LINE_AA)
            cv2.circle(out, p, 3, (255, 255, 255), -1, cv2.LINE_AA)
    return cv2.addWeighted(glow, 0.28, out, 0.72, 0)


def turn_pose(pose: dict, width: int, height: int, rot: int) -> dict:
    """Map landmarks from the turned picture back to the raw camera picture."""
    if rot not in (90, 180, 270):
        return pose

    def xy(x, y):
        if rot == 180:
            return width - 1 - x, height - 1 - y
        if rot == 90:
            return y, width - 1 - x
        return height - 1 - y, x

    out = {"arms": [], "hands": [], "people": pose.get("people") or 0, "mode": pose.get("mode") or "top"}
    for arm in pose.get("arms") or []:
        ex, ey = xy(float(arm["elbow"][0]), float(arm["elbow"][1]))
        wx, wy = xy(float(arm["wrist"][0]), float(arm["wrist"][1]))
        out["arms"].append(
            {
                "side": arm["side"],
                "elbow": [round(ex, 1), round(ey, 1), arm["elbow"][2]],
                "wrist": [round(wx, 1), round(wy, 1), arm["wrist"][2]],
            }
        )
    for hand in pose.get("hands") or []:
        marks = []
        for x, y in hand["landmarks"]:
            mx, my = xy(float(x), float(y))
            marks.append([round(mx, 1), round(my, 1)])
        tips = []
        for tip in hand["tips"]:
            tx, ty = xy(float(tip["x"]), float(tip["y"]))
            item = {"name": tip["name"], "x": round(tx, 1), "y": round(ty, 1)}
            if tip.get("mm") is not None:
                item["mm"] = tip["mm"]
            tips.append(item)
        wx, wy = xy(float(hand["wrist"][0]), float(hand["wrist"][1]))
        out["hands"].append(
            {
                "score": hand["score"],
                "handed": hand["handed"],
                "wrist": [round(wx, 1), round(wy, 1)],
                "landmarks": marks,
                "tips": tips,
            }
        )
    return out


def add_tip_mm(pose: dict, mm_map, raw_w: int, raw_h: int, fine_map=None, wall_z=None, far_ref=None) -> dict:
    if mm_map is None or getattr(mm_map, "size", 0) < 20:
        return pose
    mh, mw = mm_map.shape[:2]
    fine = fine_map if isinstance(fine_map, np.ndarray) and fine_map.shape[:2] == mm_map.shape[:2] else None
    for hand in pose.get("hands") or []:
        for tip in hand["tips"]:
            x = int(round(float(tip["x"]) * (mw - 1) / max(1, raw_w - 1)))
            y = int(round(float(tip["y"]) * (mh - 1) / max(1, raw_h - 1)))
            x = min(mw - 1, max(0, x))
            y = min(mh - 1, max(0, y))
            patch = mm_map[max(0, y - 6) : y + 7, max(0, x - 6) : x + 7]
            # A fingertip is thin. The nearer surface in the patch is the finger, not the wall behind it.
            value = float(np.percentile(patch, 20))
            # An upward ray can clip the ceiling plane even when the finger is in front of the camera.
            if (
                float(mm_map[y, x]) >= 4400.0
                and fine is not None
                and wall_z is not None
                and far_ref is not None
                and float(far_ref) > 1e-3
            ):
                ratio = float(np.clip(float(fine[y, x]) / float(far_ref), 0.08, 1.0))
                if ratio <= 0.92:
                    value = float(wall_z) * ratio
            tip["mm"] = int(round(value))
    return pose
