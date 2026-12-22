#!/usr/bin/env python3
"""Live ChArUco cobot calibration for the CameVision calibration tab.

The page stays on the camera. This host process detects the ChArUco board
in both eyes, talks to the Hitbot, and walks a fixed pose set: translate
the flange so the sheet moves across both images, then tilt. The camera
keeps facing the sheet — it does not orbit around it. Manual calibration
on the same tab is unchanged.

Intrinsics use the fisheye model, because the lens is wide and the
corner distortion is large. Stereo extrinsics are solved from the same
paired views. A result is written only after that solve finishes.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import shutil
import subprocess
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

from ego_hitbot import Hitbot, HitbotError, link_error_text

HERE = Path(__file__).resolve().parent
STATE_PATH = HERE / "cobot_cal_state.json"
RESULT_PATH = HERE / "charuco_calib.json"
LOCK_PATH = HERE / "cobot_method_lock.json"
PAGE = "http://127.0.0.1:8081"
PORT = 8082
# /userdata is eMMC ext4 and survives reboot. Keep a live copy, a remembered
# copy, and a previous-good backup so a page deploy cannot wipe the solve.
SOM_PRIMARY = "/userdata/charuco_calib.json"
SOM_KEEP = "/userdata/camevision/charuco_calib.json"
SOM_BAK = "/userdata/camevision/charuco_calib.bak.json"
SOM_STATE = "/userdata/camevision/cobot_cal_state.json"
SOM_LOCK = "/userdata/camevision/cobot_method_lock.json"

CHART_DISTANCE_MM = 500.0
BOARD = {
    "squares_x": 15,
    "squares_y": 11,
    "square_mm": 50.0,
    "marker_mm": 37.5,
    "dictionary": "DICT_4X4_100",
    "sheet_mm": [750.0, 550.0],
    "distance_mm": CHART_DISTANCE_MM,
}
GRID = 5
MIN_CORNERS = 8
MIN_SAMPLES = 16
SPEED = 28.0
SPEED_APPROACH = 35.0
MOVE_ACC = 100.0
LEVEL_TOL_DEG = 3.0
EYE_DISTANCE_MM = 73.0
# Reach box in the camera frame around the taught board-center pose.
# +Z is toward the sheet. Image-plane slides stay inside what this arm can
# reach while facing the sheet. Corner cells are reached on the closer pass.
MAX_XY_MM = 220.0
MAX_Z_MM = 210.0
MAX_TILT_DEG = 20.0
CLOSER_DEPTH_MM = 320.0
DEPTH_MIN_MM = 450.0
DEPTH_MAX_MM = 550.0
CORNER_CELLS = (0, 4, 20, 24)
# Keep the taught elbow-up / head-on-top arm solution. Flipping J2/J3
# puts the camera under the arm and kills corner reach.
CONFIG_JOINT_TOL_DEG = 55.0
# Preferred FR3 calibration posture (elbow open, joints away from soft stops).
# J1 is replaced from the flange facing direction when suggesting.
IDEAL_SEED_JOINTS = [-45.0, -70.0, 80.0, -40.0, 90.0, 0.0]
SUGGEST_MAX_STEP_MM = 120.0
APPROX_FX_PX = 597.0
APPROX_FX_AR0235_PX = 639.0

lock = threading.Lock()
state = {
    "connected": False,
    "running": False,
    "host": "192.168.58.2",
    "port": 20003,
    "controller": None,
    "firmware": None,
    "sdk": None,
    "msg": "Enter the robot IP, then connect. Save the rest point and the board center before a run.",
    "joints": None,
    "flange": None,
    "fault": None,
    "rest": None,
    "center": None,
    "board": BOARD,
    "left": None,
    "right": None,
    "cover_l": [],
    "cover_r": [],
    "samples": 0,
    "result": None,
    "store": None,
    "target": None,
    "detect_msg": "",
    "roll_deg": None,
    "level": None,
    "level_j6": None,
    "released": False,
    "suggested": None,
    "phase": "idle",
    "progress": {
        "capture": "pending",
        "intrinsic": "pending",
        "extrinsic": "pending",
        "views": 0,
        "rms_left": None,
        "rms_right": None,
        "rms_stereo": None,
        "baseline_mm": None,
    },
}
robot: Hitbot | None = None
stop_flag = threading.Event()
worker: threading.Thread | None = None
refresh_lock = threading.Lock()
last_robot_refresh = 0.0
last_detect_refresh = 0.0
last_level_refresh = 0.0
ROBOT_REFRESH_S = 0.8
DETECT_REFRESH_S = 0.7
LEVEL_REFRESH_S = 0.8
STORE_REFRESH_S = 8.0
last_store_refresh = 0.0


def load_state() -> None:
    if not STATE_PATH.is_file():
        pulled = som_read(SOM_STATE)
        if pulled:
            try:
                STATE_PATH.write_bytes(pulled)
            except OSError:
                pass
    if not STATE_PATH.is_file():
        return
    try:
        saved = json.loads(STATE_PATH.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return
    for key in ("rest", "center", "board", "host"):
        if key in saved and saved[key]:
            state[key] = saved[key]
    if isinstance(state.get("board"), dict):
        board = dict(BOARD)
        board.update(state["board"])
        board["distance_mm"] = CHART_DISTANCE_MM
        board["sheet_mm"] = [750.0, 550.0]
        state["board"] = board


def save_points() -> None:
    payload = {
        "rest": state["rest"],
        "center": state["center"],
        "board": state["board"],
        "host": state["host"],
    }
    STATE_PATH.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    try:
        push_bytes_to_som(STATE_PATH.read_bytes(), SOM_STATE)
        write_method_lock()
    except Exception:
        pass


def adb_exe() -> str:
    env = os.environ.get("ADB") or os.environ.get("CAMEVISION_ADB")
    if env and Path(env).is_file():
        return env
    found = shutil.which("adb")
    if found:
        return found
    here = Path(__file__).resolve().parent
    for cand in (
        here / "adb.exe",
        here.parent / "host" / "adb.exe",
        here.parent.parent / "host" / "adb.exe",
        here.parents[2] / "host" / "adb.exe",
        here.parents[3] / "host" / "adb.exe",
        here.parents[4] / "host" / "adb.exe",
        here.parents[5] / "host" / "adb.exe",
    ):
        if cand.is_file():
            return str(cand)
    return "adb"


def adb_serial() -> str:
    env = (os.environ.get("CAMEVISION_SERIAL") or "").strip()
    if env:
        return env
    proc = subprocess.run(
        [adb_exe(), "devices"],
        capture_output=True,
        text=True,
        timeout=10,
    )
    serials = []
    for line in (proc.stdout or "").splitlines():
        parts = line.split()
        if len(parts) >= 2 and parts[1] == "device":
            serials.append(parts[0])
    if len(serials) == 1:
        return serials[0]
    if not serials:
        raise RuntimeError("no camera on ADB")
    raise RuntimeError("more than one camera on ADB; set CAMEVISION_SERIAL")


def adb_run(args: list[str], timeout: int = 20) -> subprocess.CompletedProcess:
    return subprocess.run(
        [adb_exe(), "-s", adb_serial(), *args],
        capture_output=True,
        timeout=timeout,
    )


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def valid_result(data) -> bool:
    return (
        isinstance(data, dict)
        and isinstance(data.get("K_left"), list)
        and data.get("rms_stereo") is not None
        and data.get("baseline_mm") is not None
    )


def atomic_write(path: Path, data: bytes) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_bytes(data)
    tmp.replace(path)


def push_bytes_to_som(data: bytes, dest: str) -> None:
    tmp_local = HERE / (".som_push_" + Path(dest).name)
    tmp_remote = dest + ".tmp"
    tmp_local.write_bytes(data)
    try:
        parent = str(Path(dest).as_posix().rsplit("/", 1)[0])
        mk = adb_run(["shell", "mkdir -p %s" % parent])
        if mk.returncode != 0:
            raise RuntimeError((mk.stderr or mk.stdout or b"mkdir failed").decode("utf-8", "replace"))
        pushed = adb_run(["push", str(tmp_local), tmp_remote])
        if pushed.returncode != 0:
            raise RuntimeError((pushed.stderr or pushed.stdout or b"adb push failed").decode("utf-8", "replace"))
        moved = adb_run(
            [
                "shell",
                "mv -f %s %s && sync" % (tmp_remote, dest),
            ]
        )
        if moved.returncode != 0:
            raise RuntimeError((moved.stderr or moved.stdout or b"som mv failed").decode("utf-8", "replace"))
    finally:
        try:
            tmp_local.unlink()
        except OSError:
            pass


def som_read(path: str) -> bytes | None:
    tmp = HERE / (".som_read_" + Path(path).name)
    pulled = adb_run(["pull", path, str(tmp)])
    if pulled.returncode != 0 or not tmp.is_file():
        try:
            tmp.unlink()
        except OSError:
            pass
        return None
    try:
        return tmp.read_bytes()
    finally:
        try:
            tmp.unlink()
        except OSError:
            pass


def read_json_bytes(data: bytes | None):
    if not data:
        return None
    try:
        parsed = json.loads(data.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError):
        return None
    return parsed if valid_result(parsed) else None


def store_status(result: dict | None, data: bytes | None, extra: dict | None = None) -> dict:
    digest = sha256_bytes(data) if data else None
    primary = som_read(SOM_PRIMARY)
    keep = som_read(SOM_KEEP)
    on_som = bool(data and primary == data and keep == data)
    status = {
        "host_path": str(RESULT_PATH),
        "som_path": SOM_KEEP,
        "som_primary": SOM_PRIMARY,
        "som_backup": SOM_BAK,
        "on_som": on_som,
        "verified": on_som,
        "sha256": digest,
        "bytes": len(data) if data else 0,
        "partition": "/userdata",
        "checked_at": time.time(),
        "rms_left": None if not result else result.get("rms_left"),
        "rms_right": None if not result else result.get("rms_right"),
        "rms_stereo": None if not result else result.get("rms_stereo"),
        "baseline_mm": None if not result else result.get("baseline_mm"),
        "samples": None if not result else result.get("samples"),
    }
    if extra:
        status.update(extra)
    return status


def write_method_lock(result_sha: str | None = None) -> None:
    lock_doc = {
        "locked": True,
        "method": "charuco fisheye · face sheet · camera-frame slides · closer corner pass · Rx/Ry tilts · no orbit",
        "board": state.get("board") or BOARD,
        "distance_mm": CHART_DISTANCE_MM,
        "eye_distance_mm": EYE_DISTANCE_MM,
        "speed": SPEED,
        "speed_approach": SPEED_APPROACH,
        "move_acc": MOVE_ACC,
        "min_samples": MIN_SAMPLES,
        "early_exit_views": 0,
        "closer_depth_mm": CLOSER_DEPTH_MM,
        "corner_cells": list(CORNER_CELLS),
        "rest": state.get("rest"),
        "center": state.get("center"),
        "result_sha256": result_sha,
    }
    raw = json.dumps(lock_doc, indent=2).encode("utf-8")
    atomic_write(LOCK_PATH, raw)
    try:
        push_bytes_to_som(raw, SOM_LOCK)
    except Exception:
        pass


def persist_result(result: dict) -> dict:
    enriched = dict(result)
    enriched["reprojection_px"] = {
        "left": float(result["rms_left"]),
        "right": float(result["rms_right"]),
        "stereo": float(result["rms_stereo"]),
    }
    raw = json.dumps(enriched, indent=2).encode("utf-8")
    atomic_write(RESULT_PATH, raw)
    last_err = None
    for _ in range(3):
        try:
            previous = som_read(SOM_KEEP) or som_read(SOM_PRIMARY)
            if previous and previous != raw:
                push_bytes_to_som(previous, SOM_BAK)
            push_bytes_to_som(raw, SOM_PRIMARY)
            push_bytes_to_som(raw, SOM_KEEP)
            write_method_lock(sha256_bytes(raw))
            status = store_status(enriched, raw)
            if status["on_som"]:
                with lock:
                    state["store"] = status
                return status
            last_err = "SoM readback did not match the written calibration"
        except Exception as exc:
            last_err = str(exc)
        time.sleep(0.4)
    status = store_status(enriched, raw, {"on_som": False, "verified": False, "error": last_err})
    with lock:
        state["store"] = status
    raise RuntimeError("calibration stayed on this PC, but SoM write failed: %s" % last_err)


def restore_saved_result() -> None:
    """Reload the last good solve from host or SoM. Never invent a file."""
    candidates: list[tuple[str, bytes]] = []
    if RESULT_PATH.is_file():
        candidates.append(("host", RESULT_PATH.read_bytes()))
    for label, path in (("som", SOM_KEEP), ("som-primary", SOM_PRIMARY), ("som-bak", SOM_BAK)):
        data = som_read(path)
        if data:
            candidates.append((label, data))
    chosen = None
    chosen_raw = None
    for _label, raw in candidates:
        parsed = read_json_bytes(raw)
        if parsed is None:
            continue
        chosen = parsed
        chosen_raw = raw
        break
    if chosen is None or chosen_raw is None:
        with lock:
            state["store"] = store_status(None, None, {"on_som": False, "verified": False})
        return
    if not RESULT_PATH.is_file() or RESULT_PATH.read_bytes() != chosen_raw:
        atomic_write(RESULT_PATH, chosen_raw)
    try:
        persist_result(chosen)
    except Exception:
        status = store_status(chosen, chosen_raw)
        with lock:
            state["result"] = chosen
            state["store"] = status
            state["progress"] = {
                **(state.get("progress") or {}),
                "capture": "done",
                "intrinsic": "done",
                "extrinsic": "done",
                "views": chosen.get("samples") or 0,
                "rms_left": chosen.get("rms_left"),
                "rms_right": chosen.get("rms_right"),
                "rms_stereo": chosen.get("rms_stereo"),
                "baseline_mm": chosen.get("baseline_mm"),
            }
        return
    with lock:
        state["result"] = json.loads(RESULT_PATH.read_text(encoding="utf-8"))
        state["progress"] = {
            **(state.get("progress") or {}),
            "capture": "done",
            "intrinsic": "done",
            "extrinsic": "done",
            "views": chosen.get("samples") or 0,
            "rms_left": chosen.get("rms_left"),
            "rms_right": chosen.get("rms_right"),
            "rms_stereo": chosen.get("rms_stereo"),
            "baseline_mm": chosen.get("baseline_mm"),
        }
        if state.get("phase") in (None, "idle"):
            state["phase"] = "done"
            store = state.get("store") or {}
            if store.get("on_som"):
                state["msg"] = (
                    "Calibration complete. Left RMS %.3f px · right RMS %.3f px · stereo RMS %.3f px · baseline %.2f mm. Saved on SoM %s."
                    % (
                        chosen["rms_left"],
                        chosen["rms_right"],
                        chosen["rms_stereo"],
                        chosen["baseline_mm"],
                        SOM_KEEP,
                    )
                )


def refresh_store() -> None:
    global last_store_refresh
    now = time.time()
    if now - last_store_refresh < STORE_REFRESH_S:
        return
    last_store_refresh = now
    raw = RESULT_PATH.read_bytes() if RESULT_PATH.is_file() else None
    parsed = read_json_bytes(raw) if raw else None
    status = store_status(parsed, raw)
    with lock:
        state["store"] = status
        if parsed and state.get("result") is None:
            state["result"] = parsed


def snapshot() -> dict:
    with lock:
        return json.loads(json.dumps(state))


def set_msg(text: str) -> None:
    with lock:
        state["msg"] = text


def soft_limit_note(bot: Hitbot, joints: list[float]) -> str:
    try:
        limits = bot.limits
    except Exception:
        return ""
    for i, value in enumerate(joints):
        lo, hi = limits[i]
        if value < lo or value > hi:
            return (
                " Joint %d is at %.2f deg, past the controller soft limit [%.1f, %.1f]."
                " Prefer a pose inside that range so MoveJ can return here."
                % (i + 1, value, lo, hi)
            )
    return ""


def cramped_pose_note(joints: list[float]) -> str:
    """Board center must leave stroke for image-plane slides. Folded / near-limit teaches fail."""
    problems = []
    j1, j2, j3 = float(joints[0]), float(joints[1]), float(joints[2])
    if abs(j1) >= 140.0:
        problems.append("joint 1 at %.1f deg is near ±175 (unfold / turn the base toward the sheet)" % j1)
    if j2 <= -140.0 or j2 >= 60.0:
        problems.append("joint 2 at %.1f deg looks folded — open the shoulder so the elbow has room" % j2)
    if abs(j3) >= 130.0:
        problems.append("joint 3 at %.1f deg is near its stop — open the elbow" % j3)
    if not problems:
        return ""
    return (
        " Arm pose looks cramped: "
        + "; ".join(problems)
        + ". Press Suggest ideal pose (sheet must be visible), or Release and re-teach with the arm more open."
    )


def euler_zyx_to_R(rx_deg: float, ry_deg: float, rz_deg: float) -> np.ndarray:
    ax, ay, az = (math.radians(rx_deg), math.radians(ry_deg), math.radians(rz_deg))
    cx, sx = math.cos(ax), math.sin(ax)
    cy, sy = math.cos(ay), math.sin(ay)
    cz, sz = math.cos(az), math.sin(az)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]], dtype=np.float64)
    ry = np.array([[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]], dtype=np.float64)
    rz = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return rz @ ry @ rx


def joint_comfort(joints: list[float], limits: list[tuple[float, float]]) -> float:
    score = 0.0
    for value, (lo, hi) in zip(joints, limits):
        mid = 0.5 * (lo + hi)
        half = max(1.0, 0.5 * (hi - lo))
        score += 1.0 - min(1.0, abs(float(value) - mid) / half)
        edge = min(float(value) - lo, hi - float(value))
        if edge < 25.0:
            score -= (25.0 - edge) / 25.0
    return score


def approx_fx_px() -> float:
    """Starting focal length. AR0235 is 2.80 µm, so 1.79 mm is about 639 px."""
    try:
        raw = urllib.request.urlopen(PAGE + "/stat", timeout=2).read()
        sensor = json.loads(raw.decode("utf-8")).get("sensor")
    except Exception:
        sensor = None
    if sensor == "AR0235":
        return APPROX_FX_AR0235_PX
    return APPROX_FX_PX


def _lens_model(eye_key: str, w: float, h: float) -> tuple[np.ndarray, np.ndarray | None]:
    """Saved fisheye lens if this board already has one, otherwise the start pinhole."""
    result = state.get("result") if isinstance(state.get("result"), dict) else None
    if result and result.get("model") == "fisheye":
        key_k = "K_left" if eye_key == "left" else "K_right"
        key_d = "D_left" if eye_key == "left" else "D_right"
        if key_k in result and key_d in result:
            k = np.asarray(result[key_k], dtype=np.float64).reshape(3, 3)
            d = np.asarray(result[key_d], dtype=np.float64).reshape(4, 1)
            return k, d
    fx = approx_fx_px()
    k = np.array(
        [[fx, 0.0, w * 0.5], [0.0, fx, h * 0.5], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    return k, None


def estimate_board_cam(eye: dict, eye_key: str = "left") -> tuple[np.ndarray, float] | None:
    """Board-center point in the camera frame (mm) and its range.

    The ChArUco origin is a corner, so the origin range is not the chart distance.
    """
    obj = np.asarray(eye["obj"], dtype=np.float64).reshape(-1, 3)
    img = np.asarray(eye["img"], dtype=np.float64).reshape(-1, 2)
    if obj.shape[0] < 6:
        return None
    w = float(eye["w"])
    h = float(eye["h"])
    k, d = _lens_model(eye_key, w, h)
    if d is None:
        ok, rvec, tvec = cv2.solvePnP(obj, img, k, None, flags=cv2.SOLVEPNP_ITERATIVE)
    else:
        und = cv2.fisheye.undistortPoints(img.reshape(-1, 1, 2), k, d)
        ok, rvec, tvec = cv2.solvePnP(obj, und, np.eye(3), None, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        return None
    rot, _ = cv2.Rodrigues(rvec)
    t = np.asarray(tvec, dtype=np.float64).reshape(3)
    center = obj.mean(axis=0)
    point = rot @ center + t
    dist = float(np.linalg.norm(point))
    return point, dist


def measure_chart_depth() -> dict:
    """Range from each lens to the board center, in millimetres."""
    left, right = detect_pair()
    with lock:
        state["left"] = public_eye(left)
        state["right"] = public_eye(right)
    out = {"left_mm": None, "right_mm": None, "left_n": 0, "right_n": 0}
    if left:
        out["left_n"] = int(left["n"])
        est = estimate_board_cam(left, "left")
        if est:
            out["left_mm"] = float(est[1])
            out["left_depth_mm"] = float(est[0][2])
    if right:
        out["right_n"] = int(right["n"])
        est = estimate_board_cam(right, "right")
        if est:
            out["right_mm"] = float(est[1])
            out["right_depth_mm"] = float(est[0][2])
    ranges = [v for v in (out["left_mm"], out["right_mm"]) if v is not None]
    out["range_mm"] = float(sum(ranges) / len(ranges)) if ranges else None
    return out


def ideal_seed_for_flange(flange: list[float]) -> list[float]:
    seed = list(IDEAL_SEED_JOINTS)
    # Point the base roughly toward the flange XY (sheet side of the cell).
    seed[0] = float(np.clip(math.degrees(math.atan2(flange[1], flange[0])), -120.0, 120.0))
    return seed


def best_ik(
    robot: Hitbot,
    desc: list[float],
    seeds: list[list[float]],
) -> tuple[list[float] | None, float]:
    best_joints = None
    best_score = -1e9
    for seed in seeds:
        code, joints = robot.inverse_code(desc, seed)
        if joints is None:
            continue
        score = joint_comfort(joints, robot.limits)
        if score > best_score:
            best_score = score
            best_joints = joints
    return best_joints, best_score


def compute_ideal_center(robot: Hitbot) -> dict:
    """Ideal board-center: sheet on axis at ~50 cm, arm in a high-comfort IK solution."""
    left, right = detect_pair()
    with lock:
        state["left"] = public_eye(left)
        state["right"] = public_eye(right)
    if not left or left["n"] < MIN_CORNERS:
        raise RuntimeError(
            "Suggest ideal pose needs the ChArUco sheet in the left eye. "
            "Release, point the cameras at the sheet, Hold, then Suggest again."
        )
    est = estimate_board_cam(left)
    if est is None:
        raise RuntimeError("could not estimate board pose from the left eye")
    t_cam, dist = est
    flange = robot.flange()
    joints_now = robot.joints()
    r_base_cam = euler_zyx_to_R(flange[3], flange[4], flange[5])
    # Move the camera so the board lands near [0, 0, 500] mm in camera frame.
    d_cam = t_cam - np.array([0.0, 0.0, CHART_DISTANCE_MM], dtype=np.float64)
    step = float(np.linalg.norm(d_cam))
    if step > SUGGEST_MAX_STEP_MM:
        d_cam = d_cam * (SUGGEST_MAX_STEP_MM / step)
    d_base = r_base_cam @ d_cam
    target = list(flange)
    target[0] = float(flange[0] + d_base[0])
    target[1] = float(flange[1] + d_base[1])
    target[2] = float(flange[2] + d_base[2])
    # Keep taught/current orientation — facing the sheet already.
    seeds = [
        joints_now,
        ideal_seed_for_flange(target),
        list(IDEAL_SEED_JOINTS),
        [ideal_seed_for_flange(target)[0], -60.0, 70.0, -20.0, 90.0, joints_now[5]],
        [ideal_seed_for_flange(target)[0], -90.0, 90.0, -50.0, 85.0, joints_now[5]],
    ]
    suggested, score = best_ik(robot, target, seeds)
    if suggested is None:
        # Fall back: keep XYZ, only re-seed IK for a more open arm at the current flange.
        suggested, score = best_ik(robot, flange, seeds)
        target = list(flange)
        if suggested is None:
            raise RuntimeError(
                "no comfortable IK for an ideal board-center. "
                "Release and drag closer to mid-reach in front of the sheet, then Suggest again."
            )
    ok_reach, total_reach = reach_score(robot, target, suggested)
    info = {
        "joints": [float(v) for v in suggested],
        "flange": [float(v) for v in target],
        "comfort": float(score),
        "distance_now_mm": float(dist),
        "distance_target_mm": float(CHART_DISTANCE_MM),
        "reach_ok": int(ok_reach),
        "reach_total": int(total_reach),
        "left_n": int(left["n"]),
        "right_n": int(right["n"]) if right else 0,
        "board_u": float(left["u"]),
        "board_v": float(left["v"]),
    }
    with lock:
        state["suggested"] = info
    return info


def apply_ideal_center(robot: Hitbot, info: dict | None = None) -> dict:
    if state.get("released"):
        robot.hold()
        with lock:
            state["released"] = False
    info = info or state.get("suggested") or compute_ideal_center(robot)
    robot.prepare()
    robot.move_joints(info["joints"], speed=SPEED)
    time.sleep(0.4)
    # One refine pass now that we are closer.
    refined = compute_ideal_center(robot)
    if joint_comfort(refined["joints"], robot.limits) >= joint_comfort(info["joints"], robot.limits) - 0.2:
        robot.move_joints(refined["joints"], speed=SPEED)
        info = refined
    time.sleep(0.3)
    state["center"] = {"joints": robot.joints(), "flange": robot.flange()}
    save_points()
    note = workspace_note(robot, state["center"]["flange"], state["center"]["joints"])
    set_msg(
        "Ideal board center applied (was ~%.0f mm from sheet, target %.0f mm).%s"
        % (float(info.get("distance_now_mm") or 0.0), CHART_DISTANCE_MM, note)
    )
    refresh_robot(force=True)
    refresh_detect()
    return info


def reach_score(robot: Hitbot, center_pose: list[float], center_joints: list[float]) -> tuple[int, int]:
    """How many sample calibration offsets have a same-config IK solution (no motion)."""
    probes = [
        (0.0, 0.0, 0.0, 0.0, 0.0),
        (-40.0, 0.0, 0.0, 0.0, 0.0),
        (120.0, 0.0, 0.0, 0.0, 0.0),
        (0.0, -100.0, 0.0, 0.0, 0.0),
        (0.0, 80.0, 0.0, 0.0, 0.0),
        (120.0, 80.0, 0.0, 0.0, 0.0),
        (120.0, -100.0, 0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0, 12.0, 0.0),
        (0.0, 0.0, 0.0, 0.0, 12.0),
        (0.0, 0.0, 160.0, 0.0, 0.0),
    ]
    ok = 0
    for dx, dy, dz, drx, dry in probes:
        desc = _pose_at(center_pose, dx, dy, dz, drx, dry)
        code, joints = robot.inverse_code(desc, center_joints)
        if joints is not None and same_arm_config(joints, center_joints):
            ok += 1
    return ok, len(probes)


def workspace_note(robot: Hitbot, center_pose: list[float], center_joints: list[float]) -> str:
    note = cramped_pose_note(center_joints) + soft_limit_note(robot, center_joints)
    try:
        ok, total = reach_score(robot, center_pose, center_joints)
    except Exception:
        return note
    if ok < max(4, total // 2):
        note += (
            " Reach check %d/%d sample slides+tilts — the arm cannot move enough from this board center."
            " Unfold the arm, keep joint 1 away from ±175, camera facing the sheet at 50 cm, Save again."
            % (ok, total)
        )
    elif ok < total:
        note += " Reach check %d/%d sample poses OK." % (ok, total)
    else:
        note += " Reach check %d/%d sample poses OK." % (ok, total)
    return note


def reset_progress() -> None:
    with lock:
        state["phase"] = "idle"
        state["progress"] = {
            "capture": "pending",
            "intrinsic": "pending",
            "extrinsic": "pending",
            "views": 0,
            "rms_left": None,
            "rms_right": None,
            "rms_stereo": None,
            "baseline_mm": None,
        }


def set_phase(phase: str, msg: str | None = None, **progress_fields) -> None:
    with lock:
        state["phase"] = phase
        prog = dict(state.get("progress") or {})
        if phase in ("setup", "capture"):
            prog["capture"] = "active"
            prog["intrinsic"] = "pending"
            prog["extrinsic"] = "pending"
        elif phase == "capture_done":
            prog["capture"] = "done"
            prog["intrinsic"] = "pending"
            prog["extrinsic"] = "pending"
        elif phase in ("intrinsic_left", "intrinsic_right"):
            prog["capture"] = "done"
            prog["intrinsic"] = "active"
            prog["extrinsic"] = "pending"
        elif phase == "intrinsic_done":
            prog["capture"] = "done"
            prog["intrinsic"] = "done"
            prog["extrinsic"] = "pending"
        elif phase == "extrinsic":
            prog["capture"] = "done"
            prog["intrinsic"] = "done"
            prog["extrinsic"] = "active"
        elif phase in ("extrinsic_done", "saving", "done"):
            prog["capture"] = "done"
            prog["intrinsic"] = "done"
            prog["extrinsic"] = "done"
        elif phase == "stopped":
            if prog.get("capture") == "active":
                prog["capture"] = "pending"
        elif phase == "error":
            if prog.get("capture") == "active":
                prog["capture"] = "pending"
            if prog.get("intrinsic") == "active":
                prog["intrinsic"] = "pending"
            if prog.get("extrinsic") == "active":
                prog["extrinsic"] = "pending"
        elif phase == "idle":
            pass
        for key, value in progress_fields.items():
            prog[key] = value
        state["progress"] = prog
        if msg is not None:
            state["msg"] = msg


def board_objects():
    spec = state["board"]
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, spec["dictionary"]))
    board = cv2.aruco.CharucoBoard(
        (int(spec["squares_x"]), int(spec["squares_y"])),
        float(spec["square_mm"]),
        float(spec["marker_mm"]),
        dictionary,
    )
    detector = cv2.aruco.CharucoDetector(board)
    return board, detector


def fetch_gray(path: str):
    last = "empty"
    for _ in range(3):
        raw = urllib.request.urlopen(PAGE + path, timeout=4).read()
        if len(raw) < 100 or raw[:2] != b"\xff\xd8" or raw[-2:] != b"\xff\xd9":
            last = "incomplete JPEG, %d bytes" % len(raw)
            time.sleep(0.05)
            continue
        arr = np.frombuffer(raw, dtype=np.uint8)
        img = cv2.imdecode(arr, cv2.IMREAD_GRAYSCALE)
        if img is not None:
            return img
        last = "JPEG did not decode"
        time.sleep(0.05)
    raise RuntimeError("live image %s: %s" % (path, last))


def detect_eye(gray, detector, board) -> dict | None:
    charuco_corners, charuco_ids, marker_corners, marker_ids = detector.detectBoard(gray)
    if charuco_ids is None or charuco_corners is None or len(charuco_ids) < 4:
        return None
    ids = charuco_ids.reshape(-1)
    pts = charuco_corners.reshape(-1, 2)
    try:
        obj, img = board.matchImagePoints(charuco_corners, charuco_ids)
    except Exception:
        return None
    if obj is None or img is None:
        return None
    obj_pts = np.asarray(obj, dtype=np.float64).reshape(-1, 3)
    img_pts = np.asarray(img, dtype=np.float64).reshape(-1, 2)
    if obj_pts.shape[0] < 4 or img_pts.shape[0] < 4:
        return None
    h, w = gray.shape[:2]
    cells = set()
    for x, y in pts:
        c = min(GRID - 1, max(0, int(x / w * GRID)))
        r = min(GRID - 1, max(0, int(y / h * GRID)))
        cells.add(r * GRID + c)
    return {
        "n": int(len(ids)),
        "ids": [int(v) for v in ids],
        "corners": [[float(x), float(y)] for x, y in pts],
        "u": float(pts[:, 0].mean() / w),
        "v": float(pts[:, 1].mean() / h),
        "cells": sorted(cells),
        "obj": obj_pts.tolist(),
        "img": img_pts.tolist(),
        "w": w,
        "h": h,
    }


def detect_pair() -> tuple[dict | None, dict | None]:
    _board, detector = board_objects()
    board = _board
    left = detect_eye(fetch_gray("/snap0"), detector, board)
    right = detect_eye(fetch_gray("/snap1"), detector, board)
    return left, right


def public_eye(eye: dict | None) -> dict | None:
    if not eye:
        return None
    return {
        "n": eye["n"],
        "corners": eye["corners"],
        "u": eye["u"],
        "v": eye["v"],
        "cells": eye["cells"],
    }


def read_level() -> dict:
    """Camera roll from the two IMUs. Horizontal means the image is level, roll near 0 deg."""
    raw = urllib.request.urlopen(PAGE + "/imu", timeout=3).read()
    data = json.loads(raw.decode("utf-8"))
    rolls = []
    for key in ("imu0", "imu1"):
        imu = data.get(key) or {}
        ax = float(imu.get("ax") or 0.0)
        ay = float(imu.get("ay") or 0.0)
        rolls.append(math.degrees(math.atan2(ax, ay)))
    roll = sum(rolls) / len(rolls)
    # Wrap to -180..180. Horizontal is near 0. Near +/-90 is the vertical mount.
    while roll > 180.0:
        roll -= 360.0
    while roll < -180.0:
        roll += 360.0
    horizontal = abs(roll) <= LEVEL_TOL_DEG
    return {
        "roll_deg": roll,
        "roll0_deg": rolls[0],
        "roll1_deg": rolls[1],
        "horizontal": horizontal,
        "tol_deg": LEVEL_TOL_DEG,
    }


def refresh_level(force: bool = False) -> None:
    global last_level_refresh
    now = time.time()
    if not force and now - last_level_refresh < LEVEL_REFRESH_S:
        return
    try:
        level = read_level()
    except Exception:
        with lock:
            state["level"] = None
            state["roll_deg"] = None
        return
    last_level_refresh = time.time()
    with lock:
        state["level"] = level
        state["roll_deg"] = level["roll_deg"]


def level_camera(robot: Hitbot) -> dict:
    """Turn joint 6 until the IMU says the camera is horizontal."""
    level = read_level()
    if level["horizontal"]:
        with lock:
            state["level_j6"] = robot.joints()[5]
        return level
    joints = robot.joints()
    before = abs(level["roll_deg"])
    # Joint 6 rolls the flange. Try the direction that should reduce the measured roll.
    for sign in (-1.0, 1.0):
        trial = list(joints)
        trial[5] = joints[5] + sign * level["roll_deg"]
        robot.move_joints(trial, speed=SPEED_APPROACH)
        time.sleep(0.1)
        level = read_level()
        if level["horizontal"]:
            with lock:
                state["level_j6"] = robot.joints()[5]
            if state.get("center"):
                center = dict(state["center"])
                center_joints = list(center["joints"])
                center_joints[5] = state["level_j6"]
                fk = robot._call("GetForwardKin", center_joints)
                if isinstance(fk, (list, tuple)) and fk[0] == 0:
                    center["joints"] = center_joints
                    center["flange"] = [float(v) for v in fk[1:7]]
                    state["center"] = center
                    save_points()
            return level
        if abs(level["roll_deg"]) > before + 1.0:
            robot.move_joints(joints, speed=SPEED_APPROACH)
            time.sleep(0.08)
            level = read_level()
            joints = robot.joints()
    raise RuntimeError(
        "joint 6 did not bring the camera horizontal. Roll is %.1f deg." % level["roll_deg"]
    )


def refresh_detect(force: bool = False) -> None:
    global last_detect_refresh
    now = time.time()
    if not force and now - last_detect_refresh < DETECT_REFRESH_S:
        return
    try:
        left, right = detect_pair()
    except Exception as exc:
        with lock:
            state["detect_msg"] = "Live image: %s" % exc
        return
    last_detect_refresh = time.time()
    with lock:
        state["left"] = public_eye(left)
        state["right"] = public_eye(right)
        state["detect_msg"] = ""


def drop_robot(msg: str) -> None:
    global robot
    robot = None
    with lock:
        state["connected"] = False
        state["released"] = False
        state["joints"] = None
        state["flange"] = None
        state["fault"] = None
        state["controller"] = None
        state["firmware"] = None
        state["sdk"] = None
        state["msg"] = msg


def refresh_robot(force: bool = False) -> None:
    global robot, last_robot_refresh
    if robot is None:
        return
    now = time.time()
    if not force and now - last_robot_refresh < ROBOT_REFRESH_S:
        return
    try:
        joints = robot.joints()
        flange = robot.flange()
        fault = robot.fault()
        released = None
        if force or state.get("released"):
            try:
                released = robot.is_released()
            except HitbotError:
                released = state.get("released")
    except HitbotError as exc:
        drop_robot(link_error_text(exc, state.get("host") or "192.168.58.2", state.get("port") or 20003))
        return
    except Exception as exc:
        drop_robot(link_error_text(exc, state.get("host") or "192.168.58.2", state.get("port") or 20003))
        return
    last_robot_refresh = time.time()
    with lock:
        state["connected"] = True
        state["joints"] = joints
        state["flange"] = flange
        state["fault"] = fault
        if released is not None:
            state["released"] = bool(released)


def coverage_ok(cover: set[int]) -> bool:
    corners = {0, GRID - 1, GRID * (GRID - 1), GRID * GRID - 1}
    return corners.issubset(cover) and len(cover) >= 16


def missing_corners(cover_l: set[int], cover_r: set[int]) -> str:
    miss_l = [c for c in CORNER_CELLS if c not in cover_l]
    miss_r = [c for c in CORNER_CELLS if c not in cover_r]
    if not miss_l and not miss_r:
        return ""
    return "left %s, right %s" % (miss_l or "ok", miss_r or "ok")


def next_cell(cover: set[int]) -> int | None:
    order = [0, GRID - 1, GRID * (GRID - 1), GRID * GRID - 1]
    order += [i for i in range(GRID * GRID) if i not in order]
    for cell in order:
        if cell not in cover:
            return cell
    return None


def cell_center(cell: int) -> tuple[float, float]:
    r, c = divmod(cell, GRID)
    return (c + 0.5) / GRID, (r + 0.5) / GRID


def as_obj_pts(arr) -> np.ndarray | None:
    try:
        pts = np.asarray(arr, dtype=np.float64).reshape(-1, 3)
    except Exception:
        return None
    if pts.shape[0] < MIN_CORNERS or not np.isfinite(pts).all():
        return None
    return np.ascontiguousarray(pts.reshape(-1, 1, 3), dtype=np.float64)


def as_img_pts(arr) -> np.ndarray | None:
    try:
        pts = np.asarray(arr, dtype=np.float64).reshape(-1, 2)
    except Exception:
        return None
    if pts.shape[0] < MIN_CORNERS or not np.isfinite(pts).all():
        return None
    return np.ascontiguousarray(pts.reshape(-1, 1, 2), dtype=np.float64)


def same_arm_config(joints: list[float], ref: list[float]) -> bool:
    """True when the solution stays on the taught head-on-top / elbow-up side."""
    return (
        abs(float(joints[0]) - float(ref[0])) <= 45.0
        and abs(float(joints[1]) - float(ref[1])) <= CONFIG_JOINT_TOL_DEG
        and abs(float(joints[2]) - float(ref[2])) <= CONFIG_JOINT_TOL_DEG
        and abs(float(joints[5]) - float(ref[5])) <= 40.0
    )


def solve_fisheye(samples: list[dict]) -> dict:
    if len(samples) < MIN_SAMPLES:
        raise RuntimeError("need at least %d paired views, have %d" % (MIN_SAMPLES, len(samples)))
    w = samples[0]["w"]
    h = samples[0]["h"]
    size = (w, h)

    def one_eye(key: str):
        obj = []
        img = []
        for sample in samples:
            eye = sample[key]
            if eye is None or eye["n"] < MIN_CORNERS:
                continue
            o = as_obj_pts(eye.get("obj"))
            p = as_img_pts(eye.get("img") if eye.get("img") is not None else eye.get("corners"))
            if o is None or p is None:
                continue
            n = min(int(o.shape[0]), int(p.shape[0]))
            if n < MIN_CORNERS:
                continue
            o = np.ascontiguousarray(o[:n], dtype=np.float64)
            p = np.ascontiguousarray(p[:n], dtype=np.float64)
            obj.append(o)
            img.append(p)
        if len(obj) < MIN_SAMPLES:
            raise RuntimeError("%s has only %d usable views" % (key, len(obj)))
        k0 = np.eye(3, dtype=np.float64)
        fx = approx_fx_px()
        k0[0, 0] = fx
        k0[1, 1] = fx
        k0[0, 2] = w * 0.5
        k0[1, 2] = h * 0.5
        d0 = np.zeros((4, 1), dtype=np.float64)
        flags = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW
        last_exc: BaseException | None = None
        # Try full set, then every-other view, with (N,1,3)/(N,1,2) float64 then float32.
        view_sets = [list(range(len(obj)))]
        if len(obj) > MIN_SAMPLES + 2:
            view_sets.append(list(range(0, len(obj), 2)))
            view_sets.append(list(range(1, len(obj), 2)))
        for idxs in view_sets:
            if len(idxs) < MIN_SAMPLES:
                continue
            for dtype in (np.float64, np.float32):
                o_list = [np.ascontiguousarray(obj[i].reshape(-1, 1, 3), dtype=dtype) for i in idxs]
                p_list = [np.ascontiguousarray(img[i].reshape(-1, 1, 2), dtype=dtype) for i in idxs]
                # Equalize point counts per view (OpenCV reshape faults if mismatched internally).
                for i in range(len(o_list)):
                    n = min(o_list[i].shape[0], p_list[i].shape[0])
                    o_list[i] = o_list[i][:n]
                    p_list[i] = p_list[i][:n]
                try:
                    rms, k, d, _rvecs, _tvecs = cv2.fisheye.calibrate(
                        o_list, p_list, size, k0.astype(dtype).copy(), d0.astype(dtype).copy(), flags=flags
                    )
                    return float(rms), np.asarray(k, dtype=np.float64), np.asarray(d, dtype=np.float64), obj, img
                except BaseException as exc:
                    last_exc = exc
                    continue
        raise RuntimeError("%s intrinsic failed after %d views: %s" % (key, len(obj), last_exc))

    set_phase(
        "intrinsic_left",
        "Capture finished (%d views). Calculating left-eye intrinsic…" % len(samples),
        views=len(samples),
    )
    rms_l, k_l, d_l, obj_l, img_l = one_eye("left")
    set_phase(
        "intrinsic_right",
        "Left intrinsic done (RMS %.3f px). Calculating right-eye intrinsic…" % rms_l,
        views=len(samples),
        rms_left=rms_l,
    )
    try:
        rms_r, k_r, d_r, _obj_r, img_r = one_eye("right")
    except BaseException as exc:
        raise RuntimeError("right intrinsic failed: %s" % exc) from exc
    set_phase(
        "intrinsic_done",
        "Both intrinsics done. Left RMS %.3f px, right RMS %.3f px. Starting extrinsic…"
        % (rms_l, rms_r),
        views=len(samples),
        rms_left=rms_l,
        rms_right=rms_r,
    )

    board, _detector = board_objects()
    chess = np.asarray(board.getChessboardCorners(), dtype=np.float64).reshape(-1, 3)
    # OpenCV fisheye.stereoCalibrate requires the same point count in every view
    # (unequal N triggers a reshape fault). Keep only corner IDs seen in both
    # eyes across every retained sample, in one fixed order.
    paired = []
    for sample in samples:
        if sample["left"] is None or sample["right"] is None:
            continue
        left_ids = [int(i) for i in sample["left"]["ids"]]
        right_ids = [int(i) for i in sample["right"]["ids"]]
        common = set(left_ids) & set(right_ids)
        common = {i for i in common if 0 <= i < len(chess)}
        if len(common) < MIN_CORNERS:
            continue
        left_map = {int(i): p for i, p in zip(left_ids, sample["left"]["corners"])}
        right_map = {int(i): p for i, p in zip(right_ids, sample["right"]["corners"])}
        paired.append((common, left_map, right_map))
    if len(paired) < MIN_SAMPLES:
        raise RuntimeError("stereo solve has only %d shared views" % len(paired))
    shared_ids = set.intersection(*(p[0] for p in paired))
    shared_ids = sorted(i for i in shared_ids if 0 <= i < len(chess))
    if len(shared_ids) < MIN_CORNERS:
        # Drop the sparsest views until the intersection is large enough.
        ranked = sorted(paired, key=lambda p: len(p[0]), reverse=True)
        shared_ids = []
        keep = []
        for cut in range(len(ranked), MIN_SAMPLES - 1, -1):
            cand = ranked[:cut]
            ids = set.intersection(*(p[0] for p in cand))
            ids = sorted(i for i in ids if 0 <= i < len(chess))
            if len(ids) >= MIN_CORNERS and len(cand) >= MIN_SAMPLES:
                shared_ids = ids
                keep = cand
                break
        if not shared_ids:
            raise RuntimeError(
                "stereo solve needs ≥%d corners shared by ≥%d views (best intersection too small)"
                % (MIN_CORNERS, MIN_SAMPLES)
            )
        paired = keep
    obj = []
    left_pts = []
    right_pts = []
    for common, left_map, right_map in paired:
        try:
            o = np.asarray([chess[i] for i in shared_ids], dtype=np.float64).reshape(-1, 1, 3)
            lp = np.asarray([left_map[i] for i in shared_ids], dtype=np.float64).reshape(-1, 1, 2)
            rp = np.asarray([right_map[i] for i in shared_ids], dtype=np.float64).reshape(-1, 1, 2)
        except Exception:
            continue
        if o.shape[0] != len(shared_ids) or lp.shape[0] != len(shared_ids) or rp.shape[0] != len(shared_ids):
            continue
        obj.append(np.ascontiguousarray(o, dtype=np.float64))
        left_pts.append(np.ascontiguousarray(lp, dtype=np.float64))
        right_pts.append(np.ascontiguousarray(rp, dtype=np.float64))
    if len(obj) < MIN_SAMPLES:
        raise RuntimeError("stereo solve has only %d equal-count views" % len(obj))
    # Force identical N (OpenCV 5 fisheye stereo reshape requirement).
    n_pts = obj[0].shape[0]
    if any(o.shape[0] != n_pts for o in obj):
        raise RuntimeError("stereo point counts still unequal after ID intersection")
    k_l = np.ascontiguousarray(np.asarray(k_l, dtype=np.float64).reshape(3, 3))
    k_r = np.ascontiguousarray(np.asarray(k_r, dtype=np.float64).reshape(3, 3))
    d_l = np.ascontiguousarray(np.asarray(d_l, dtype=np.float64).reshape(4, 1))
    d_r = np.ascontiguousarray(np.asarray(d_r, dtype=np.float64).reshape(4, 1))
    set_phase(
        "extrinsic",
        "Intrinsics done. Calculating stereo extrinsic from %d paired views (%d shared corners)…"
        % (len(obj), n_pts),
        views=len(samples),
        rms_left=rms_l,
        rms_right=rms_r,
    )
    stereo_flags = cv2.fisheye.CALIB_FIX_INTRINSIC
    try:
        stereo_out = cv2.fisheye.stereoCalibrate(
            obj,
            left_pts,
            right_pts,
            k_l,
            d_l,
            k_r,
            d_r,
            size,
            flags=stereo_flags,
        )
    except BaseException as exc:
        raise RuntimeError("stereo extrinsic failed: %s" % exc) from None
    # OpenCV 4 returns 7 values; OpenCV 5+ also returns rvecs/tvecs (9).
    if not isinstance(stereo_out, (tuple, list)) or len(stereo_out) < 7:
        raise RuntimeError("stereoCalibrate returned unexpected result")
    rms_s, k_l, d_l, k_r, d_r, r, t = stereo_out[:7]
    baseline = float(np.linalg.norm(np.asarray(t).reshape(-1)))
    set_phase(
        "extrinsic_done",
        "Extrinsic done. Stereo RMS %.3f px, baseline %.2f mm. Saving…" % (float(rms_s), baseline),
        views=len(samples),
        rms_left=rms_l,
        rms_right=rms_r,
        rms_stereo=float(rms_s),
        baseline_mm=baseline,
    )
    return {
        "model": "fisheye",
        "board": state["board"],
        "image": [w, h],
        "samples": len(samples),
        "rms_left": rms_l,
        "rms_right": rms_r,
        "rms_stereo": float(rms_s),
        "K_left": k_l.tolist(),
        "D_left": d_l.reshape(-1).tolist(),
        "K_right": k_r.tolist(),
        "D_right": d_r.reshape(-1).tolist(),
        "R": r.tolist(),
        "T_mm": t.reshape(-1).tolist(),
        "baseline_mm": baseline,
        "eye_distance_mm": EYE_DISTANCE_MM,
        "chart_distance_mm": CHART_DISTANCE_MM,
        "reprojection_px": {
            "left": rms_l,
            "right": rms_r,
            "stereo": float(rms_s),
        },
    }


def push_result(result: dict) -> None:
    persist_result(result)


def wait_still(prev, eye_key: str, tries: int = 2):
    last = prev
    for _ in range(tries):
        if stop_flag.is_set():
            raise HitbotError("stopped")
        left, right = detect_pair()
        eye = left if eye_key == "left" else right
        with lock:
            state["left"] = public_eye(left)
            state["right"] = public_eye(right)
        if eye and last and abs(eye["u"] - last["u"]) < 0.008 and abs(eye["v"] - last["v"]) < 0.008:
            return left, right
        last = eye
        time.sleep(0.08)
    return detect_pair()


def clamp_pose(pose: list[float], center_pose: list[float]) -> list[float]:
    """Keep the flange inside the camera-frame box. Base XYZ is not the image plane."""
    out = list(pose)
    rot = euler_zyx_to_R(center_pose[3], center_pose[4], center_pose[5])
    delta = np.array(
        [out[0] - center_pose[0], out[1] - center_pose[1], out[2] - center_pose[2]],
        dtype=np.float64,
    )
    cam = rot.T @ delta
    cam[0] = float(np.clip(cam[0], -MAX_XY_MM, MAX_XY_MM))
    cam[1] = float(np.clip(cam[1], -MAX_XY_MM, MAX_XY_MM))
    # +Z moves toward the sheet. Allow a short step back, and the closer pass.
    cam[2] = float(np.clip(cam[2], -40.0, MAX_Z_MM))
    base = rot @ cam
    out[0] = float(center_pose[0] + base[0])
    out[1] = float(center_pose[1] + base[1])
    out[2] = float(center_pose[2] + base[2])
    return out


def move_near(
    robot: Hitbot,
    pose: list[float],
    center_pose: list[float],
    center_joints: list[float],
    speed: float = SPEED,
) -> bool:
    """Move to a flange pose inside the reachable box, keeping head-on-top IK."""
    target = clamp_pose(pose, center_pose)
    # Only seed IK from the taught board-center joints so the arm stays
    # elbow-up / head-on-top, which reaches the chart corners.
    refs = [center_joints]

    def try_pose(desc: list[float]) -> bool:
        for ref in refs:
            code, joints = robot.inverse_code(desc, ref)
            if joints is None:
                continue
            if not same_arm_config(joints, center_joints):
                continue
            try:
                robot.move_joints(joints, speed=speed)
                return True
            except HitbotError as exc:
                if robot.stopped() or str(exc) == "stopped":
                    raise
                # Pose-level MoveJ rejects must not kill the whole run.
                set_msg("Move skipped: %s" % exc)
                try:
                    robot.halt()
                    robot.clear_fault()
                except Exception:
                    pass
                return False
        return False

    if try_pose(target):
        return True
    for scale in (0.75, 0.5, 0.33, 0.2):
        trial = list(center_pose)
        for i in range(3):
            trial[i] = center_pose[i] + (target[i] - center_pose[i]) * scale
        for i in range(3, 6):
            trial[i] = target[i]
        trial = clamp_pose(trial, center_pose)
        if try_pose(trial):
            return True
    return try_pose(center_pose)


def _pose_at(
    center_pose: list[float],
    dx: float,
    dy: float,
    dz: float,
    drx: float,
    dry: float,
) -> list[float]:
    # dx, dy, dz are camera-frame millimetres. +X and +Y slide in the image
    # plane. +Z moves toward the sheet. Base X/Y is not that plane on this mount.
    rot = euler_zyx_to_R(center_pose[3], center_pose[4], center_pose[5])
    shift = rot @ np.array([dx, dy, dz], dtype=np.float64)
    pose = list(center_pose)
    pose[0] = center_pose[0] + float(shift[0])
    pose[1] = center_pose[1] + float(shift[1])
    pose[2] = center_pose[2] + float(shift[2])
    pose[3] = center_pose[3] + float(np.clip(drx, -MAX_TILT_DEG, MAX_TILT_DEG))
    pose[4] = center_pose[4] + float(np.clip(dry, -MAX_TILT_DEG, MAX_TILT_DEG))
    pose[5] = center_pose[5]  # keep taught roll / face the sheet
    return clamp_pose(pose, center_pose)


def calib_poses(center_pose: list[float]) -> list[tuple[str, list[float]]]:
    """Method poses: slide the sheet across the image, then tilt. Face the board.

    Translation is a flat grid in front of the sheet (camera keeps looking at it).
    That is not an orbit around the chart.
    """
    poses: list[tuple[str, list[float]]] = []
    seen: set[tuple[float, ...]] = set()

    def add(label: str, dx: float, dy: float, dz: float, drx: float, dry: float) -> None:
        pose = _pose_at(center_pose, dx, dy, dz, drx, dry)
        key = tuple(round(v, 2) for v in pose)
        if key in seen:
            return
        seen.add(key)
        poses.append((label, pose))

    # 1) Head-on at board center, about 50 cm.
    add("center", 0, 0, 0, 0, 0)

    # 2) Camera-frame slides. +X moves the sheet left in the image, +Y moves it up.
    # One horizontal side of this cell has only a short stroke, so the far
    # slides are asymmetric. move_near shortens a slide the arm cannot reach.
    for dx, dy, name in (
        (40.0, 0.0, "sheet left"),
        (-40.0, 0.0, "sheet right short"),
        (120.0, 0.0, "sheet left far"),
        (180.0, 0.0, "sheet left farther"),
        (0.0, 80.0, "sheet up"),
        (0.0, -100.0, "sheet down"),
        (0.0, 110.0, "sheet up far"),
        (0.0, -150.0, "sheet down far"),
        (120.0, 80.0, "corner up-left"),
        (120.0, -100.0, "corner down-left"),
        (-40.0, 80.0, "corner up-right"),
        (-40.0, -100.0, "corner down-right"),
    ):
        add("slide " + name, dx, dy, 0, 0, 0)

    # 3) Closer pass, about 30 cm. Corner cells are collected across these poses.
    # A single closer view still misses some corners; the union is what counts.
    for dz, name in ((120.0, "closer"), (170.0, "closer 2"), (200.0, "corner depth")):
        add("Z " + name, 0, 0, dz, 0, 0)
    for dx, dy, dz, name in (
        (60.0, -50.0, 200.0, "close down-left"),
        (-50.0, -50.0, 200.0, "close down-right"),
        (-60.0, 0.0, 200.0, "close right"),
        (-70.0, 60.0, 200.0, "close up-right"),
        (-70.0, -70.0, 200.0, "close lower-right"),
        (-100.0, -60.0, 200.0, "close corner lower-right"),
        (-120.0, -60.0, 200.0, "close corner lower-right far"),
        (-120.0, 60.0, 210.0, "close corner upper-right"),
        (80.0, -70.0, 200.0, "close lower-left"),
        (0.0, -70.0, 200.0, "close down"),
        (80.0, 0.0, 200.0, "close left"),
    ):
        add("slide " + name, dx, dy, dz, 0, 0)
    add("close corner upper-right tilt", -120.0, 60.0, 200.0, -12.0, 12.0)
    for drx, dry in ((12.0, 0.0), (-12.0, 0.0), (0.0, 12.0), (0.0, -12.0)):
        add("close tilt Rx%+.0f Ry%+.0f" % (drx, dry), 0, 0, 200.0, drx, dry)

    # 4) Back near 50 cm: short distance steps, then tilts. Facing stays on the sheet.
    for dz, name in ((-30.0, "farther"), (40.0, "nearer")):
        add("Z " + name, 0, 0, dz, 0, 0)
    for drx, dry in (
        (12.0, 0.0),
        (-12.0, 0.0),
        (0.0, 12.0),
        (0.0, -12.0),
        (18.0, 0.0),
        (-18.0, 0.0),
        (0.0, 18.0),
        (0.0, -18.0),
        (12.0, 12.0),
        (12.0, -12.0),
        (-12.0, 12.0),
        (-12.0, -12.0),
        (18.0, 10.0),
        (18.0, -10.0),
        (-18.0, 10.0),
        (-18.0, -10.0),
    ):
        add("tilt Rx%+.0f Ry%+.0f" % (drx, dry), 0, 0, 0, drx, dry)

    return poses


def keep_view(samples: list[dict], cover_l: set[int], cover_r: set[int], left, right, flange) -> bool:
    if not left or not right or left["n"] < MIN_CORNERS or right["n"] < MIN_CORNERS:
        return False
    before_l = len(cover_l)
    before_r = len(cover_r)
    cover_l.update(left["cells"])
    cover_r.update(right["cells"])
    added = len(cover_l) > before_l or len(cover_r) > before_r
    moved = True
    if samples:
        last = samples[-1]["flange"]
        moved = (
            max(abs(a - b) for a, b in zip(flange[:3], last[:3])) >= 15.0
            or max(abs(a - b) for a, b in zip(flange[3:], last[3:])) >= 3.0
        )
    if not added and not moved:
        return False
    samples.append(
        {
            "w": left["w"],
            "h": left["h"],
            "left": left,
            "right": right,
            "flange": flange,
        }
    )
    with lock:
        state["samples"] = len(samples)
        state["cover_l"] = sorted(cover_l)
        state["cover_r"] = sorted(cover_r)
    return True


def guided_run() -> None:
    global robot
    samples: list[dict] = []
    cover_l: set[int] = set()
    cover_r: set[int] = set()
    try:
        if robot is None:
            raise RuntimeError("connect the Hitbot first")
        if not state["rest"] or not state["center"]:
            raise RuntimeError("save the rest point and the board center first")
        set_phase("setup", "Preparing the arm…")
        robot.prepare()
        set_phase("setup", "Checking camera level…")
        level = level_camera(robot)
        set_phase(
            "setup",
            "Camera leveled (roll %.1f deg). Moving to the board center." % level["roll_deg"],
        )
        center_joints = list(state["center"]["joints"])
        if state.get("level_j6") is not None:
            center_joints[5] = float(state["level_j6"])
        robot.move_joints(center_joints, speed=SPEED_APPROACH)
        time.sleep(0.15)
        center_pose = robot.flange()
        center_joints = robot.joints()
        cramped = cramped_pose_note(center_joints)
        ok_reach, total_reach = reach_score(robot, center_pose, center_joints)
        if cramped or ok_reach < max(4, total_reach // 2):
            raise RuntimeError(
                (cramped or "Board center leaves too little stroke. ")
                + "Reach check %d/%d. Release, unfold the arm (joint 1 away from ±175, elbow open), "
                "aim both eyes at the sheet at 50 cm, Save board center, Hold, then Start."
                % (ok_reach, total_reach)
            )
        set_phase("setup", "Checking that both eyes see the ChArUco sheet at board center…")
        left0 = right0 = None
        for _ in range(4):
            left0, right0 = detect_pair()
            with lock:
                state["left"] = public_eye(left0)
                state["right"] = public_eye(right0)
            if (
                left0
                and right0
                and left0["n"] >= MIN_CORNERS
                and right0["n"] >= MIN_CORNERS
            ):
                break
            time.sleep(0.1)
        if not left0 or not right0 or left0["n"] < MIN_CORNERS or right0["n"] < MIN_CORNERS:
            raise RuntimeError(
                "ChArUco sheet not detected at board center (left %s, right %s). "
                "Release cobot, aim both eyes at the sheet at 50 cm, Save board center, Hold, then Start."
                % (
                    left0["n"] if left0 else 0,
                    right0["n"] if right0 else 0,
                )
            )
        depth = measure_chart_depth()
        if depth.get("range_mm") is None:
            raise RuntimeError("could not measure the chart distance at board center")
        if not (DEPTH_MIN_MM <= float(depth["range_mm"]) <= DEPTH_MAX_MM):
            raise RuntimeError(
                "chart distance is %.0f mm, not 500 mm. "
                "Release, set the lens face 50 cm from the sheet, Save board center, then Start."
                % float(depth["range_mm"])
            )
        set_phase(
            "setup",
            "Chart distance %.0f mm (left %.0f, right %.0f). Starting the coverage path."
            % (
                float(depth["range_mm"]),
                float(depth["left_mm"] or 0.0),
                float(depth["right_mm"] or 0.0),
            ),
        )
        keep_view(samples, cover_l, cover_r, left0, right0, center_pose)
        poses = calib_poses(center_pose)
        set_phase(
            "capture",
            "Method path: %d poses — slide sheet across the image, then tilt. Facing the board."
            % len(poses),
            views=len(samples),
        )
        skipped_reach = 0
        skipped_board = 0
        for index, (label, pose) in enumerate(poses):
            if stop_flag.is_set() or robot.stopped():
                break
            with lock:
                state["target"] = label
                state["phase"] = "capture"
                state["progress"] = {
                    **(state.get("progress") or {}),
                    "capture": "active",
                    "views": len(samples),
                }
            set_msg("Pose %d / %d · %s · %d views" % (index + 1, len(poses), label, len(samples)))
            try:
                reached = move_near(robot, pose, center_pose, center_joints, speed=SPEED)
            except HitbotError as exc:
                if stop_flag.is_set() or robot.stopped() or str(exc) == "stopped":
                    break
                raise
            if not reached:
                skipped_reach += 1
                set_msg("Pose %s not reachable. Skipping." % label)
                continue
            if stop_flag.is_set() or robot.stopped():
                break
            time.sleep(0.12)
            left, right = detect_pair()
            with lock:
                state["left"] = public_eye(left)
                state["right"] = public_eye(right)
                state["flange"] = robot.flange()
                state["joints"] = robot.joints()
            if not left or not right or left["n"] < MIN_CORNERS or right["n"] < MIN_CORNERS:
                skipped_board += 1
                set_msg(
                    "Board weak at %s (L %s R %s). Skipping."
                    % (label, left["n"] if left else 0, right["n"] if right else 0)
                )
                continue
            left, right = wait_still(left, "left")
            keep_view(samples, cover_l, cover_r, left, right, robot.flange())
            with lock:
                state["samples"] = len(samples)
                state["cover_l"] = sorted(cover_l)
                state["cover_r"] = sorted(cover_r)
                state["progress"] = {
                    **(state.get("progress") or {}),
                    "capture": "active",
                    "views": len(samples),
                }
            # Keep the whole path. The old stop at 18 views ended on the slides
            # and never reached the closer corner pass or the tilts.
        if stop_flag.is_set() or robot.stopped():
            robot.halt()
            set_phase("stopped", "Stopped. Holding this pose.", views=len(samples))
        else:
            move_near(robot, center_pose, center_pose, center_joints, speed=SPEED_APPROACH)
            if len(samples) < MIN_SAMPLES:
                raise RuntimeError(
                    "need at least %d paired views, have %d "
                    "(%d poses unreachable, %d with no board). "
                    "Re-save board center with the sheet filling both eyes at 50 cm, then Start."
                    % (MIN_SAMPLES, len(samples), skipped_reach, skipped_board)
                )
            set_phase(
                "capture_done",
                "Capture finished: %d angled views. Robot holds still. Calculation starting…"
                % len(samples),
                views=len(samples),
            )
            missing = missing_corners(cover_l, cover_r)
            if missing:
                raise RuntimeError(
                    "corner cells still empty after the path: %s. "
                    "Left coverage %d/25, right coverage %d/25. "
                    "The previous calibration file was kept."
                    % (missing, len(cover_l), len(cover_r))
                )
            result = solve_fisheye(samples)
            result["cover_left"] = sorted(cover_l)
            result["cover_right"] = sorted(cover_r)
            set_phase(
                "saving",
                "Calculation finished. Saving the calibration file…",
                views=len(samples),
                rms_left=result["rms_left"],
                rms_right=result["rms_right"],
                rms_stereo=result["rms_stereo"],
                baseline_mm=result["baseline_mm"],
            )
            push_result(result)
            with lock:
                state["result"] = json.loads(RESULT_PATH.read_text(encoding="utf-8"))
                store = state.get("store") or {}
            set_phase(
                "done",
                "Calibration complete. Left RMS %.3f px · right RMS %.3f px · stereo RMS %.3f px · baseline %.2f mm. %s"
                % (
                    result["rms_left"],
                    result["rms_right"],
                    result["rms_stereo"],
                    result["baseline_mm"],
                    ("Saved on SoM " + SOM_KEEP) if store.get("on_som") else "SoM write not verified",
                ),
                views=len(samples),
                rms_left=result["rms_left"],
                rms_right=result["rms_right"],
                rms_stereo=result["rms_stereo"],
                baseline_mm=result["baseline_mm"],
            )
        # Success: return to rest for unload. Failures stay at board center so the sheet stays in view.
        if state.get("phase") == "done" and state.get("rest"):
            robot.move_joints(state["rest"]["joints"], speed=SPEED)
            set_phase(
                "done",
                state["msg"] + " Back at the rest point.",
                views=state.get("progress", {}).get("views") or len(samples),
                rms_left=(state.get("progress") or {}).get("rms_left"),
                rms_right=(state.get("progress") or {}).get("rms_right"),
                rms_stereo=(state.get("progress") or {}).get("rms_stereo"),
                baseline_mm=(state.get("progress") or {}).get("baseline_mm"),
            )
    except Exception as exc:
        stopped = stop_flag.is_set() or (robot is not None and robot.stopped()) or str(exc) == "stopped"
        if stopped:
            set_phase("stopped", "Stopped. Holding this pose.", views=len(samples))
            if robot is not None:
                robot.halt()
        else:
            set_phase("error", str(exc), views=len(samples))
            if robot is not None:
                robot.halt()
                text = str(exc).lower()
                # A collision on the way to the board center repeats if the
                # same move is commanded again. Hold this pose and name the fault.
                if "collision" in text or "fault 4-" in text or "fault signal" in text:
                    try:
                        robot.clear_fault()
                    except Exception:
                        pass
                    set_msg(str(exc) + " Holding this pose.")
                else:
                    try:
                        if state.get("center"):
                            robot.prepare()
                            center_joints = list(state["center"]["joints"])
                            if state.get("level_j6") is not None:
                                center_joints[5] = float(state["level_j6"])
                            robot.move_joints(center_joints, speed=SPEED)
                            set_msg(str(exc) + " Holding at board center — check the live eyes.")
                    except Exception:
                        pass
    finally:
        with lock:
            state["running"] = False
            state["target"] = None
            missing = state.get("result") is None
        if missing:
            restore_saved_result()


def start_worker() -> None:
    global worker
    stop_flag.clear()
    if robot is not None:
        robot.arm()
    with lock:
        state["running"] = True
        state["result"] = None
        state["samples"] = 0
        state["cover_l"] = []
        state["cover_r"] = []
        state["target"] = None
    reset_progress()
    set_phase("setup", "Starting calibration: the cobot levels the camera first…")
    worker = threading.Thread(target=guided_run, daemon=True)
    worker.start()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt: str, *args) -> None:
        return

    def _send(self, code: int, payload: dict) -> None:
        body = json.dumps(payload).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_OPTIONS(self) -> None:
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.send_header("Access-Control-Allow-Methods", "GET,POST,OPTIONS")
        self.end_headers()

    def do_GET(self) -> None:
        if self.path.startswith("/cobot/stat"):
            # One refresh at a time. Extra polls return the last snapshot.
            if refresh_lock.acquire(blocking=False):
                try:
                    refresh_level()
                    if not state["running"]:
                        refresh_robot()
                        refresh_detect()
                        refresh_store()
                finally:
                    refresh_lock.release()
            self._send(200, snapshot())
            return
        self._send(404, {"ok": False, "msg": "unknown"})

    def do_POST(self) -> None:
        global robot, last_robot_refresh
        length = int(self.headers.get("Content-Length") or 0)
        raw = self.rfile.read(length) if length else b"{}"
        try:
            payload = json.loads(raw.decode("utf-8") or "{}")
        except json.JSONDecodeError:
            payload = {}
        try:
            if self.path == "/cobot/connect":
                host = str(payload.get("host") or state["host"] or "192.168.58.2").strip()
                # Drop any old proxy first. The controller accepts one live client.
                robot = None
                time.sleep(0.2)
                candidate = Hitbot(host, timeout=4.0)
                try:
                    info = candidate.connect()
                except Exception as exc:
                    robot = None
                    raise RuntimeError(link_error_text(exc, host, 20003)) from None
                robot = candidate
                controller = firmware = sdk = None
                try:
                    ver = robot.rpc.GetSoftwareVersion()
                    if isinstance(ver, (list, tuple)) and len(ver) >= 3 and ver[0] == 0:
                        controller, firmware = str(ver[1]), str(ver[2])
                except Exception:
                    pass
                try:
                    sdk_ret = robot.rpc.GetSDKVersion()
                    if isinstance(sdk_ret, (list, tuple)) and len(sdk_ret) >= 2 and sdk_ret[0] == 0:
                        sdk = str(sdk_ret[1])
                except Exception:
                    pass
                released = False
                try:
                    released = candidate.is_released()
                except Exception:
                    released = False
                with lock:
                    state["connected"] = True
                    state["host"] = host
                    state["joints"] = info["joints"]
                    state["flange"] = info["flange"]
                    state["fault"] = info["fault"]
                    state["controller"] = controller
                    state["firmware"] = firmware
                    state["sdk"] = sdk
                    state["released"] = bool(released)
                    state["msg"] = (
                        "Connected to Hitbot at %s, XML-RPC port 20003. Cobot is released — hand-guide, then Hold."
                        % host
                        if released
                        else "Connected to Hitbot at %s, XML-RPC port 20003." % host
                    )
                last_robot_refresh = time.time()
                save_points()
                self._send(200, snapshot())
                return
            if self.path == "/cobot/disconnect":
                if state["running"]:
                    raise RuntimeError("stop the calibration before disconnecting")
                if robot is not None and state.get("released"):
                    try:
                        robot.hold()
                    except Exception:
                        pass
                robot = None
                with lock:
                    state["connected"] = False
                    state["released"] = False
                    state["joints"] = None
                    state["flange"] = None
                    state["fault"] = None
                    state["msg"] = "Disconnected from the Hitbot."
                self._send(200, snapshot())
                return
            if self.path == "/cobot/release":
                if robot is None:
                    raise RuntimeError("connect the Hitbot first")
                if state["running"]:
                    raise RuntimeError("stop the calibration before releasing the cobot")
                robot.release()
                with lock:
                    state["released"] = True
                refresh_robot()
                set_msg("Cobot released. Hand-guide it, then Save rest or Save board center. Press Hold when done.")
                self._send(200, snapshot())
                return
            if self.path == "/cobot/hold":
                if robot is None:
                    raise RuntimeError("connect the Hitbot first")
                if state["running"]:
                    raise RuntimeError("stop the calibration first")
                robot.hold()
                with lock:
                    state["released"] = False
                refresh_robot()
                set_msg("Cobot held. Servos on. Ready for programmed moves.")
                self._send(200, snapshot())
                return
            if self.path == "/cobot/save-rest":
                if robot is None:
                    raise RuntimeError("connect the Hitbot first")
                joints = robot.joints()
                state["rest"] = {"joints": joints, "flange": robot.flange()}
                save_points()
                note = soft_limit_note(robot, joints)
                tail = " Cobot still released — press Hold when finished teaching." if state.get("released") else ""
                set_msg("Rest point saved." + note + tail)
                self._send(200, snapshot())
                return
            if self.path == "/cobot/save-center":
                if robot is None:
                    raise RuntimeError("connect the Hitbot first")
                depth = measure_chart_depth()
                if depth["left_n"] < MIN_CORNERS or depth["right_n"] < MIN_CORNERS or depth.get("range_mm") is None:
                    raise RuntimeError(
                        "both eyes must see the ChArUco sheet before board center is saved "
                        "(left %d, right %d)."
                        % (depth["left_n"], depth["right_n"])
                    )
                joints = robot.joints()
                flange = robot.flange()
                state["center"] = {"joints": joints, "flange": flange}
                save_points()
                note = workspace_note(robot, flange, joints)
                band = ""
                if not (DEPTH_MIN_MM <= float(depth["range_mm"]) <= DEPTH_MAX_MM):
                    band = (
                        " Measured chart distance is %.0f mm, not 500 mm. "
                        "Move the lens face to 50 cm before Start."
                        % float(depth["range_mm"])
                    )
                tail = " Cobot still released — press Hold when finished teaching." if state.get("released") else ""
                set_msg(
                    "Board center saved. Chart distance %.0f mm (left %.0f, right %.0f).%s%s%s"
                    % (
                        float(depth["range_mm"]),
                        float(depth["left_mm"] or 0.0),
                        float(depth["right_mm"] or 0.0),
                        band,
                        note,
                        tail,
                    )
                )
                self._send(200, snapshot())
                return
            if self.path == "/cobot/suggest-center":
                if robot is None:
                    raise RuntimeError("connect the Hitbot first")
                if state["running"]:
                    raise RuntimeError("stop the calibration first")
                robot.arm()
                move = bool(payload.get("move", True))
                info = compute_ideal_center(robot)
                if move:
                    apply_ideal_center(robot, info)
                else:
                    set_msg(
                        "Ideal pose ready: sheet ~%.0f mm now → %.0f mm, reach %d/%d, comfort %.2f. "
                        "Call again with move, or press Suggest ideal pose."
                        % (
                            info["distance_now_mm"],
                            info["distance_target_mm"],
                            info["reach_ok"],
                            info["reach_total"],
                            info["comfort"],
                        )
                    )
                refresh_robot(force=True)
                self._send(200, snapshot())
                return
            if self.path == "/cobot/goto-rest":
                if robot is None or not state["rest"]:
                    raise RuntimeError("save the rest point first")
                if state["running"]:
                    raise RuntimeError("stop the calibration first")
                robot.arm()
                if state.get("released"):
                    robot.hold()
                    with lock:
                        state["released"] = False
                robot.prepare()
                robot.move_joints(state["rest"]["joints"], speed=SPEED)
                set_msg("At the rest point.")
                refresh_robot()
                self._send(200, snapshot())
                return
            if self.path == "/cobot/goto-center":
                if robot is None or not state["center"]:
                    raise RuntimeError("save the board center first")
                if state["running"]:
                    raise RuntimeError("stop the calibration first")
                robot.arm()
                if state.get("released"):
                    robot.hold()
                    with lock:
                        state["released"] = False
                robot.prepare()
                set_msg("Leveling the camera with joint 6, then moving to the board center.")
                level = level_camera(robot)
                center_joints = list(state["center"]["joints"])
                if state.get("level_j6") is not None:
                    center_joints[5] = float(state["level_j6"])
                robot.move_joints(center_joints, speed=SPEED)
                refresh_level()
                refresh_robot()
                set_msg(
                    "At the board center, camera horizontal. Roll %.1f deg."
                    % float(level.get("roll_deg") or 0.0)
                )
                self._send(200, snapshot())
                return
            if self.path == "/cobot/level":
                if robot is None:
                    raise RuntimeError("connect the Hitbot first")
                if state["running"]:
                    raise RuntimeError("stop the calibration first")
                robot.arm()
                if state.get("released"):
                    raise RuntimeError("hold the cobot first")
                level = level_camera(robot)
                refresh_level()
                refresh_robot()
                set_msg("Camera horizontal. Roll %.1f deg. Joint 6 is %.2f deg." % (level["roll_deg"], robot.joints()[5]))
                self._send(200, snapshot())
                return
            if self.path == "/cobot/board":
                with lock:
                    for key in ("squares_x", "squares_y", "square_mm", "marker_mm", "dictionary"):
                        if key in payload:
                            state["board"][key] = payload[key]
                    state["board"]["distance_mm"] = CHART_DISTANCE_MM
                    state["board"]["sheet_mm"] = [
                        float(state["board"]["squares_x"]) * float(state["board"]["square_mm"]),
                        float(state["board"]["squares_y"]) * float(state["board"]["square_mm"]),
                    ]
                save_points()
                self._send(200, snapshot())
                return
            if self.path == "/cobot/start":
                if state["running"]:
                    raise RuntimeError("calibration is already running")
                if state.get("released"):
                    if robot is None:
                        raise RuntimeError("connect the Hitbot first")
                    robot.hold()
                    with lock:
                        state["released"] = False
                    set_msg("Cobot held. Starting calibration.")
                start_worker()
                self._send(200, snapshot())
                return
            if self.path == "/cobot/stop":
                stop_flag.set()
                set_msg("Stop requested.")
                if robot is not None:
                    robot.stop()
                self._send(200, snapshot())
                return
        except Exception as exc:
            set_msg(str(exc))
            self._send(200, {**snapshot(), "ok": False, "msg": str(exc)})
            return
        self._send(404, {"ok": False, "msg": "unknown"})


def main() -> None:
    load_state()
    restore_saved_result()
    server = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    print("cobot calibration http://127.0.0.1:%d/cobot/stat" % PORT, flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()
