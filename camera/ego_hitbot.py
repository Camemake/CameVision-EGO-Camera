#!/usr/bin/env python3
"""Hitbot / Fairino controller client for CameVision cobot calibration.

The controller speaks XML-RPC on 192.168.58.2:20003. Tool coordinate 0 is
the flange. Poses are millimetres and degrees, ZYX Euler.
"""
from __future__ import annotations

import threading
import time
import xmlrpc.client

HOST = "192.168.58.2"
PORT = 20003
# Factory soft limits (overwritten from GetJointSoftLimitDeg after connect).
LIMITS = (
    (-175.0, 175.0),
    (-265.0, 85.0),
    (-150.0, 150.0),
    (-265.0, 85.0),
    (-175.0, 175.0),
    (-360.0, 360.0),
)
# FR3 mechanical stops. Taught poses may sit past soft limits after free drag.
MECH_LIMITS = (
    (-179.0, 179.0),
    (-269.0, 89.0),
    (-152.0, 152.0),
    (-269.0, 89.0),
    (-179.0, 179.0),
    (-360.0, 360.0),
)
# Extra cushion only for IK candidates, not for taught MoveJ targets.
IK_MARGIN_DEG = 0.5


class HitbotError(RuntimeError):
    pass


def fault_text(fault: list[int] | tuple[int, ...] | None) -> str:
    """Name the controller fault. Main code 3 is a soft limit; main code 4 is a collision."""
    if not fault or len(fault) < 3:
        return "robot fault"
    main, sub = int(fault[1]), int(fault[2])
    if main == 0 and sub == 0:
        return "no fault"
    if main == 1 and sub == 17:
        return "PTP joint command over the soft limit (fault 1-17)"
    if main == 3:
        return "axis %s soft limit (fault 3-%s)" % (sub, sub)
    if main == 4:
        if sub == 7:
            return "end collision stop (fault 4-7)"
        return "axis %s collision stop (fault 4-%s)" % (sub, sub)
    return "robot fault %s-%s" % (main, sub)


def link_error_text(exc: BaseException, host: str = HOST, port: int = PORT) -> str:
    text = str(exc)
    if "10060" in text or "timed out" in text.lower() or "TimeoutError" in type(exc).__name__:
        return (
            "Hitbot at %s:%d did not answer in time. "
            "Use one program only on the controller, keep the Ethernet link, then Connect again."
            % (host, port)
        )
    if "10061" in text or "refused" in text.lower():
        return "Hitbot at %s:%d refused the link. Check the controller power and the IP." % (host, port)
    return text


class _TimeoutTransport(xmlrpc.client.Transport):
    def __init__(self, timeout: float) -> None:
        super().__init__()
        self._timeout = float(timeout)

    def make_connection(self, host):
        conn = super().make_connection(host)
        conn.timeout = self._timeout
        return conn


class Hitbot:
    def __init__(self, host: str = HOST, port: int = PORT, timeout: float = 3.0) -> None:
        self.host = host
        self.port = port
        self.timeout = float(timeout)
        self._lock = threading.Lock()
        self._abort = threading.Event()
        self.rpc = self._proxy()
        self.limits = [tuple(pair) for pair in LIMITS]

    def _proxy(self, timeout: float | None = None):
        return xmlrpc.client.ServerProxy(
            "http://%s:%d" % (self.host, self.port),
            allow_none=True,
            transport=_TimeoutTransport(self.timeout if timeout is None else timeout),
        )

    def arm(self) -> None:
        """Allow the next programmed move. A stop leaves this cleared."""
        self._abort.clear()

    def stopped(self) -> bool:
        return self._abort.is_set()

    def _call(self, name: str, *args, timeout: float | None = None):
        last = None
        with self._lock:
            for attempt in range(2):
                try:
                    proxy = self.rpc if timeout is None else self._proxy(timeout)
                    return getattr(proxy, name)(*args)
                except Exception as exc:
                    last = exc
                    self.rpc = self._proxy()
                    time.sleep(0.25 if attempt == 0 else 0.5)
        raise HitbotError(link_error_text(last, self.host, self.port) if last else ("%s failed" % name))

    def refresh_limits(self) -> list[tuple[float, float]]:
        ret = self._call("GetJointSoftLimitDeg", 1)
        if isinstance(ret, (list, tuple)) and len(ret) >= 13 and int(ret[0]) == 0:
            pairs = []
            for i in range(6):
                lo = float(ret[1 + 2 * i])
                hi = float(ret[2 + 2 * i])
                if lo > hi:
                    lo, hi = hi, lo
                pairs.append((lo, hi))
            self.limits = pairs
        return list(self.limits)

    def connect(self) -> dict:
        try:
            self.refresh_limits()
        except HitbotError:
            pass
        joints = self.joints()
        flange = self.flange()
        fault = self.fault()
        return {
            "ok": True,
            "host": self.host,
            "joints": joints,
            "flange": flange,
            "fault": fault,
            "limits": [[a, b] for a, b in self.limits],
        }

    def joints(self) -> list[float]:
        ret = self._call("GetActualJointPosDegree", 1)
        if not isinstance(ret, (list, tuple)) or ret[0] != 0:
            raise HitbotError("GetActualJointPosDegree %s" % (ret,))
        return [float(v) for v in ret[1:7]]

    def flange(self) -> list[float]:
        ret = self._call("GetActualToolFlangePose", 1)
        if not isinstance(ret, (list, tuple)) or ret[0] != 0:
            raise HitbotError("GetActualToolFlangePose %s" % (ret,))
        return [float(v) for v in ret[1:7]]

    def fault(self) -> list[int]:
        ret = self._call("GetRobotErrorCode")
        if isinstance(ret, (list, tuple)) and len(ret) >= 3:
            return [int(ret[0]), int(ret[1]), int(ret[2])]
        return [int(ret) if not isinstance(ret, (list, tuple)) else int(ret[0]), 0, 0]

    def motion_done(self) -> bool:
        ret = self._call("GetRobotMotionDone")
        if isinstance(ret, (list, tuple)) and len(ret) >= 2:
            return ret[0] == 0 and int(ret[1]) == 1
        return False

    def prepare(self) -> None:
        # Mode(0) blocks forever if a MoveJ is still marked not-done. Always halt first.
        self.halt()
        time.sleep(0.05)
        fault = self.fault()
        if fault[1] or fault[2]:
            self._call("ResetAllError")
            time.sleep(0.1)
            fault = self.fault()
            if fault[1] or fault[2]:
                raise HitbotError("%s after reset" % fault_text(fault))
        try:
            if self.is_released():
                self._call("DragTeachSwitch", 0)
                time.sleep(0.05)
        except HitbotError:
            pass
        mode = self._call("Mode", 0)
        if mode not in (0, None):
            raise HitbotError("Mode(0) returned %s" % (mode,))
        enable = self._call("RobotEnable", 1)
        if enable not in (0, None):
            raise HitbotError("RobotEnable(1) returned %s" % (enable,))
        time.sleep(0.05)

    def is_released(self) -> bool:
        ret = self._call("IsInDragTeach")
        if isinstance(ret, (list, tuple)) and len(ret) >= 2 and int(ret[0]) == 0:
            return int(ret[1]) == 1
        return False

    def clear_fault(self) -> list[int]:
        fault = self.fault()
        if fault[1] or fault[2]:
            self._call("ResetAllError")
            time.sleep(0.3)
            fault = self.fault()
        return fault

    def release(self) -> None:
        """Enter drag teach so the arm can be hand-guided."""
        self.halt()
        time.sleep(0.1)
        self.clear_fault()
        mode = self._call("Mode", 1)
        if mode not in (0, None):
            raise HitbotError("Mode(1) returned %s" % (mode,))
        time.sleep(0.2)
        drag = self._call("DragTeachSwitch", 1)
        if drag not in (0, None):
            raise HitbotError("DragTeachSwitch(1) returned %s" % (drag,))
        time.sleep(0.2)

    def hold(self) -> None:
        """Leave drag teach and re-enable automatic motion."""
        try:
            self._call("DragTeachSwitch", 0)
        except HitbotError:
            pass
        time.sleep(0.2)
        self.prepare()

    def halt(self) -> None:
        """Stop the current motion without marking the calibration run stopped."""
        try:
            self._call("StopMotion")
        except HitbotError:
            pass

    def stop(self) -> None:
        """Stop now. A separate link is used so a blocked MoveJ cannot hide Stop.

        The fallback must not take the main lock: a blocked MoveJ holds that lock
        until the controller answers, and waiting on it leaves Stop requested.
        """
        self._abort.set()
        for _ in range(4):
            try:
                self._proxy(timeout=5.0).StopMotion()
                return
            except Exception:
                time.sleep(0.15)

    def nearest_wind(self, joints: list[float], now: list[float]) -> list[float]:
        """Keep a joint on the same turn as the arm. Joint 6 can sit near
        +180 or -180, and the other sign is a full wrist spin."""
        out: list[float] = []
        for i, value in enumerate(joints):
            lo, hi = self.limits[i]
            best = float(value)
            best_delta = abs(best - float(now[i]))
            for turn in (-360.0, 360.0):
                cand = float(value) + turn
                if cand < lo - 0.01 or cand > hi + 0.01:
                    continue
                delta = abs(cand - float(now[i]))
                if delta < best_delta:
                    best = cand
                    best_delta = delta
            out.append(best)
        # A wrist command more than half a turn away winds the camera cable
        # and trips the axis 6 collision stop. Keep the short turn only.
        if abs(out[5] - float(now[5])) > 170.0:
            raise HitbotError(
                "joint 6 would turn %.1f deg, from %.2f to %.2f. "
                "That wrist wind trips the axis 6 collision stop."
                % (abs(out[5] - float(now[5])), float(now[5]), out[5])
            )
        return out

    def clamp_soft(self, joints: list[float], inset: float = 0.5) -> list[float]:
        """Keep PTP targets inside the controller soft limits (avoids fault 1-17)."""
        out: list[float] = []
        for i, value in enumerate(joints):
            lo, hi = self.limits[i]
            lo_i = lo + inset
            hi_i = hi - inset
            if lo_i > hi_i:
                lo_i, hi_i = lo, hi
            out.append(min(hi_i, max(lo_i, float(value))))
        return out

    def inverse_code(self, desc: list[float], ref: list[float]) -> tuple[int, list[float] | None]:
        ret = self._call("GetInverseKinRef", 0, [float(v) for v in desc], [float(v) for v in ref])
        if not isinstance(ret, (list, tuple)) or ret[0] != 0:
            code = int(ret[0]) if isinstance(ret, (list, tuple)) and ret else -1
            return code, None
        joints = [float(v) for v in ret[1:7]]
        try:
            self.check_limits(joints, margin=IK_MARGIN_DEG, use_soft=True)
        except HitbotError:
            return 113, None
        return 0, joints

    def inverse(self, desc: list[float], ref: list[float]) -> list[float]:
        code, joints = self.inverse_code(desc, ref)
        if joints is None:
            raise HitbotError("inverse kinematics failed for the requested pose (code %s)" % code)
        return joints

    def check_limits(
        self,
        joints: list[float],
        margin: float = 0.0,
        use_soft: bool = False,
    ) -> None:
        table = self.limits if use_soft else MECH_LIMITS
        for i, value in enumerate(joints):
            lo, hi = table[i]
            if value < lo + margin or value > hi - margin:
                kind = "soft" if use_soft else "mechanical"
                raise HitbotError(
                    "joint %d at %.2f deg is outside the %s limit [%.1f, %.1f]"
                    % (i + 1, value, kind, lo, hi)
                )

    def move_joints(self, joints: list[float], speed: float = 28.0, timeout: float = 40.0) -> list[float]:
        # Clamp to soft limits so PTP does not raise controller fault 1-17.
        if self._abort.is_set():
            raise HitbotError("stopped")
        now = self.joints()
        joints = self.nearest_wind(joints, now)
        joints = self.clamp_soft(joints)
        self.check_limits(joints, margin=0.0, use_soft=False)
        if max(abs(a - b) for a, b in zip(now, joints)) < 0.5:
            return now
        fk = self._call("GetForwardKin", [float(v) for v in joints])
        if not isinstance(fk, (list, tuple)) or fk[0] != 0:
            raise HitbotError("forward kinematics failed")
        desc = [float(v) for v in fk[1:7]]
        acc = 100.0
        last_err = None
        for attempt in range(2):
            if self._abort.is_set():
                raise HitbotError("stopped")
            # This controller's MoveJ stays on the blocking form that already
            # moves the arm. The call gets its own long timeout, and Stop uses
            # a separate link so a collision cannot hide the stop button.
            err = self._call(
                "MoveJ",
                [float(v) for v in joints],
                desc,
                0,
                0,
                float(speed),
                float(acc),
                100.0,
                [0.0, 0.0, 0.0, 0.0],
                -1.0,
                0,
                [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                timeout=max(20.0, float(timeout)),
            )
            if self._abort.is_set():
                raise HitbotError("stopped")
            if err == 101:
                self.prepare()
                continue
            if err in (0, None):
                last_err = None
                break
            last_err = err
            # 185 = fault signal. A collision stays faulted if the same move is retried.
            self.halt()
            fault = [0, 0, 0]
            try:
                fault = self.fault()
            except HitbotError:
                pass
            if int(fault[1]) == 4 or err == 185:
                try:
                    self._call("ResetAllError")
                except HitbotError:
                    pass
                if int(fault[1]) == 4:
                    raise HitbotError(fault_text(fault))
                raise HitbotError("MoveJ stopped on a fault signal (185)")
            try:
                self._call("ResetAllError")
            except HitbotError:
                pass
            time.sleep(0.2)
            speed = max(12.0, float(speed) * 0.6)
        if last_err is not None:
            raise HitbotError("MoveJ returned %s" % (last_err,))
        t0 = time.time()
        started = False
        origin = list(now)
        while time.time() - t0 < timeout:
            if self._abort.is_set():
                self.halt()
                raise HitbotError("stopped")
            fault = self.fault()
            if fault[1] or fault[2]:
                self.halt()
                try:
                    self._call("ResetAllError")
                except HitbotError:
                    pass
                raise HitbotError("%s during the move" % fault_text(fault))
            now = self.joints()
            if max(abs(a - b) for a, b in zip(now, origin)) > 0.25:
                started = True
            close = max(abs(a - b) for a, b in zip(now, joints))
            done = self.motion_done()
            if close < 0.6 and done:
                return now
            if close < 0.35:
                return now
            # Motion-done is also true in the moment before a new move starts.
            if done and started and close >= 0.6:
                raise HitbotError("move stopped before the target")
            time.sleep(0.05)
        self.halt()
        raise HitbotError("MoveJ did not finish")

    def move_pose(
        self,
        desc: list[float],
        ref: list[float] | None = None,
        speed: float = 12.0,
        refs: list[list[float]] | None = None,
    ) -> list[float]:
        candidates: list[list[float]] = []
        if refs:
            candidates.extend(refs)
        if ref is not None:
            candidates.append(ref)
        candidates.append(self.joints())
        last_code = -1
        for candidate in candidates:
            code, joints = self.inverse_code(desc, candidate)
            if joints is not None:
                return self.move_joints(joints, speed=speed)
            last_code = code
        raise HitbotError("inverse kinematics failed for the requested pose (code %s)" % last_code)

    def try_move_pose(
        self,
        desc: list[float],
        ref: list[float] | None = None,
        speed: float = 12.0,
        refs: list[list[float]] | None = None,
    ) -> bool:
        try:
            self.move_pose(desc, ref=ref, speed=speed, refs=refs)
            return True
        except HitbotError:
            return False
