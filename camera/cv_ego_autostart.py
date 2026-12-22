#!/usr/bin/env python3
"""Keep the Ego live page up whenever the board is plugged in.

The stereo process starts on the board at boot. USB is ADB, so the PC must
re-create tcp:8081 forwards after every plug, reboot, or adb restart.
This watcher does that by itself: start the service if it is down, set
forwards, open the page. It also keeps the cobot calibration host on
127.0.0.1:8082 so Cobot mode on the calibration tab is ready with the cameras.
Recording starts only when Record is clicked. The PC recorder stays idle
until that click.

Install once (Windows logon):
    python tools/cv_ego_autostart.py --install
"""
from __future__ import annotations

import argparse
import os
import socket
import subprocess
import sys
import time
import webbrowser
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cv_ego_paths import adb_exe, repo_root  # noqa: E402

ADB = adb_exe()
ROOT = repo_root()
LOG = ROOT / "build" / "ego-autostart.log"
PIDF = ROOT / "build" / "ego-autostart.pid"
PAGE = "http://127.0.0.1:8081/"
CAL = "http://127.0.0.1:8081/cal"

SRC = ROOT / "tools" / "ego_stereo.py"
SYNC = ROOT / "tools" / "ego_cam_sync.py"
CAL_HTML = ROOT / "tools" / "ego_calib.html"
IMU = ROOT / "tools" / "ego_imu_hud.py"
REC = ROOT / "tools" / "ego_record.py"
MTF = ROOT / "tools" / "ego_mtf.py"
KMPP_CANDIDATES = (
    ROOT / "restore" / "CameVision-EGO-SC233HGS" / "overlay" / "kmpp-rt52.ko",
)
KMPP = next((p for p in KMPP_CANDIDATES if p.is_file()), KMPP_CANDIDATES[0])
HOST_REC = ROOT / "tools" / "cv_ego_record_host.py"
COBOT_SRC = ROOT / "tools" / "ego_cobot_cal.py"
COBOT_PAGE = "http://127.0.0.1:8082/cobot/stat"
PAGE_SRC = ROOT / "restore" / "CameVision-EGO-SC233HGS" / "overlay" / "ego_stereo.py"
PHONE = ROOT / "tools" / "ego_phone_link.py"
LOGO = ROOT / "tools" / "camemake-logo.png"
SO = ROOT / "build" / "libego_stereo.so"
BOOT_SH = ROOT / "tools" / "camevision-stereo.sh"
AIQ_SH = ROOT / "tools" / "camevision-aiq.sh"
WIFI_SH = ROOT / "tools" / "camevision-wifi.sh"
WPA_CONF = ROOT / "tools" / "wpa_camevision.conf"
S99 = ROOT / "tools" / "S99ego-stereo"
IQ_NAME = "sc233hgs_camevision-sc233hgs_default.json"
IQ_CANDIDATES = (
    ROOT / "tools" / "iqfiles" / "sc233hgs_camevision-sc233hgs_flicker50.json",
    ROOT / "restore" / "CameVision-EGO-SC233HGS" / "overlay" / "iqfiles" / IQ_NAME,
)


def log(msg: str) -> None:
    line = time.strftime("%Y-%m-%d %H:%M:%S ") + msg
    print(line, flush=True)
    try:
        LOG.parent.mkdir(parents=True, exist_ok=True)
        with LOG.open("a", encoding="utf-8") as f:
            f.write(line + "\n")
    except OSError:
        pass


def adb(*args: str, timeout: int = 30) -> subprocess.CompletedProcess:
    return subprocess.run([ADB, *args], capture_output=True, text=True, timeout=timeout)


def device_rows() -> list[tuple[str, str]]:
    try:
        r = adb("devices", timeout=10)
    except (subprocess.TimeoutExpired, FileNotFoundError):
        return []
    out = []
    for line in (r.stdout or "").splitlines():
        parts = line.split()
        if len(parts) >= 2 and parts[0] != "List":
            out.append((parts[0], parts[1]))
    return out


def devices() -> list[str]:
    return [serial for serial, state in device_rows() if state == "device"]


def usb_camera_present() -> bool:
    """Windows can still show the camera while ADB is stuck in connecting."""
    if sys.platform != "win32":
        return bool(device_rows())
    try:
        listed = subprocess.run(
            [
                "powershell",
                "-NoProfile",
                "-Command",
                "Get-PnpDevice -PresentOnly | Where-Object { $_.InstanceId -match 'VID_2207&PID_0006' } | Select-Object -ExpandProperty Status",
            ],
            capture_output=True,
            text=True,
            timeout=8,
        )
    except (subprocess.TimeoutExpired, FileNotFoundError):
        return False
    return "OK" in (listed.stdout or "")


_last_adb_recover = 0.0


def recover_adb() -> bool:
    """Restart a stuck ADB link. The camera can stay plugged in while the page address dies."""
    global _last_adb_recover
    now = time.monotonic()
    if now - _last_adb_recover < 20.0:
        return False
    _last_adb_recover = now
    log("ADB link stuck, restarting the local ADB server")
    try:
        adb("kill-server", timeout=15)
    except (subprocess.TimeoutExpired, FileNotFoundError):
        pass
    time.sleep(1)
    try:
        adb("start-server", timeout=20)
    except (subprocess.TimeoutExpired, FileNotFoundError):
        return False
    time.sleep(2)
    return bool(devices())


def listening(s: str, port: str = "8081") -> bool:
    for _ in range(2):
        try:
            r = adb(
                "-s",
                s,
                "shell",
                f"netstat -lnt 2>/dev/null | grep {port} || ss -lnt | grep {port}",
                timeout=8,
            )
        except (subprocess.TimeoutExpired, FileNotFoundError):
            time.sleep(0.4)
            continue
        if port in (r.stdout or ""):
            return True
        time.sleep(0.4)
    return False


def push(s: str, src: Path, dst: str, timeout: int = 20) -> subprocess.CompletedProcess:
    if not src.is_file():
        return subprocess.CompletedProcess(args=["adb", "push", str(src), dst], returncode=1)
    return adb("-s", s, "push", str(src), dst, timeout=timeout)


def deploy(s: str) -> None:
    log(f"{s} deploy overlay")
    push(s, SRC, "/userdata/ego_stereo.py")
    push(s, SYNC, "/userdata/ego_cam_sync.py")
    push(s, CAL_HTML, "/userdata/ego_calib.html")
    push(s, IMU, "/userdata/ego_imu_hud.py")
    push(s, REC, "/userdata/ego_record.py")
    push(s, MTF, "/userdata/ego_mtf.py")
    push(s, ROOT / "tools" / "iso12233.png", "/userdata/iso12233.png")
    if KMPP.is_file():
        push(s, KMPP, "/userdata/kmpp-rt52.ko", timeout=60)
    push(s, LOGO, "/userdata/camemake-logo.png")
    if SO.is_file() and SO.stat().st_size > 4000:
        push(s, SO, "/userdata/libego_stereo.so")
    push(s, BOOT_SH, "/userdata/camevision-stereo.sh")
    push(s, AIQ_SH, "/userdata/camevision-aiq.sh")
    push(s, WIFI_SH, "/userdata/camevision-wifi.sh")
    push(s, WPA_CONF, "/userdata/wpa_camevision.conf")
    push(s, S99, "/userdata/S99ego-stereo")
    push(s, ROOT / "tools" / "S11hwclock", "/userdata/S11hwclock")
    iq = next((p for p in IQ_CANDIDATES if p.is_file() and p.stat().st_size > 10000), None)
    if iq is not None:
        adb("-s", s, "shell", "mkdir -p /userdata/iqfiles")
        push(s, iq, "/userdata/iqfiles/" + IQ_NAME)
        adb(
            "-s",
            s,
            "shell",
            "mount -o remount,rw /oem 2>/dev/null; "
            "cp -f /userdata/iqfiles/" + IQ_NAME + " /oem/usr/share/iqfiles/" + IQ_NAME + "; "
            "ln -sfn " + IQ_NAME + " /oem/usr/share/iqfiles/sc233hgs_default_default.json",
        )
    adb(
        "-s",
        s,
        "shell",
        "sed -i 's/\\r$//' /userdata/ego_stereo.py /userdata/ego_cam_sync.py "
        "/userdata/ego_calib.html /userdata/ego_imu_hud.py /userdata/ego_record.py "
        "/userdata/ego_mtf.py "
        "/userdata/camevision-stereo.sh /userdata/camevision-aiq.sh "
        "/userdata/camevision-wifi.sh "
        "/userdata/wpa_camevision.conf /userdata/S99ego-stereo /userdata/S11hwclock; "
        "chmod 755 /userdata/camevision-stereo.sh /userdata/camevision-aiq.sh "
        "/userdata/camevision-wifi.sh "
        "/userdata/S99ego-stereo /userdata/S11hwclock; "
        "rm -f /userdata/uvc-webcam.on; "
        "mount -o remount,rw / 2>/dev/null; "
        "cp -f /userdata/S99ego-stereo /etc/init.d/S99ego-stereo; "
        "cp -f /userdata/S11hwclock /etc/init.d/S11hwclock; "
        "chmod 755 /etc/init.d/S99ego-stereo /etc/init.d/S11hwclock; "
        "mount -o remount,ro / 2>/dev/null",
        timeout=20,
    )
    board_sync(s)


RESTART_GAP_S = 90.0
_last_start: dict[str, float] = {}


def board_sync(s: str) -> None:
    """Pushed files sit in the page cache. An unplug before writeback leaves them all zero."""
    adb("-s", s, "shell", "sync", timeout=30)


def start_service(s: str) -> None:
    now = time.monotonic()
    if now - _last_start.get(s, -RESTART_GAP_S) < RESTART_GAP_S:
        return
    _last_start[s] = now
    log(f"{s} start camevision-stereo.sh")
    adb(
        "-s",
        s,
        "shell",
        "/bin/sh /userdata/camevision-stereo.sh >/userdata/ego-stereo-boot.log 2>&1",
        timeout=90,
    )


def forward(s: str) -> None:
    adb("-s", s, "forward", "tcp:8081", "tcp:8081")
    adb("-s", s, "forward", "tcp:8083", "tcp:8083")
    adb("-s", s, "forward", "tcp:8092", "tcp:8091")
    try:
        adb("-s", s, "reverse", "tcp:8091", "tcp:8091")
    except Exception:
        pass


def record_host_up() -> bool:
    sock = socket.socket()
    try:
        sock.settimeout(0.4)
        sock.connect(("127.0.0.1", 8093))
        return True
    except OSError:
        return False
    finally:
        sock.close()


def ensure_record_host() -> None:
    """Listen for a webpage Record click. Do not start a session."""
    if record_host_up():
        return
    flags = 0
    if os.name == "nt":
        flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    log_path = ROOT / "build" / "ego-record-host.log"
    log_path.parent.mkdir(parents=True, exist_ok=True)
    logf = open(log_path, "a", encoding="utf-8")
    env = os.environ.copy()
    env["CAMEVISION_EGO_ROOT"] = str(ROOT)
    subprocess.Popen(
        [sys.executable, str(HOST_REC)],
        cwd=str(ROOT),
        env=env,
        stdout=logf,
        stderr=subprocess.STDOUT,
        creationflags=flags,
    )
    t0 = time.time()
    while time.time() - t0 < 5 and not record_host_up():
        time.sleep(0.2)
    if record_host_up():
        log(f"record host ready, saves to {ROOT / 'My Recordings'}")
        return
    tail = ""
    try:
        lines = log_path.read_text(encoding="utf-8", errors="replace").splitlines()
        tail = " ".join(lines[-3:])
    except OSError:
        tail = ""
    log("record host did not start" + (f" {tail}" if tail else ""))


def cobot_host_up() -> bool:
    sock = socket.socket()
    try:
        sock.settimeout(0.4)
        sock.connect(("127.0.0.1", 8082))
        return True
    except OSError:
        return False
    finally:
        sock.close()


def ensure_cobot_host() -> None:
    """Keep the Hitbot/ChArUco host service up with the live camera page."""
    if cobot_host_up():
        return
    if not COBOT_SRC.is_file():
        log(f"cobot service missing {COBOT_SRC}")
        return
    flags = 0
    if os.name == "nt":
        flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    log_path = ROOT / "build" / "ego-cobot-host.log"
    log_path.parent.mkdir(parents=True, exist_ok=True)
    logf = open(log_path, "a", encoding="utf-8")
    env = os.environ.copy()
    env["CAMEVISION_EGO_ROOT"] = str(ROOT)
    subprocess.Popen(
        [sys.executable, str(COBOT_SRC)],
        cwd=str(COBOT_SRC.parent),
        env=env,
        stdout=logf,
        stderr=subprocess.STDOUT,
        creationflags=flags,
    )
    t0 = time.time()
    while time.time() - t0 < 5 and not cobot_host_up():
        time.sleep(0.2)
    if cobot_host_up():
        log(f"cobot service ready {COBOT_PAGE}")
        return
    tail = ""
    try:
        lines = log_path.read_text(encoding="utf-8", errors="replace").splitlines()
        tail = " ".join(lines[-3:])
    except OSError:
        tail = ""
    log("cobot service did not start" + (f" {tail}" if tail else ""))


def board_is_ar0235(s: str) -> bool:
    r = adb(
        "-s",
        s,
        "shell",
        "cat /proc/device-tree/i2c@21120000/ar0235@36/rockchip,camera-module-name 2>/dev/null; echo",
        timeout=15,
    )
    return "camevision-ar0235" in (r.stdout or "")


def page_has_record(s: str) -> bool:
    r = adb("-s", s, "shell", "grep -c phone-preview-eye /userdata/ego_stereo.py", timeout=15)
    count = (r.stdout or "").strip().split()
    return bool(count) and count[-1].isdigit() and int(count[-1]) > 0


def install_web_record(s: str) -> bool:
    """Put the Record button on the camera page. Does not start a recording."""
    if board_is_ar0235(s):
        return False
    if not PAGE_SRC.is_file() or page_has_record(s):
        return False
    log(f"{s} adding the webpage Record button")
    pushed = push(s, PAGE_SRC, "/userdata/ego_stereo.py", timeout=60)
    if pushed.returncode != 0:
        log(f"{s} page push failed")
        return False
    if REC.is_file():
        push(s, REC, "/userdata/ego_record.py", timeout=30)
    adb(
        "-s",
        s,
        "shell",
        "sed -i 's/\\r$//' /userdata/ego_stereo.py /userdata/ego_record.py",
        timeout=20,
    )
    board_sync(s)
    listed = adb(
        "-s",
        s,
        "shell",
        "ps | awk '/ego_stereo.py/ && !/awk/ {print $1}'",
        timeout=15,
    )
    pids = [p for p in (listed.stdout or "").split() if p.isdigit()]
    if pids:
        adb("-s", s, "shell", "kill " + " ".join(pids), timeout=15)
    time.sleep(0.6)
    adb(
        "-s",
        s,
        "shell",
        "sh /userdata/camevision-stereo.sh >/userdata/ego-stereo-boot.log 2>&1",
        timeout=90,
    )
    return True


def local_http(path: str, timeout: float = 0.8) -> tuple[int, bytes]:
    sock = socket.socket()
    try:
        sock.settimeout(timeout)
        sock.connect(("127.0.0.1", 8081))
        sock.sendall(f"GET {path} HTTP/1.0\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n".encode())
        data = b""
        while len(data) < 65536:
            chunk = sock.recv(4096)
            if not chunk:
                break
            data += chunk
        head, _, body = data.partition(b"\r\n\r\n")
        parts = head.split(b"\r\n", 1)[0].split()
        code = int(parts[1]) if len(parts) > 1 and parts[1].isdigit() else 0
        return code, body
    except OSError:
        return 0, b""
    finally:
        sock.close()


def local_page_up() -> bool:
    code, _ = local_http("/stat")
    return code == 200


def picture_ready() -> bool:
    code, body = local_http("/snap0", 1.2)
    return code == 200 and body[:2] == b"\xff\xd8"


def wait_local_page(s: str, seconds: float = 25) -> bool:
    """Forward until this PC can read the live page. Do not open the browser before that."""
    t0 = time.time()
    ready_since = 0.0
    while time.time() - t0 < seconds:
        forward(s)
        if picture_ready():
            return True
        if local_page_up():
            if ready_since == 0.0:
                ready_since = time.time()
            elif time.time() - ready_since >= 8:
                return True
        else:
            ready_since = 0.0
        time.sleep(0.5)
    return local_page_up()


def phone_link_current(s: str) -> bool:
    r = adb("-s", s, "shell", "grep -c phone-preview-eye /userdata/ego_phone_link.py", timeout=15)
    count = (r.stdout or "").strip().split()
    return bool(count) and count[-1].isdigit() and int(count[-1]) > 0


def install_phone_link(s: str) -> None:
    """Update the phone USB sender. Does not start a recording or rebind USB."""
    if board_is_ar0235(s):
        return
    if not PHONE.is_file() or phone_link_current(s):
        return
    log(f"{s} updating the phone link")
    pushed = push(s, PHONE, "/userdata/ego_phone_link.py", timeout=30)
    if pushed.returncode != 0:
        log(f"{s} phone link push failed")
        return
    adb("-s", s, "shell", "sed -i 's/\\r$//' /userdata/ego_phone_link.py", timeout=15)
    board_sync(s)
    listed = adb(
        "-s",
        s,
        "shell",
        "ps | awk '/ego_phone_link.py/ && !/awk/ {print $1}'",
        timeout=15,
    )
    pids = [p for p in (listed.stdout or "").split() if p.isdigit()]
    if pids:
        adb("-s", s, "shell", "kill " + " ".join(pids), timeout=15)
        time.sleep(0.4)
    adb(
        "-s",
        s,
        "shell",
        "setsid /usr/bin/python3 /userdata/ego_phone_link.py ffs >>/userdata/ego-phone-usb.log 2>&1 &",
        timeout=15,
    )


def on_connect(s: str, open_page: bool) -> bool:
    try:
        forward(s)
        ensure_record_host()
        log(f"{s} record host is idle until Record is clicked")
        ensure_cobot_host()
        updated = install_web_record(s)
        install_phone_link(s)
        if updated or not listening(s):
            if not updated:
                log(f"{s} starting the live page on the board")
                start_service(s)
        if open_page and wait_local_page(s):
            log(f"{s} page {PAGE}")
            webbrowser.open(PAGE)
            return True
        log(f"{s} live page not answering on this PC yet")
        return False
    except subprocess.TimeoutExpired:
        log(f"{s} adb timeout")
    except Exception as e:
        log(f"{s} {type(e).__name__}: {e}")
    return False


def install_windows() -> int:
    startup = Path(os.environ["APPDATA"]) / "Microsoft" / "Windows" / "Start Menu" / "Programs" / "Startup"
    startup.mkdir(parents=True, exist_ok=True)
    vbs = startup / "CameVision-Ego-autostart.vbs"
    cmd = ROOT / "tools" / "cv_ego_autostart-hidden.cmd"
    py = sys.executable
    script = str(ROOT / "tools" / "cv_ego_autostart.py")
    # The package folder can contain Chinese characters. ASCII cannot store that path.
    cmd.write_text(
        "@echo off\r\n"
        "chcp 65001 >nul\r\n"
        f'start "" /min "{py}" "{script}" --daemon\r\n',
        encoding="utf-8-sig",
    )
    vbs.write_text(
        'Set sh = CreateObject("WScript.Shell")\r\n'
        f'sh.Run """{py}"" ""{script}"" --daemon", 0, False\r\n',
        encoding="utf-16",
    )
    log(f"installed logon helper {vbs}")
    subprocess.Popen(["wscript.exe", str(vbs)], cwd=str(ROOT), close_fds=True)
    return 0


def install_linux() -> int:
    desktop_dir = Path.home() / ".config" / "autostart"
    desktop_dir.mkdir(parents=True, exist_ok=True)
    desktop = desktop_dir / "camevision-ego.desktop"
    py = sys.executable
    script = ROOT / "tools" / "cv_ego_autostart.py"
    desktop.write_text(
        "[Desktop Entry]\n"
        "Type=Application\n"
        "Name=CameVision Ego\n"
        f'Exec="{py}" "{script}" --daemon\n'
        "X-GNOME-Autostart-enabled=true\n",
        encoding="utf-8",
    )
    os.chmod(desktop, 0o644)
    log(f"installed desktop autostart {desktop}")
    subprocess.Popen(
        [py, str(script), "--daemon"],
        cwd=str(ROOT),
        start_new_session=True,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    return 0


def stop_previous_installs() -> None:
    """Stop CameVision programs left by an older folder.

    The logon file starts them again, so End task does not keep them gone.
    """
    me = os.getpid()
    parent = os.getppid()
    if sys.platform == "win32":
        startup = Path(os.environ.get("APPDATA", "")) / "Microsoft" / "Windows" / "Start Menu" / "Programs" / "Startup"
        if startup.is_dir():
            for pattern in ("CameVision*.vbs", "CameVision*.cmd", "camevision*.vbs", "camevision*.cmd"):
                for path in startup.glob(pattern):
                    path.unlink(missing_ok=True)
                    log(f"removed {path}")
        script = (
            "Get-CimInstance Win32_Process | "
            "Where-Object { $_.CommandLine -and $_.CommandLine -match "
            "'cv_ego_autostart\\.py|cv_ego_studio\\.py|cv_ego_record_host\\.py|CameVision-Ego-autostart' } | "
            "ForEach-Object { $_.ProcessId }"
        )
        listed = subprocess.run(
            ["powershell", "-NoProfile", "-Command", script],
            capture_output=True,
            text=True,
            timeout=40,
        )
        pids = []
        for line in (listed.stdout or "").split():
            if line.isdigit():
                pid = int(line)
                if pid not in (me, parent) and pid not in pids:
                    pids.append(pid)
        for pid in pids:
            log(f"stopping previous package {pid}")
            subprocess.run(
                ["taskkill", "/F", "/T", "/PID", str(pid)],
                capture_output=True,
                timeout=20,
            )
        return
    desktop = Path.home() / ".config" / "autostart" / "camevision-ego.desktop"
    if desktop.is_file():
        desktop.unlink()
        log(f"removed {desktop}")
    listed = subprocess.run(["ps", "-eo", "pid,args"], capture_output=True, text=True, timeout=15)
    for line in (listed.stdout or "").splitlines():
        parts = line.split(None, 1)
        if len(parts) != 2 or not parts[0].isdigit():
            continue
        pid = int(parts[0])
        if pid in (me, parent):
            continue
        if "cv_ego_autostart.py" in parts[1] or "cv_ego_studio.py" in parts[1] or "cv_ego_record_host.py" in parts[1]:
            log(f"stopping previous package {pid}")
            try:
                os.kill(pid, 15)
            except OSError:
                pass


def install() -> int:
    log("removing previous CameVision package")
    stop_previous_installs()
    if sys.platform == "win32":
        rc = install_windows()
    else:
        rc = install_linux()
    log("USB stays ADB. Plug the board and the page opens by itself.")
    return rc


LOCK_PORT = 8099
_lock_sock: socket.socket | None = None


def _lock_held() -> bool:
    sock = socket.socket()
    try:
        sock.settimeout(0.4)
        sock.connect(("127.0.0.1", LOCK_PORT))
        return True
    except OSError:
        return False
    finally:
        sock.close()


def _take_lock() -> bool:
    """One watcher per computer, across every package folder."""
    global _lock_sock
    sock = socket.socket()
    try:
        sock.bind(("127.0.0.1", LOCK_PORT))
        sock.listen(1)
    except OSError:
        sock.close()
        return False
    _lock_sock = sock
    return True


def already_running() -> bool:
    if _lock_held():
        return True
    if not PIDF.is_file():
        return False
    try:
        pid = int(PIDF.read_text(encoding="ascii").strip())
    except ValueError:
        return False
    if pid == os.getpid():
        return False
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def daemon() -> int:
    if not _take_lock():
        log("another watcher is running on this computer")
        return 0
    PIDF.parent.mkdir(parents=True, exist_ok=True)
    PIDF.write_text(str(os.getpid()), encoding="ascii")
    log("watching for Ego ADB")
    armed: set[str] = set()
    shown: set[str] = set()
    stuck_since = 0.0
    while True:
        rows = device_rows()
        now = {serial for serial, state in rows if state == "device"}
        stuck = (not now) and (
            any(state in ("connecting", "offline", "unauthorized") for _serial, state in rows)
            or usb_camera_present()
        )
        if stuck:
            if stuck_since == 0.0:
                stuck_since = time.monotonic()
            elif time.monotonic() - stuck_since >= 6.0:
                recover_adb()
                stuck_since = 0.0
                now = set(devices())
        else:
            stuck_since = 0.0
        for s in now - armed:
            log(f"{s} connected")
            if on_connect(s, open_page=True):
                shown.add(s)
            armed.add(s)
        for s in now & armed:
            try:
                forward(s)
                if not record_host_up():
                    ensure_record_host()
                if not cobot_host_up():
                    ensure_cobot_host()
                if s not in shown and local_page_up():
                    log(f"{s} page {PAGE}")
                    webbrowser.open(PAGE)
                    shown.add(s)
                if not local_page_up() and not listening(s):
                    log(f"{s} :8081 dropped, restarting")
                    start_service(s)
                    forward(s)
            except Exception as e:
                log(f"{s} keep {e}")
        armed &= now
        shown &= now
        time.sleep(2)


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--install", action="store_true", help="install logon / desktop autostart")
    p.add_argument("--daemon", action="store_true", help="run the USB watcher loop")
    p.add_argument("--once", action="store_true", help="deploy/forward once and exit")
    args = p.parse_args()
    if args.install:
        return install()
    if args.once:
        found = devices()
        if not found:
            raise SystemExit("no ADB")
        for s in found:
            on_connect(s, open_page=True)
        return 0
    return daemon()


if __name__ == "__main__":
    raise SystemExit(main())
