#!/usr/bin/env python3
"""CameVision Ego stereo: live color + depth overlay + IMU. Depth stays on the NPU."""
from __future__ import annotations

import ctypes
import fcntl
import json
import math
import mmap
import os
import queue
import re
import select
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from urllib.parse import unquote_plus

try:
    import resource
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
except Exception:
    pass

for _p in ("/userdata/pylib", "/userdata", os.path.dirname(os.path.abspath(__file__))):
    if _p and os.path.isdir(_p) and _p not in sys.path:
        sys.path.insert(0, _p)
from ctypes import (
    CDLL,
    POINTER,
    byref,
    c_int,
    c_ubyte,
    c_ulong,
    c_void_p,
    cast,
    string_at,
)

CAM_W, CAM_H = 1920, 1200
if CAM_W != 1920 or CAM_H != 1200:
    raise SystemExit("SC233HGS kit is 1920x1200 — refusing other geometry")
CAM_FRAME = CAM_W * CAM_H * 3 // 2
LIVE_JPG = "/tmp/camevision-live.jpg"
UVC_PERIOD = 1.0 / 15.0
W, H = 640, 400
FRAME = W * H * 3 // 2
YSIZE = W * H
VIEW_W, VIEW_H = CAM_W, CAM_H
VIEW_FRAME = CAM_FRAME
LIVE_W, LIVE_H = CAM_W // 3, CAM_H // 3
PORT = 8081
CAM0, CAM1 = "/dev/video24", "/dev/video32"
# Page left is CAM1 / video32 / IMU1. Page right is CAM0 / video24 / IMU0.
LEFT_KEY, RIGHT_KEY = "cam0", "cam1"
LIB = "/userdata/libego_stereo.so"
TJ = "/oem/usr/lib/libturbojpeg.so"
CALIB_PATH = "/userdata/ego_calib.json"
CAL_HTML = "/userdata/ego_calib.html"
LOGO_PATH = "/userdata/camemake-logo.png"
BASELINE_MM = 75.0
DISTANCE_MM = 1000.0

# Fine grid is 640x400 (3 sensor pixels per match cell). At f=1260 px that
# is ~8 cells across 1 cm at 0.5 m, which is what makes a hand readable.
# SGBM stays on 160x100; two refine stages recover the rest.
CAP_FPS = 30
# Each eye previews at the sensor trigger rate. Recordings stay 1920x1200.
PREVIEW_FPS = 30
COLOR_PERIOD = 1.0 / PREVIEW_FPS
BW_FAST, BH_FAST, ND_FAST, TH_FAST = 640, 400, 96, 40
BW_SLOW, BH_SLOW, ND_SLOW, TH_SLOW = 320, 200, 32, 40
XW, XH = CAM_W, CAM_H
XFRAME = CAM_FRAME
MID_W, MID_H = 640, 400

NATIVE = None
BW = BW_FAST
BH = BH_FAST
ND = ND_FAST
TH = TH_FAST
_CV_BM = None


def _jet_rgb(i: int):
    x = i / 255.0
    r = max(0.0, min(1.0, 1.5 - abs(4.0 * x - 3.0)))
    g = max(0.0, min(1.0, 1.5 - abs(4.0 * x - 2.0)))
    b = max(0.0, min(1.0, 1.5 - abs(4.0 * x - 1.0)))
    return int(r * 255), int(g * 255), int(b * 255)


def _lut_yuv():
    yuv = []
    for i in range(256):
        r, g, b = _jet_rgb(i)
        y = (66 * r + 129 * g + 25 * b + 128) >> 8
        u = ((-38 * r - 74 * g + 112 * b + 128) >> 8) + 128
        v = ((112 * r - 94 * g - 18 * b + 128) >> 8) + 128
        yuv.append((max(0, min(255, y)), max(0, min(255, u)), max(0, min(255, v))))
    return yuv


def _yuv_of(rgb):
    out = []
    for r, g, b in rgb:
        y = (66 * r + 129 * g + 25 * b + 128) >> 8
        u = ((-38 * r - 74 * g + 112 * b + 128) >> 8) + 128
        v = ((112 * r - 94 * g - 18 * b + 128) >> 8) + 128
        out.append((max(0, min(255, y)), max(0, min(255, u)), max(0, min(255, v))))
    return out


def _heat_rgb(i: int):
    x = i / 255.0
    if x < 0.33:
        t = x / 0.33
        return int(t * 180), 0, 0
    if x < 0.66:
        t = (x - 0.33) / 0.33
        return 180 + int(t * 75), int(t * 220), 0
    t = (x - 0.66) / 0.34
    return 255, 220 + int(t * 35), int(t * 255)


LUT = _lut_yuv()
_DEPTH_LUTS = {
    "jet": LUT,
    "gray": [(i, 128, 128) for i in range(256)],
    "heat": _yuv_of([_heat_rgb(i) for i in range(256)]),
    "white": [(255 - i, 128, 128) for i in range(256)],
}


def _load_native():
    global NATIVE
    if not os.path.exists(LIB):
        return
    lib = CDLL(LIB)
    lib.ego_y_down.argtypes = [
        POINTER(c_ubyte), c_int, c_int, POINTER(c_ubyte), c_int, c_int
    ]
    lib.ego_stereo_bm.argtypes = [
        POINTER(c_ubyte), POINTER(c_ubyte), POINTER(c_ubyte),
        c_int, c_int, c_int, c_int,
    ]
    lib.ego_paint_nv12.argtypes = [
        POINTER(c_ubyte), c_int, c_int, POINTER(c_ubyte), c_int, c_int,
        POINTER(c_ubyte), POINTER(c_ubyte), POINTER(c_ubyte), c_int,
    ]
    lib.ego_render_xyz.argtypes = [
        POINTER(c_ubyte), c_int, c_int, POINTER(c_ubyte), c_int, c_int,
        POINTER(c_ubyte), POINTER(c_ubyte), POINTER(c_ubyte), c_int,
    ]
    NATIVE = lib


_load_native()
SCALE = max(1, 255 // ND)
LUT_Y = (c_ubyte * ND)(*[LUT[min(255, d * SCALE)][0] for d in range(ND)])
LUT_U = (c_ubyte * ND)(*[LUT[min(255, d * SCALE)][1] for d in range(ND)])
LUT_V = (c_ubyte * ND)(*[LUT[min(255, d * SCALE)][2] for d in range(ND)])

PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><title>Camemake | CameVision Ego</title>
<link rel="icon" href="/brand.png">
<style>
 :root{--came:#1a6f7c;--pink:#e84b8a;--bg:#f4efe8;--ink:#222;--muted:#5c5c5c;--line:#e4ddd4}
 html,body{margin:0;height:100%;background:var(--bg);color:var(--ink);
  font-family:"Segoe UI","Microsoft YaHei","PingFang SC",Helvetica Neue,Arial,sans-serif;
  overflow:hidden;display:flex;flex-direction:column}
 .brand{display:flex;flex-direction:column;gap:8px;padding:12px 22px 10px;
  background:#fff;border-bottom:1px solid var(--line)}
 .brandtop,.brandbar{display:flex;align-items:center;gap:12px;min-width:0}
 .plate{background:transparent;padding:0;flex:none}
 .plate img{height:28px;width:auto;display:block}
 .titles{display:flex;flex-direction:column;line-height:1.15;flex:none}
 .titles b{font-size:18px;font-weight:800;color:#1a1a1a;white-space:nowrap}
 .titles span{font-size:12px;color:var(--came);white-space:nowrap}
 .brand a{color:#fff;background:var(--pink);text-decoration:none;
  padding:8px 14px;border-radius:8px;font-size:14px;font-weight:700;white-space:nowrap}
 .clock{margin-left:auto;display:flex;flex-direction:column;align-items:flex-end;line-height:1.15;flex:none}
 .clock b{font-size:18px;font-weight:800;font-variant-numeric:tabular-nums;white-space:nowrap}
 .clock span{font-size:12px;color:var(--came);font-weight:700;white-space:nowrap}
 .langpick{border:1px solid var(--line);border-radius:8px;background:#fff;color:var(--ink);flex:none;
  padding:7px 10px;font:700 14px "Segoe UI","Microsoft YaHei","PingFang SC",sans-serif}
 .tnote{background:#fff;border:1px solid var(--line);border-radius:12px;padding:14px 16px}
 .tnote h3{margin:14px 0 6px;font-size:13px;color:var(--came);font-weight:800}
 .tnote h3:first-child{margin-top:0}
 .tnote p{margin:0 0 8px;font-size:14px;line-height:1.45}
 .tnote pre{margin:0 0 8px;background:#f7f4ef;border-radius:8px;padding:10px 12px;
  font:13px Consolas,monospace;white-space:pre-wrap}
 .views{display:flex;flex:none;background:#f4efe8;border:1px solid var(--line);border-radius:10px;padding:3px;gap:2px}
 .views button{border:0;background:transparent;color:var(--muted);border-radius:8px;padding:8px 14px;
  font:700 14px "Segoe UI","Microsoft YaHei","PingFang SC",sans-serif;cursor:pointer;white-space:nowrap}
 .views button.on{background:var(--came);color:#fff}
 .acts{display:flex;align-items:center;gap:8px;flex:none;margin-left:auto}
 .brand button.rec{color:#fff;background:var(--came);border:0;
  padding:8px 14px;border-radius:8px;font-size:14px;font-weight:700;cursor:pointer;white-space:nowrap}
 .brand button.rec.on{background:#c0392b}
 .brand button.rec:disabled{background:#d9d3cb;color:#8a8178;cursor:default}
 .brand button.rec.wait,.brand button.rec.wait:disabled{background:#c47b12;color:#fff;cursor:wait;
  animation:sdwait 1s steps(2,end) infinite}
 @keyframes sdwait{50%{opacity:.45}}
 .brand #recmsg{flex:1;min-width:0;font-size:12px;color:var(--muted);line-height:1.3;
  white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
 .stage{flex:1;min-height:0;padding:10px 12px 12px;box-sizing:border-box}
 .vtabs{display:flex;gap:8px;padding:0 22px 8px}
 .vtabs button{border:0;border-radius:8px;padding:8px 14px;font-weight:700;cursor:pointer;background:#fff;color:#1a1a1a;border:1px solid var(--line)}
 .vtabs button.on{background:var(--came);color:#fff;border-color:var(--came)}
 .panel{display:grid;grid-template-columns:minmax(280px,1.25fr) minmax(220px,.8fr) minmax(320px,1.15fr);gap:10px;padding:10px 22px 8px}
 .panel section{background:#fff;border:1px solid var(--line);border-radius:12px;padding:8px 12px 10px;min-width:0}
 .panel h3{margin:0 0 8px;font-size:11px;font-weight:800;letter-spacing:.08em;text-transform:uppercase;color:var(--came)}
 .panel .row{display:grid;grid-template-columns:108px minmax(0,1fr) 78px;align-items:center;gap:8px;font-size:12px;font-weight:700;color:var(--muted)}
 .panel .row b{text-align:right;color:#1a1a1a;font-variant-numeric:tabular-nums}
 .panel input[type=range]{width:100%;height:22px;margin:0;accent-color:var(--came)}
 .panel .isof{color:#1a1a1a;font-weight:600}
 .panel .line{display:flex;flex-wrap:wrap;gap:8px 10px;align-items:center;margin-top:8px;font-size:12px;font-weight:700;color:var(--muted)}
 .panel .line label{display:flex;gap:6px;align-items:center}
 .wifiip{color:var(--muted);font-size:12px;font-weight:650;margin:6px 0 0}
 .panel select,.panel input[type=text],.panel input[type=password]{font:12px "Segoe UI","Microsoft YaHei","PingFang SC",sans-serif;border:1px solid var(--line);border-radius:6px;padding:4px 6px;background:#fff;color:var(--ink)}
 .panel input[type=text],.panel input[type=password]{width:112px}
 .panel #wnets{width:132px}
 .panel button{border:0;border-radius:8px;padding:6px 10px;font-weight:700;background:var(--came);color:#fff;cursor:pointer}
 .panel button.ghost{background:#fff;color:#1a1a1a;border:1px solid var(--line)}
 .panel button.q{width:16px;height:16px;min-width:16px;padding:0;border-radius:50%;background:#fff;color:var(--came);border:1px solid var(--line);font:700 11px/14px "Segoe UI","Microsoft YaHei","PingFang SC",sans-serif}
 .panel button.q.on{background:var(--came);color:#fff}
 .panel .lab{display:flex;align-items:center;gap:4px;min-width:0}
 #qnote{position:fixed;z-index:30;max-width:280px;background:#fff;border:1px solid var(--line);border-radius:10px;padding:10px 12px;font-size:13px;font-weight:600;line-height:1.4;color:#1a1a1a;box-shadow:0 8px 24px rgba(0,0,0,.12)}
 #qnote[hidden]{display:none}
 .panel #dopts[hidden]{display:none !important}
 .dwarn{display:none;position:absolute;left:12px;right:12px;bottom:12px;z-index:6;align-items:center;gap:12px;background:rgba(255,255,255,.94);color:#222;border-radius:10px;padding:10px 14px;font-size:14px;font-weight:700}
 .stage.depth .dwarn{display:flex}
 .dwarn[hidden]{display:none !important}
 .dwarn a{color:#fff;background:var(--pink);text-decoration:none;border-radius:8px;padding:8px 12px;white-space:nowrap}
 .dwarn button{margin-left:auto;border:0;background:transparent;color:var(--muted);font:700 13px "Segoe UI","Microsoft YaHei","PingFang SC",sans-serif;cursor:pointer;padding:8px 4px}
 @media(max-width:1100px){.panel{grid-template-columns:1fr}}
 .stage.cams .bot{display:none}
 .stage.cams .top{height:100%}
 .stage.depth .top{display:none}
 .stage.depth .bot{height:100%;margin-top:0}
 .top{display:flex;height:58%;gap:10px}
 .pane{flex:1;position:relative;min-width:0;background:#111;border-radius:10px;overflow:hidden}
 .bot{position:relative;background:#111;border-radius:10px;overflow:hidden}
 .pane img.v,.bot img.v,.pane canvas.v,.bot canvas.v{width:100%;height:100%;object-fit:contain;object-position:center;
  display:block;background:#111}
 .hud{position:absolute;left:10px;top:10px;background:rgba(255,255,255,.88);color:#222;padding:8px 10px;
      border-radius:8px;font:12px Consolas,monospace;white-space:pre;box-shadow:0 1px 4px rgba(0,0,0,.12)}
 .health{position:fixed;inset:0;z-index:30;background:rgba(26,22,18,.42);
  display:flex;align-items:flex-start;justify-content:center;overflow:auto}
 .health[hidden]{display:none}
 .hsheet{background:var(--bg);margin:22px auto 28px;width:min(940px,calc(100% - 24px));
  border-radius:16px;box-shadow:0 16px 50px rgba(0,0,0,.22);padding:18px 18px 20px;box-sizing:border-box}
 .hhead{display:flex;align-items:flex-start;gap:12px}
 .hhead h2{margin:0;font-size:22px;font-weight:800;color:#1a1a1a}
 .hhead p{margin:3px 0 0;color:var(--came);font-size:13px;font-weight:700}
 .hactions{margin-left:auto;display:flex;gap:8px;flex:none}
 .hactions button{color:#fff;background:var(--came);border:0;padding:8px 16px;border-radius:8px;
  font-size:14px;font-weight:700;cursor:pointer}
 .hactions button.off{background:#fff;color:var(--ink);border:1px solid var(--line)}
 .hsum{display:flex;gap:12px;align-items:center;background:#fff;border:1px solid var(--line);
  border-radius:12px;padding:12px 14px;margin:14px 0 12px}
 .hsum b{font-size:18px;font-weight:800}
 .hsum span{color:var(--muted);font-size:13px}
 .hsum .pill{margin-left:auto;border-radius:999px;padding:5px 12px;font-weight:800;font-size:12px;
  letter-spacing:.04em;color:#fff;background:#c9b8a4}
 .hsum .pill.ok{background:var(--came)}
 .hsum .pill.bad{background:var(--pink)}
 .hgrid{display:grid;grid-template-columns:1fr 1fr;gap:10px}
 .hcard{background:#fff;border:1px solid var(--line);border-radius:12px;padding:12px 14px 8px}
 .hcard h3{margin:0;font-size:11px;color:var(--muted);font-weight:700;letter-spacing:.08em;text-transform:uppercase}
 .hcard .spd{margin:6px 0 0;font-size:26px;font-weight:800;color:#1a1a1a;line-height:1.05}
 .hcard .hint{color:var(--came);font-size:12px;font-weight:700;min-height:16px;margin-top:2px}
 .hcard.bad .spd{color:var(--pink)}
 .hcard.wait .spd{color:#b3a394;font-size:18px;padding-top:6px}
 .hcard table{width:100%;border-collapse:collapse;margin-top:8px}
 .hcard td{font-size:12px;padding:4px 0;border-top:1px solid var(--line);vertical-align:top}
 .hcard td.k{color:var(--muted);width:42%;padding-right:8px}
 .hcard td.v{color:#222;font-weight:650;word-break:break-word}
 @media(max-width:760px){.hgrid{grid-template-columns:1fr}}
</style></head><body>
<div class="brand">
 <div class="brandtop">
  <div class="plate"><img src="/brand.png" alt="Camemake"></div>
  <div class="titles"><b>CameVision Ego</b><span data-k="subtitle">Camemake stereo &middot; SC233HGS &middot; 1920&times;1200</span></div>
  <div class="clock"><b id="clocktime">--:--:--</b><span id="clockzone">China UTC+8</span></div>
  <select id="langpick" class="langpick" aria-label="Language"><option value="en">English</option><option value="zh">中文</option></select>
 </div>
 <div class="brandbar">
  <div class="views"><button id="camtab" class="on" type="button" data-k="cameras">Cameras</button><button id="deptab" type="button" data-k="depth">Depth</button></div>
  <span id="recmsg">Checking the PC recorder...</span>
  <div class="acts">
   <a href="/cal" data-k="calibrate">Calibrate</a>
   <button class="rec" id="healthbtn" type="button" data-k="health">Health</button>
   <button class="rec" id="sdrec" type="button" disabled>SD Record</button>
   <button class="rec" id="rec" type="button" data-ego-web-record-2="1">Record</button>
  </div>
 </div>
</div>
<div class="panel">
 <section>
  <h3 data-k="picture">Picture</h3>
  <div class="line"><button id="aeauto" type="button" data-k="autoexp">Auto exposure</button><button type="button" class="q" data-q="qauto">?</button></div>
  <div class="row"><div class="lab"><span data-k="exposure">Exposure</span><button type="button" class="q" data-q="qex">?</button></div><input id="ex" type="range" min="0.1" max="33" step="0.1" value="10"><b id="exv">--</b></div>
  <div class="row"><div class="lab"><span data-k="again">Analog gain</span><button type="button" class="q" data-q="qag">?</button></div><input id="ag" type="range" min="0" max="5.754" step="0.01" value="0"><b id="agv">--</b></div>
  <div class="row"><div class="lab"><span data-k="dgain">Digital gain</span><button type="button" class="q" data-q="qdg">?</button></div><input id="dg" type="range" min="0" max="4.989" step="0.01" value="0"><b id="dgv">--</b></div>
  <div class="row"><div class="lab"><span>ISO</span><button type="button" class="q" data-q="qiso">?</button></div><span class="isof" data-k="isof">analog × digital × 50</span><b id="isov">--</b></div>
  <div class="line">
   <label><span data-k="light">Light</span><button type="button" class="q" data-q="qlight">?</button> <select id="lightsel"><option value="50">50 Hz</option><option value="60">60 Hz</option></select></label>
   <label>IMU<button type="button" class="q" data-q="qimu">?</button> <select id="imu"><option>120</option><option>240</option><option selected>480</option></select></label>
   <label>HDR<button type="button" class="q" data-q="qhdr">?</button> <select id="hdr"><option value="0">Off</option><option value="1">HDR</option></select></label>
  </div>
 </section>
 <section>
  <h3 data-k="take">View</h3>
  <div class="line">
   <label><span data-k="fps">FPS</span><button type="button" class="q" data-q="qfps">?</button> <select id="fps"><option>15</option><option>24</option><option selected>30</option><option>60</option></select></label>
   <label><span data-k="size">Size</span><button type="button" class="q" data-q="qsize">?</button> <select id="res"><option selected>1920x1200</option><option>1280x800</option><option>960x600</option></select></label>
   <label><span data-k="turn">Turn</span><button type="button" class="q" data-q="qturn">?</button> <select id="rot"><option>0</option><option>90</option><option selected>180</option><option>270</option></select></label>
   <label><span data-k="eyes">Eyes</span><button type="button" class="q" data-q="qswap">?</button> <button id="swapeyes" type="button" data-k="swap">Swap</button></label>
  </div>
  <div class="line" id="dopts" hidden>
   <label><span data-k="dfps">Depth FPS</span><button type="button" class="q" data-q="qdfps">?</button> <select id="dfps"><option>10</option><option>15</option><option selected>20</option></select></label>
   <label><span data-k="dcolor">Color</span><button type="button" class="q" data-q="qdcolor">?</button> <select id="dcolor"><option value="jet">Jet</option><option value="gray">Gray</option><option value="heat">Heat</option><option value="white">White</option></select></label>
   <label><span data-k="dacc">Accuracy</span><button type="button" class="q" data-q="qdacc">?</button> <select id="dacc"><option value="fast">Fast</option><option value="mid">Balanced</option><option value="fine">Fine</option></select></label>
   <label><span data-k="dres">Resolution</span><button type="button" class="q" data-q="qdres">?</button> <select id="dres"><option selected>1920x1200</option><option>1280x800</option><option>960x600</option></select></label>
   <label><input id="dwarnon" type="checkbox" checked> <span data-k="dwarnopt">Warning</span><button type="button" class="q" data-q="qdwarn">?</button></label>
  </div>
 </section>
 <section>
  <h3 data-k="link">Link</h3>
  <div class="line">
   <label>Wi-Fi<button type="button" class="q" data-q="qwifi">?</button> <input id="wssid" data-ph="phnet" placeholder="Network"></label>
   <button id="wsearch" type="button">Search</button>
   <select id="wnets"><option value="">Networks</option></select>
   <button type="button" class="q" data-q="qpass">?</button>
   <input id="wpsk" data-ph="phpass" type="password" placeholder="Password">
   <button id="wapply" type="button" data-k="apply">Apply</button>
  </div>
  <p id="wifiip" class="wifiip"></p>
  <div class="line">
   <label><input id="drtsp" type="checkbox"> <span data-k="drtsp">Depth webcam (beta)</span><button type="button" class="q" data-q="qdrtsp">?</button></label>
  </div>
  <div class="line">
   <label>BLE<button type="button" class="q" data-q="qble">?</button> <input id="blename" data-ph="phname" placeholder="Name" value="CameVision"></label>
   <label><input id="bleon" type="checkbox"> <span data-k="on">On</span><button type="button" class="q" data-q="qbleon">?</button></label>
  </div>
 </section>
</div>
<div class="stage cams" id="stage">
<div class="top">
 <div class="pane"><img class="v" id="imgL" alt=""><div class="hud" id="h0">LEFT CAM1 IMU1</div></div>
 <div class="pane"><img class="v" id="imgR" alt=""><div class="hud" id="h1">RIGHT CAM0 IMU0</div></div>
</div>
<div class="bot"><img class="v" id="imgD" alt=""><div class="hud" id="hz">3D depth</div><div class="dwarn" id="dwarn"><span data-k="dwarn">Calibrate the cameras before trusting this depth.</span><a href="/cal" data-k="calibrate">Calibrate</a><button id="dwarnhide" type="button" data-k="hide">Hide</button></div></div>
</div>
<div class="health" id="timebox" hidden>
 <div class="hsheet">
  <div class="hhead">
   <div><h2>Clock</h2><p id="timenow">China time, UTC+8</p></div>
   <div class="hactions"><button id="timeclose" class="off" type="button">Close</button></div>
  </div>
  <div class="tnote">
   <h3>Configuration</h3>
   <p>The camera reads one line from <b>/userdata/ego-time.conf</b>. China is already set.</p>
   <pre>TZ=UTC-8</pre>
   <h3>Code</h3>
   <p>ego_time.load_tz() reads that file. The start script exports it, and the demo clock calls time.tzset() before it stamps each eye.</p>
   <pre>export TZ=UTC-8
python3 -c "import ego_time; ego_time.load_tz()"</pre>
   <p>The sign is inverted. UTC-8 means the clock is 8 hours ahead of UTC. UTC-0 is UTC. UTC-9 is Japan. UTC+5 is US Eastern in winter. Save the file, then restart the live page.</p>
  </div>
 </div>
</div>
<div class="health" id="health" hidden>
 <div class="hsheet">
  <div class="hhead">
   <div><h2 data-k="healthTitle">Health check</h2><p data-k="healthSub">CameVision Ego &middot; every component, with its speed</p></div>
   <div class="hactions">
    <button id="healthrun" type="button" data-k="run">Run</button>
    <button id="healthclose" class="off" type="button" data-k="close">Close</button>
   </div>
  </div>
  <div class="hsum"><b id="hsumtitle" data-k="ready">Ready</b><span id="hsumtext" data-k="healthIntro">Run the check. The lamp walks every color while it measures.</span><div class="pill" id="hsumpill" data-k="idle">IDLE</div></div>
  <div class="hgrid" id="hgrid"></div>
 </div>
</div>
<script>
var LANG="en";
var EN={
 subtitle:"Camemake stereo · SC233HGS · 1920×1200",
 china:"China UTC+8", cameras:"Cameras", depth:"Depth", calibrate:"Calibrate", health:"Health",
 sdrecord:"SD Record", record:"Record", stop:"Stop", checking:"Checking the PC recorder...",
 picture:"Picture", take:"View", link:"Link",
 exposure:"Exposure", gain:"Gain", again:"Analog gain", dgain:"Digital gain", isof:"analog × digital × 50", left:"Left", right:"Right", light:"Light", auto:"Auto", autoexp:"Auto exposure", off:"Off", dfps:"Depth FPS", dcolor:"Color", dacc:"Accuracy", dres:"Resolution",
 dwarn:"Calibrate the cameras before trusting this depth.", dwarnopt:"Warning", hide:"Hide",
 djet:"Jet", dgray:"Gray", dheat:"Heat", dwhite:"White",
 dfast:"Fast", dmid:"Balanced", dfine:"Fine",
 fps:"FPS", size:"Size", turn:"Turn", eyes:"Eyes", swap:"Swap", search:"Search", apply:"Apply", on:"On",
 networks:"Networks", none:"None found", phnet:"Network", phpass:"Password", phname:"Name",
 sideL:"LEFT", sideR:"RIGHT", hudCam0:"CAM0  IMU0", hudCam1:"CAM1  IMU1", noimu:"no imu",
 healthTitle:"Health check", healthSub:"CameVision Ego · every component, with its speed",
 run:"Run", close:"Close", ready:"Ready", healthIntro:"Run the check. The lamp walks every color while it measures.",
 idle:"IDLE", measuring:"Measuring", timedout:"timed out", error:"error",
    board:"Board", usb:"USB", trigger:"Trigger", imu:"IMU", wifi:"Wi-Fi", ble:"Bluetooth", emmc:"eMMC", sd:"microSD", encoder:"Encoder", led:"LED",
 allmeasured:"All measured", needs:"Needs attention", lamp:"The lamp is walking every color.",
 onebad:"1 component needs attention.", needview:" components need attention.", every:"Every component answered.",
 running:"RUNNING", check:"CHECK", pass:"PASS", throughput:"throughput", usbhint:"measured on this USB link",
 pcoff:"PC recorder is not running", savedpc:"Saved 1920x1200 at 30 fps: ", savesto:"1920x1200 at 30 fps, saves to ",
 stopping:"Stopping...", starting:"Starting...", saving:"Saving...",
 stopSdFirst:"Stop the microSD recording first", recording:"Recording 1920x1200 at 30 fps",
 writing:"Writing...", leaveSd:"Leave the microSD card in. Files are still being written.",
 savedSd:"Saved on microSD. The card can come out.", savedSdPath:"Saved on microSD. The card can come out: ",
 startSd:"Starting microSD 1920x1200 at 30 fps", recSd:"Recording to microSD, 1920x1200 at 30 fps",
 stopPcFirst:"Stop the PC recording first", sdFail:"microSD recording did not start", hz50:"50 Hz", hz60:"60 Hz",
 qauto:"Auto exposure. The page measures the left eye's brightness about four times a second and sets exposure time first, then analog gain, then digital gain. Both eyes get the same values. It holds its values while a recording runs. Moving a slider switches to manual.",
 qex:"Exposure time: how long the sensor collects light for each frame, in milliseconds. Twice the time is twice the light, with no extra noise, but moving things blur more. The longest is one frame: 33 ms at 30 fps, 15.6 ms at 60 fps.",
 qag:"Analog gain, 1× to 54×. The sensor amplifies the signal before it turns it into numbers. The picture gets brighter and the noise with it. Raise it after exposure time is as long as motion allows.",
 qdg:"Digital gain, 1× to 31.75×. The sensor multiplies the numbers after conversion. It adds no information: noise and steps grow as much as the picture, and bright parts clip sooner. Use it only when analog gain is at its maximum.",
 qiso:"ISO is shown, not set. It is analog gain × digital gain × 50, the scale Rockchip's camera software uses (1× = ISO 50). It is a gain figure, not a measured ISO 12232 sensitivity.",
 qlight:"Mains frequency of the room lights. Choose 50 Hz or 60 Hz. Auto and manual exposure use whole flicker steps, at least 10 ms (8.3 ms at 60 Hz), so lamps do not flicker.",
 qimu:"Motion samples per second. 480 is the full stream from the chip. 240 keeps every second sample. 120 keeps every fourth.",
 qhdr:"HDR on uses the sensor's highest HDR mode. Off leaves HDR off.",
 qfps:"Frames per second for the live view and the next recording. 60 is the highest.",
 qsize:"Pixel size of the live picture and the recording. 1920×1200 is the full frame from the sensor.",
 qturn:"Rotates both pictures by 0, 90, 180, or 270 degrees. The recording uses the same turn.",
 qswap:"Swaps the left and right pictures. Each motion sensor stays with its own camera.",
 qdfps:"How many depth pictures per second. The choices are 10, 15, and 20.",
 qdcolor:"Colors used to draw near and far. Jet, gray, heat, or white.",
 qdacc:"How hard the depth picture looks. Fast is quicker. Fine takes more time.",
 qdres:"Pixel size of the depth picture. The depth detail is drawn at this size.",
 qdwarn:"Shows or hides the note that the cameras should be calibrated before the depth is trusted.",
 qwifi:"Network name the camera joins. Search looks for networks from the camera. Apply saves the name and password.",
 qdrtsp:"Beta. The depth picture stays on Wi-Fi while this is on. The camera makes one depth picture at a time. Opening a link selects that accuracy and that color.",
 drtsp:"Depth webcam (beta)",
 qpass:"Password for that Wi-Fi network. It is saved when you press Apply.",
 qble:"Name other devices see for this camera over Bluetooth.",
 qbleon:"Turns that Bluetooth name on or off."
};
var ZH={
 subtitle:"Camemake 双目 · SC233HGS · 1920×1200",
 china:"中国 UTC+8", cameras:"相机", depth:"深度", calibrate:"标定", health:"健康",
 sdrecord:"SD 录制", record:"录制", stop:"停止", checking:"正在检查电脑录像…",
 picture:"画面", take:"视图", link:"连接",
 exposure:"曝光", gain:"增益", again:"模拟增益", dgain:"数字增益", isof:"模拟 × 数字 × 50", left:"左", right:"右", light:"灯光", auto:"自动", autoexp:"自动曝光", off:"关", dfps:"深度帧率", dcolor:"颜色", dacc:"精度", dres:"分辨率",
 dwarn:"使用深度前请先标定相机。", dwarnopt:"提示", hide:"隐藏",
 djet:"彩虹", dgray:"灰度", dheat:"热力", dwhite:"白色",
 dfast:"快速", dmid:"均衡", dfine:"精细",
 fps:"帧率", size:"分辨率", turn:"旋转", eyes:"左右", swap:"对调", search:"搜索", apply:"应用", on:"开",
 networks:"网络", none:"没有网络", phnet:"网络", phpass:"密码", phname:"名称",
 sideL:"左", sideR:"右", hudCam0:"CAM0  IMU0", hudCam1:"CAM1  IMU1", noimu:"无 IMU",
 healthTitle:"健康检查", healthSub:"各部件和速度",
 run:"运行", close:"关闭", ready:"就绪", healthIntro:"运行检查。指示灯会依次变色。",
 idle:"空闲", measuring:"测量中", timedout:"超时", error:"错误",
    board:"主板", usb:"USB", trigger:"触发", imu:"IMU", wifi:"Wi-Fi", ble:"蓝牙", emmc:"eMMC", sd:"microSD", encoder:"编码", led:"指示灯",
 allmeasured:"全部已测", needs:"需要查看", lamp:"指示灯正在依次变色。",
 onebad:"1 项需要查看。", needview:" 项需要查看。", every:"各项都有结果。",
 running:"进行中", check:"查看", pass:"通过", throughput:"吞吐", usbhint:"本机 USB 实测",
 pcoff:"电脑录像未运行", savedpc:"已保存 1920×1200，30 fps：", savesto:"1920×1200，30 fps，保存到 ",
 stopping:"正在停止…", starting:"正在开始…", saving:"正在保存…",
 stopSdFirst:"请先停止 microSD 录制", recording:"正在录制 1920×1200，30 fps",
 writing:"正在写入…", leaveSd:"请勿拔出 microSD。文件仍在写入。",
 savedSd:"已保存到 microSD，可以取出。", savedSdPath:"已保存到 microSD，可以取出：",
 startSd:"正在开始 microSD 录制，1920×1200，30 fps", recSd:"正在录制到 microSD，1920×1200，30 fps",
 stopPcFirst:"请先停止电脑录制", sdFail:"microSD 录制没有开始", hz50:"50 Hz", hz60:"60 Hz",
 qauto:"自动曝光。页面每秒约四次测量左眼亮度，先调曝光时间，再调模拟增益，最后调数字增益。两只眼睛使用相同的值。录制期间保持不变。拨动任一滑块即切换为手动。",
 qex:"曝光时间：每帧传感器收集光线的时间，单位毫秒。时间加倍，进光加倍，不增加噪声，但运动的物体更模糊。最长为一帧：30 fps 时 33 ms，60 fps 时 15.6 ms。",
 qag:"模拟增益，1× 到 54×。传感器在把信号转换成数字之前放大信号。画面变亮，噪声也随之变大。先把曝光时间加到运动允许的最长，再加模拟增益。",
 qdg:"数字增益，1× 到 31.75×。传感器在转换之后把数字相乘。它不增加信息：噪声和台阶与画面同样放大，亮部更早溢出。只有模拟增益已到最大时才使用。",
 qiso:"ISO 只显示，不能设定。它等于模拟增益 × 数字增益 × 50，这是瑞芯微相机软件使用的刻度（1× = ISO 50）。它是增益数值，不是按 ISO 12232 测得的感光度。",
 qlight:"房间灯光的电源频率。选择 50 Hz 或 60 Hz。自动和手动曝光都使用闪烁周期的整数倍，至少 10 ms（60 Hz 时为 8.3 ms），灯光不会闪烁。",
 qimu:"每秒运动采样次数。480 是芯片的完整数据流。240 保留每第二个采样，120 保留每第四个。",
 qhdr:"打开时使用传感器的最高 HDR。关闭则不用 HDR。",
 qfps:"实时画面和下一次录像的每秒帧数。最高是 60。",
 qsize:"实时画面和录像的像素尺寸。1920×1200 是传感器的整幅画面。",
 qturn:"把两路画面旋转 0、90、180 或 270 度。录像使用同样的旋转。",
 qswap:"对调左右画面。每个运动传感器仍跟自己的相机。",
 qdfps:"深度画面每秒更新次数。可选 10、15、20。",
 qdcolor:"用颜色表示远近。可选彩虹、灰度、热力、白色。",
 qdacc:"深度计算的细致程度。快速更快，精细更慢。",
 qdres:"深度画面的像素尺寸。深度细节按这个尺寸画出。",
 qdwarn:"显示或隐藏“使用深度前请先标定”的提示。",
 qwifi:"相机要加入的网络名称。搜索从相机查找网络。应用会保存名称和密码。",
 qdrtsp:"测试功能。打开后，深度画面会一直通过 Wi-Fi 提供。相机一次只出一幅深度画面。打开某个链接就选用该精细度和该颜色。",
 drtsp:"深度网络摄像头（测试）",
 qpass:"该 Wi-Fi 的密码。按应用后保存。",
 qble:"这台相机在蓝牙上显示的名称。",
 qbleon:"打开或关闭这个蓝牙名称。"
};
function L(k){ var pack=LANG==="zh"?ZH:EN; return pack[k]||EN[k]||k; }
function takeMsg(kind, extra){
 var r=(res&&res.value)||"1920x1200";
 var f=(fps&&fps.value)||"30";
 extra=extra||"";
 if(LANG==="zh"){
  if(kind==="savesto") return r+"，"+f+" fps，保存到 "+extra;
  if(kind==="savedpc") return "已保存 "+r+"，"+f+" fps："+extra;
  if(kind==="recording") return "正在录制 "+r+"，"+f+" fps";
  if(kind==="startSd") return "正在开始 microSD 录制，"+r+"，"+f+" fps";
  if(kind==="recSd") return "正在录制到 microSD，"+r+"，"+f+" fps";
 }
 if(kind==="savesto") return r+" at "+f+" fps, saves to "+extra;
 if(kind==="savedpc") return "Saved "+r+" at "+f+" fps: "+extra;
 if(kind==="recording") return "Recording "+r+" at "+f+" fps";
 if(kind==="startSd") return "Starting microSD "+r+" at "+f+" fps";
 if(kind==="recSd") return "Recording to microSD, "+r+" at "+f+" fps";
 return extra;
}
var qnote=document.createElement("div");
qnote.id="qnote";
qnote.hidden=true;
document.body.appendChild(qnote);
function depthLinks(){
 var ip=(wifiip&&wifiip.textContent||"").trim()||"<camera-ip>";
 var acc=LANG==="zh"?[["fast","快速"],["balanced","均衡"],["fine","精细"]]:[["fast","Fast"],["balanced","Balanced"],["fine","Fine"]];
 var col=LANG==="zh"?[["jet","彩虹"],["gray","灰度"],["heat","热力"],["white","白色"]]:[["jet","Jet"],["gray","Gray"],["heat","Heat"],["white","White"]];
 var lines=[L("qdrtsp"),""];
 for(var i=0;i<acc.length;i++){
  for(var j=0;j<col.length;j++){
   lines.push(acc[i][1]+"  "+col[j][1]);
   lines.push("rtsp://"+ip+":8554/depth/"+acc[i][0]+"/"+col[j][0]);
  }
 }
 return lines.join("\\n");
}
function qText(key){ return key==="qdrtsp"?depthLinks():L(key); }
function placeQ(b){
 var key=b.getAttribute("data-q");
 if(!qnote.hidden && qnote.getAttribute("data-for")===key){
  qnote.hidden=true;
  b.classList.remove("on");
  return;
 }
 var prev=document.querySelector("button.q.on");
 if(prev) prev.classList.remove("on");
 b.classList.add("on");
 qnote.textContent=qText(key);
 qnote.setAttribute("data-for", key);
 qnote.hidden=false;
 var wide=key==="qdrtsp";
 qnote.style.whiteSpace=wide?"pre-wrap":"";
 qnote.style.maxHeight=wide?"70vh":"";
 qnote.style.overflow=wide?"auto":"";
 qnote.style.width=Math.min(wide?460:280, window.innerWidth-16)+"px";
 var r=b.getBoundingClientRect();
 var w=qnote.offsetWidth;
 var x=Math.min(Math.max(8, r.left), window.innerWidth-w-8);
 var y=r.bottom+8;
 qnote.style.left=x+"px";
 qnote.style.top=y+"px";
 var h=qnote.offsetHeight;
 if(y+h>window.innerHeight-8) qnote.style.top=Math.max(8, r.top-h-8)+"px";
}
document.addEventListener("click", function(ev){
 var t=ev.target;
 var b=t&&t.closest?t.closest("button.q"):null;
 if(b){ ev.preventDefault(); ev.stopPropagation(); placeQ(b); return; }
 if(!qnote.hidden && t!==qnote){
  qnote.hidden=true;
  var on=document.querySelector("button.q.on");
  if(on) on.classList.remove("on");
 }
});
var recPhase="";
var sdPhase="";
function applyLang(){
 document.documentElement.lang=LANG==="zh"?"zh-CN":"en";
 var nodes=document.querySelectorAll("[data-k]");
 for(var i=0;i<nodes.length;i++) nodes[i].textContent=L(nodes[i].getAttribute("data-k"));
 var boxes=document.querySelectorAll("[data-ph]");
 for(var j=0;j<boxes.length;j++) boxes[j].placeholder=L(boxes[j].getAttribute("data-ph"));
 if(recPhase==="starting") rec.textContent=L("starting");
 else if(recPhase==="stopping") rec.textContent=L("stopping");
 else rec.textContent=rec.className.indexOf("on")>=0?L("stop"):L("record");
 if(sdHold){ sdrec.textContent=L("writing"); recmsg.textContent=L("leaveSd"); }
 else if(sdPhase==="starting") sdrec.textContent=L("starting");
 else sdrec.textContent=sdrec.className.indexOf("on")>=0?L("stop"):L("sdrecord");
 if(!wsearch.disabled) wsearch.textContent=L("search");
 if(wnets.options.length===1 && !wnets.value) wnets.options[0].textContent=L("networks");
 paintLight();
 paintHdr();
 paintDepth();
 if(!qnote.hidden){ var qk=qnote.getAttribute("data-for"); if(qk) qnote.textContent=qText(qk); }
 var cards=document.getElementById("hcard-board");
 if(cards){
  HEALTH_PARTS.forEach(function(p){
   var el=document.getElementById("hcard-"+p[0]);
   if(el) el.querySelector("h3").textContent=L(p[1]);
  });
  healthScore();
 }
 if(!recPhase && !sdPhase && !sdHold && rec.className.indexOf("on")<0 && sdrec.className.indexOf("on")<0) recWhere();
}
function n(v,d){return (v===undefined||Number.isNaN(+v))?"-":Number(v).toFixed(d)}
function blk(l,i,d,s,fps){
 if(!i) return l+"\\n"+L("noimu");
 return l+"  "+(i.bus||"")+"\\n"+(i.t_iso||d.t_iso||"")+
  "\\nIMU "+n(i.read_hz||d.read_hz,0)+" Hz   color "+n(fps==null?(s&&s.color_fps):fps,1)+" fps"+
  "\\n|a| "+n(i.a_g,3)+" g   w "+n(i.gx,1)+" "+n(i.gy,1)+" "+n(i.gz,1)+
  "\\nbaseline 75.000 mm  "+((s&&s.w&&s.h)?(s.w+"×"+s.h):(res.value||"1920x1200"));
}
async function recWhere(){
 try{
  let j=await (await fetch("http://127.0.0.1:8093/last")).json();
  if(j.err) recmsg.textContent=j.err;
  else if(j.path) recmsg.textContent=takeMsg("savedpc", j.path);
  else if(j.out) recmsg.textContent=takeMsg("savesto", j.out);
  else recmsg.textContent=L("pcoff");
 }catch(e){ recmsg.textContent=L("pcoff"); }
 recmsg.title=recmsg.textContent;
}
async function recToggle(){
 if(recPhase) return;
 try{
  if(rec.className.indexOf("on")>=0){
   recPhase="stopping";
   rec.textContent=L("stopping");
   let r=await fetch("/record/stop",{method:"POST"});
   let j=await r.json();
   recPhase="";
   rec.className="rec";
   rec.textContent=L("record");
   if(j.err) recmsg.textContent=j.err;
   else if(j.saving){
    recmsg.setAttribute("data-phase","saving");
    recmsg.textContent=L("saving");
   }
   else await recWhere();
   return;
  }
  recPhase="starting";
  rec.textContent=L("starting");
  recmsg.textContent=L("starting");
  let startP=fetch("/record/start",{method:"POST"});
  for(let i=0;i<80;i++){
   try{
    let c=await fetch("http://127.0.0.1:8093/connect",{method:"POST"});
    if(c.status===200||c.status===409) break;
   }catch(e){}
   await new Promise(r=>setTimeout(r,150));
  }
  let j=await (await startP).json();
  recPhase="";
  if(j.storage==="sd"){
   rec.className="rec";
   rec.textContent=L("record");
   recmsg.textContent=j.err||L("stopSdFirst");
   return;
  }
  rec.className="rec"+(j.on?" on":"");
  rec.textContent=j.on?L("stop"):L("record");
  if(j.err) recmsg.textContent=j.err;
  else if(j.on) recmsg.textContent=takeMsg("recording");
  await recWhere();
 }catch(e){ recPhase=""; recmsg.textContent=String(e); rec.className="rec"; rec.textContent=L("record"); }
}
var sdHold=false;
function sdWritingOn(){
 sdHold=true;
 sdrec.className="rec wait";
 sdrec.disabled=true;
 rec.disabled=true;
 sdrec.textContent=L("writing");
 recmsg.textContent=L("leaveSd");
}
function sdWritingOff(s){
 sdHold=false;
 sdrec.className="rec";
 sdrec.textContent=L("sdrecord");
 var hostOn=s&&s.rec_on&&s.rec_storage!=="sd";
 sdrec.disabled=!(s&&s.sd_on)||!!hostOn;
 rec.disabled=!!(s&&s.rec_on&&s.rec_storage==="sd");
 var path=(s&&s.rec_saved_kind==="sd"&&s.rec_path)?s.rec_path:"";
 recmsg.textContent=path?(L("savedSdPath")+path):L("savedSd");
}
async function sdToggle(){
 if(sdHold||sdrec.className.indexOf("wait")>=0) return;
 if(sdrec.disabled) return;
 try{
  if(sdrec.className.indexOf("on")>=0){
   sdWritingOn();
   let r=await fetch("/record/stop",{method:"POST"});
   let j=await r.json();
   if(j.err){
    sdHold=false;
    sdrec.className="rec";
    sdrec.disabled=false;
    sdrec.textContent=L("sdrecord");
    rec.disabled=false;
    recmsg.textContent=j.err;
   }else if(!j.saving){
    sdWritingOff(null);
   }
   return;
  }
  sdPhase="starting";
  sdrec.textContent=L("starting");
  recmsg.textContent=takeMsg("startSd");
  let j=await (await fetch("/record/sd/start",{method:"POST"})).json();
  sdPhase="";
  if(j.on&&j.storage==="sd"){
   sdrec.className="rec on";
   sdrec.textContent=L("stop");
   recmsg.textContent=takeMsg("recSd");
  }else{
   sdrec.className="rec";
   sdrec.textContent=L("sdrecord");
   recmsg.textContent=j.err||(j.on?L("stopPcFirst"):L("sdFail"));
  }
 }catch(e){
 sdHold=false;
 sdPhase="";
 recmsg.textContent=String(e);
 sdrec.className="rec";
 sdrec.disabled=false;
 sdrec.textContent=L("sdrecord");
 rec.disabled=false;
}
}
rec.onclick=recToggle;
sdrec.onclick=sdToggle;
recWhere();
var pollBusy=false;
var wifiAt=0;
async function t(){
 if(pollBusy) return;
 pollBusy=true;
 let d=null,s=null;
 try{ d=await (await fetch("/imu")).json(); }catch(e){}
 if(!d){ try{ d=await (await fetch("http://127.0.0.1:8083/")).json(); }catch(e){} }
 try{ s=await (await fetch("/stat")).json(); }catch(e){}
 if(s && !!s.rec_on!==!!window._recOn){ window._recOn=!!s.rec_on; applyLook({rotate:rot.value, swap:window._swapEyes}); }
 if(Date.now()-wifiAt>2000){
  wifiAt=Date.now();
  fetch("/cfg",{cache:"no-store"}).then(function(r){ return r.json(); }).then(function(c){
   if(wifiip) wifiip.textContent=(c&&c.wifi_ip)||"";
  }).catch(function(){});
 }
 var leftCam0=!!window._swapEyes;
 h0.textContent=blk((L("sideL")+"  "+(leftCam0?L("hudCam0"):L("hudCam1"))), leftCam0?(d&&d.imu0):(d&&d.imu1), d||{}, s, leftCam0?(s&&s.c0):(s&&s.c1));
 h1.textContent=blk((L("sideR")+"  "+(leftCam0?L("hudCam1"):L("hudCam0"))), leftCam0?(d&&d.imu1):(d&&d.imu0), d||{}, s, leftCam0?(s&&s.c1):(s&&s.c0));
 paintClock(d&&d.t_iso);
 var sdOn=s&&s.rec_on&&s.rec_storage==="sd";
 var hostOn=s&&s.rec_on&&s.rec_storage!=="sd";
 if(!sdHold && s && s.rec_saving && s.rec_saving_kind==="sd") sdHold=true;
 if(sdPhase==="starting"){ /* keep */ }
 else if(sdHold){
  if(s && !s.rec_saving && !s.rec_on) sdWritingOff(s);
  else sdWritingOn();
 }else if(sdOn){
  sdrec.className="rec on";
  sdrec.disabled=false;
  sdrec.textContent=L("stop");
 }else{
  sdrec.className="rec";
  sdrec.textContent=L("sdrecord");
  sdrec.disabled=!(s&&s.sd_on)||!!hostOn;
 }
 if(recPhase){ /* keep */ }
 else if(hostOn){
  rec.disabled=false;
  rec.className="rec on";
  rec.textContent=L("stop");
 }else if(!s||!s.rec_on){
  rec.disabled=!!sdOn||sdHold;
  rec.className="rec";
  rec.textContent=L("record");
 }
 if(sdHold){
  recmsg.setAttribute("data-phase","leave");
  recmsg.textContent=L("leaveSd");
 }else if(s&&s.rec_saving&&!s.rec_on){
  recmsg.setAttribute("data-phase","saving");
  recmsg.textContent=L("saving");
 }else if(recmsg.getAttribute("data-phase")==="saving"){
  recmsg.setAttribute("data-phase","");
  if(s&&s.rec_saved_kind==="sd"&&s.rec_path) recmsg.textContent=L("savedSdPath")+s.rec_path;
  else recWhere();
 }
 if(s){
  var dr=(+s.heat_fps>0)?+s.heat_fps:((+s.depth_fps>0)?+s.depth_fps:0);
  hz.textContent=L("depth")+"  "+n(dr,1)+" fps"+(s.dw?("  "+s.dw+"×"+s.dh):"");
 }
 recmsg.title=recmsg.textContent;
 pollBusy=false;
 setTimeout(t,80);
}
var HEALTH_PARTS=[["board","board"],["usb","usb"],["cameras","cameras"],["trigger","trigger"],["imu","imu"],["depth","depth"],["wifi","wifi"],["ble","ble"],["emmc","emmc"],["sd","sd"],["encoder","encoder"],["led","led"]];
function healthCard(id,title){
 return '<article class="hcard wait" id="hcard-'+id+'"><h3>'+L(title)+'</h3><div class="spd">'+L("measuring")+'</div><div class="hint"></div><table><tbody></tbody></table></article>';
}
function paintHealth(id,sec,waiting){
 var el=document.getElementById("hcard-"+id);
 if(!el) return;
 el.className="hcard"+(waiting?" wait":(sec&&sec.ok?"":" bad"));
 el.querySelector(".spd").textContent=waiting?L("measuring"):((sec&&sec.speed)||"-");
 el.querySelector(".hint").textContent=waiting?"":((sec&&sec.hint)||"");
 var tb=el.querySelector("tbody");
 tb.textContent="";
 if(waiting||!sec) return;
 (sec.rows||[]).forEach(function(row){
  if(row[1]==="") return;
  var tr=document.createElement("tr");
  var a=document.createElement("td"); a.className="k"; a.textContent=row[0];
  var b=document.createElement("td"); b.className="v"; b.textContent=row[1];
  tr.appendChild(a); tr.appendChild(b); tb.appendChild(tr);
 });
}
function healthScore(){
 var done=0,bad=0,wait=0;
 HEALTH_PARTS.forEach(function(p){
  var el=document.getElementById("hcard-"+p[0]);
  if(!el||el.className.indexOf("wait")>=0){ wait++; return; }
  done++;
  if(el.className.indexOf("bad")>=0) bad++;
 });
 hsumtitle.textContent=wait?(L("measuring")+" "+done+"/"+HEALTH_PARTS.length):(bad?L("needs"):L("allmeasured"));
 hsumtext.textContent=wait?L("lamp"):(bad?(bad===1?L("onebad"):(bad+L("needview"))):L("every"));
 hsumpill.textContent=wait?L("running"):(bad?L("check"):L("pass"));
 hsumpill.className="pill"+(wait?"":(bad?" bad":" ok"));
}
async function healthPart(name){
 var ctrl=new AbortController();
 var timer=setTimeout(function(){ ctrl.abort(); },8000);
 try{
  var r=await fetch("/health?part="+name,{signal:ctrl.signal,cache:"no-store"});
  return await r.json();
 }finally{ clearTimeout(timer); }
}
async function healthUsbSpeed(){
 var ctrl=new AbortController();
 var timer=setTimeout(function(){ ctrl.abort(); },8000);
 var t0=performance.now();
 try{
  var r=await fetch("/health/usb",{signal:ctrl.signal,cache:"no-store"});
  var buf=await r.arrayBuffer();
  var dt=(performance.now()-t0)/1000;
  if(!buf.byteLength||dt<=0) return "";
  return (buf.byteLength/1000000/dt).toFixed(1)+" MB/s";
 }catch(e){ return ""; }
 finally{ clearTimeout(timer); }
}
async function runHealth(){
 var root=document.getElementById("health");
 root.hidden=false;
 healthrun.disabled=true;
 hgrid.innerHTML=HEALTH_PARTS.map(function(p){ return healthCard(p[0],p[1]); }).join("");
 healthScore();
 fetch("/health?part=ledgo",{cache:"no-store"}).catch(function(){});
 var usbSpeed=healthUsbSpeed();
 var usbSec=null;
 for(var i=0;i<HEALTH_PARTS.length;i++){
  var name=HEALTH_PARTS[i][0];
  var sec;
  try{ sec=await healthPart(name); }
  catch(e){ sec={name:L(HEALTH_PARTS[i][1]),ok:false,speed:L("timedout"),hint:"",rows:[[L("error"),String(e)]]}; }
  if(name==="usb") usbSec=sec;
  paintHealth(name,sec,false);
  healthScore();
 }
 var measured="";
 try{ measured=await usbSpeed; }catch(e){}
 if(usbSec){
  if(measured){
   usbSec.rows.push([L("throughput"),measured]);
   usbSec.speed=measured;
   usbSec.hint=L("usbhint");
  }
  paintHealth("usb",usbSec,false);
  healthScore();
 }
 healthrun.disabled=false;
}
function paintClock(iso){
 if(!iso){ clocktime.textContent="--:--:--"; return; }
 var m=String(iso).match(/(\\d{4}-\\d{2}-\\d{2})T(\\d{2}:\\d{2}:\\d{2})(?:\\.\\d+)?([+-]\\d{2}:\\d{2})/);
 if(!m){ clocktime.textContent=String(iso); return; }
 clocktime.textContent=m[2];
 var china=m[3]==="+08:00";
 clockzone.textContent=china?L("china"):("UTC"+m[3]);
 timenow.textContent=m[1]+" "+m[2]+(china?(" "+L("china")):(" "+m[3]));
}
healthclose.onclick=function(){ document.getElementById("health").hidden=true; };
function cfgPost(body){ return fetch("/cfg",{method:"POST",headers:{"Content-Type":"application/x-www-form-urlencoded"},body:body}); }
function setView(v){
 var depth=v==="depth";
 stage.className="stage "+(depth?"depth":"cams");
 camtab.className=depth?"":"on";
 deptab.className=depth?"on":"";
 dopts.hidden=!depth;
 if(depth) armStream(imgD,"/xyz");
 else if(imgD&&imgD._ctl){ try{ imgD._ctl.abort(); }catch(e){} imgD.dataset.live=""; }
}
camtab.onclick=function(){ setView("cameras"); cfgPost("view=cameras"); };
deptab.onclick=function(){ setView("depth"); cfgPost("view=depth"); };
function fpsLimits(){
 var fast=parseInt(fps.value,10)>=60;
 ex.max=fast?"16":"33";
 if(+ex.value>+ex.max){ ex.value=ex.max; aePost("exposure_ms="+ex.value); }
}
fps.onchange=function(){ fpsLimits(); cfgPost("fps="+fps.value); if(rec.className.indexOf("on")<0 && !sdHold) recWhere(); };
dfps.onchange=function(){ cfgPost("depth_fps="+dfps.value); };
dcolor.onchange=function(){ cfgPost("depth_color="+dcolor.value); };
dacc.onchange=function(){ cfgPost("depth_acc="+dacc.value); };
dres.onchange=function(){ cfgPost("depth_res="+dres.value); };
function paintWarn(on){
 dwarn.hidden=!on;
 dwarnon.checked=!!on;
}
dwarnon.onchange=function(){ paintWarn(dwarnon.checked); cfgPost("depth_warn="+(dwarnon.checked?"1":"0")); };
dwarnhide.onclick=function(){ paintWarn(false); cfgPost("depth_warn=0"); };
function paintDepth(){
 var maps=[["jet","djet"],["gray","dgray"],["heat","dheat"],["white","dwhite"]];
 var accs=[["fast","dfast"],["mid","dmid"],["fine","dfine"]];
 for(var i=0;i<dcolor.options.length;i++){
  var key=maps[i]&&maps[i][1];
  if(key) dcolor.options[i].textContent=L(key);
 }
 for(var j=0;j<dacc.options.length;j++){
  var akey=accs[j]&&accs[j][1];
  if(akey) dacc.options[j].textContent=L(akey);
 }
}
function paintHdr(){
 if(!hdr.options.length) return;
 hdr.options[0].textContent=L("off");
 hdr.options[1].textContent="HDR";
}
hdr.onchange=function(){ cfgPost("hdr="+hdr.value); };
res.onchange=function(){ cfgPost("res="+res.value); if(rec.className.indexOf("on")<0 && !sdHold) recWhere(); };
rot.onchange=function(){ applyLook({rotate:rot.value, swap:window._swapEyes}); cfgPost("rotate="+rot.value); };
swapeyes.onclick=function(){ window._swapEyes=!window._swapEyes; applyLook({rotate:rot.value, swap:window._swapEyes}); cfgPost("swap="+(window._swapEyes?"1":"0")); };
imu.onchange=function(){ cfgPost("imu_hz="+imu.value); };
wapply.onclick=function(){
 var ssid=(wssid.value||"").trim();
 if(wnets && wnets.value && !ssid){ ssid=wnets.value; wssid.value=ssid; }
 wapply.disabled=true;
 cfgPost("wifi_ssid="+encodeURIComponent(ssid)+"&wifi_psk="+encodeURIComponent(wpsk.value||"")).then(function(r){ return r.json(); }).then(function(c){
  if(c && c.wifi_ssid){ wssid.value=c.wifi_ssid; wapply.textContent="OK"; }
  else { wapply.textContent="!"; }
 }).catch(function(){ wapply.textContent="!"; }).then(function(){
  setTimeout(function(){ wapply.disabled=false; wapply.textContent=L("apply"); }, 1500);
 });
};
drtsp.onchange=function(){ cfgPost("depth_rtsp="+(drtsp.checked?"1":"0")); };
wsearch.onclick=function(){
 wsearch.disabled=true;
 wsearch.textContent="...";
 fetch("/wifi",{cache:"no-store"}).then(function(r){ return r.json(); }).then(function(list){
  wnets.innerHTML="";
  if(!list || !list.length){
   var empty=document.createElement("option");
   empty.value="";
   empty.textContent=L("none");
   wnets.appendChild(empty);
   return;
  }
  for(var i=0;i<list.length;i++){
   var n=list[i];
   var opt=document.createElement("option");
   opt.value=n.ssid;
   opt.textContent=n.ssid+(n.signal==null?"":("  "+n.signal+" dBm"));
   wnets.appendChild(opt);
  }
  wnets.selectedIndex=0;
  if(wnets.value) wssid.value=wnets.value;
 }).catch(function(){
  wnets.innerHTML="";
  var empty=document.createElement("option");
  empty.value="";
  empty.textContent=L("none");
  wnets.appendChild(empty);
 }).then(function(){ wsearch.disabled=false; wsearch.textContent=L("search"); });
};
wnets.onchange=function(){ if(wnets.value) wssid.value=wnets.value; };
langpick.onchange=function(){ LANG=langpick.value==="zh"?"zh":"en"; applyLang(); cfgPost("lang="+LANG); if(rec.className.indexOf("on")<0 && !sdHold) recWhere(); };
function bleSend(){ cfgPost("ble_name="+encodeURIComponent(blename.value)+"&ble_on="+(bleon.checked?"1":"0")); }
blename.onchange=bleSend;
bleon.onchange=bleSend;
function armStream(img, path){
 if(img.dataset.live===path && img._ctl) return;
 if(img._ctl){ try{ img._ctl.abort(); }catch(e){} }
 var ctl=new AbortController();
 img._ctl=ctl;
 img.dataset.live=path;
 img.decoding="async";
 fetch(path,{cache:"no-store",signal:ctl.signal}).then(function(r){
  var reader=r.body.getReader();
  var buf=new Uint8Array(0);
  var hold=null, busy=false;
  function append(chunk){
   var n=new Uint8Array(buf.length+chunk.length);
   n.set(buf,0); n.set(chunk,buf.length); buf=n;
  }
  function take(){
   var end=-1;
   var lim=Math.min(buf.length-3, 800);
   for(var i=0;i<lim;i++){
    if(buf[i]===13&&buf[i+1]===10&&buf[i+2]===13&&buf[i+3]===10){ end=i; break; }
   }
   if(end<0) return null;
   var head="";
   for(var j=0;j<end;j++) head+=String.fromCharCode(buf[j]);
   var m=/Content-Length: *([0-9]+)/i.exec(head);
   if(!m){ buf=buf.slice(end+4); return null; }
   var len=parseInt(m[1],10);
   var start=end+4;
   if(buf.length<start+len) return null;
   var jpg=buf.slice(start, start+len);
   var rest=start+len;
   if(buf.length>=rest+2&&buf[rest]===13&&buf[rest+1]===10) rest+=2;
   buf=buf.slice(rest);
   return jpg;
  }
  function show(jpg){
   busy=true;
   if(!jpg||jpg.length<4||jpg[0]!==255||jpg[1]!==216||jpg[jpg.length-2]!==255||jpg[jpg.length-1]!==217){ finish(); return; }
   var u=URL.createObjectURL(new Blob([jpg],{type:"image/jpeg"}));
   var pre=new Image();
   function finish(){
    busy=false;
    if(!hold) return;
    var next=hold;
    hold=null;
    show(next);
   }
   pre.onload=function(){
    var cv=img._cv;
    if(!cv){
     cv=document.createElement("canvas");
     cv.className="v";
     img.parentNode.insertBefore(cv, img);
     img._cv=cv;
     img.style.display="none";
    }
    cv.style.transform=img.id==="imgD"?"":(img.style.transform||"");
    if(cv.width!==pre.naturalWidth) cv.width=pre.naturalWidth;
    if(cv.height!==pre.naturalHeight) cv.height=pre.naturalHeight;
    cv.getContext("2d",{alpha:false}).drawImage(pre,0,0);
    URL.revokeObjectURL(u);
    finish();
   };
   pre.onerror=function(){ URL.revokeObjectURL(u); finish(); };
   pre.src=u;
  }
  function paint(jpg){
   if(busy) hold=jpg;
   else show(jpg);
  }
  function pump(){
   return reader.read().then(function(pack){
    if(pack.done||img.dataset.live!==path) return;
    append(pack.value);
    var last=null, one=take();
    while(one){ last=one; one=take(); }
    if(last) paint(last);
    if(buf.length>1000000) buf=new Uint8Array(0);
    return pump();
   });
  }
  return pump();
 }).catch(function(){
  if(img.dataset.live===path) setTimeout(function(){ img.dataset.live=""; armStream(img, path); }, 200);
 });
}
function applyLook(c){
 var rot=parseInt(c.rotate,10);
 if(rot===360) rot=0;
 if([0,90,180,270].indexOf(rot)<0) rot=180;
 window._swapEyes=!!c.swap;
 var turn=window._recOn?"none":("rotate("+rot+"deg)");
 var pics=document.querySelectorAll("img.v");
 for(var i=0;i<pics.length;i++) pics[i].style.transform=pics[i].id==="imgD"?"":turn;
 if(window._swapEyes){ armStream(imgL,"/ov0"); armStream(imgR,"/ov1"); }
 else { armStream(imgL,"/ov1"); armStream(imgR,"/ov0"); }
}
fetch("/cfg",{cache:"no-store"}).then(function(r){ return r.json(); }).then(function(c){
 if(!c) return;
 if(c.fps) fps.value=String(c.fps);
 fpsLimits();
 hdr.value=c.hdr?"1":"0";
 if(c.depth_fps) dfps.value=String(c.depth_fps);
 if(c.depth_color) dcolor.value=c.depth_color;
 if(c.depth_acc) dacc.value=c.depth_acc;
 if(c.depth_res) dres.value=c.depth_res;
 paintWarn(c.depth_warn!==false);
 if(c.res) res.value=c.res;
 if(c.rotate!==undefined) rot.value=String(c.rotate===360?0:c.rotate);
 if(c.imu_hz) imu.value=String(c.imu_hz);
 if(c.wifi_ssid) wssid.value=c.wifi_ssid;
 if(wifiip) wifiip.textContent=c.wifi_ip||"";
 if(drtsp) drtsp.checked=!!c.depth_rtsp;
 if(c.ble_name) blename.value=c.ble_name;
 bleon.checked=!!c.ble_on;
 LANG=c.lang==="zh"?"zh":"en";
 langpick.value=LANG;
 applyLook(c);
 setView(c.view==="depth"?"depth":"cameras");
 applyLang();
 recWhere();
}).catch(function(){ setView("cameras"); applyLook({rotate:180,swap:false}); applyLang(); });
healthbtn.onclick=runHealth;
healthrun.onclick=runHealth;
healthclose.onclick=function(){ document.getElementById("health").hidden=true; };
var aeWait=null;
var aeBusy=false;
var aeHold=0;
var aeLight="50";
var AG_MAX=53.975, DG_MAX=31.75;
function paintLight(){
 if(!lightsel.options.length) return;
 lightsel.options[0].textContent=L("hz50");
 lightsel.options[1].textContent=L("hz60");
}
function aeBack(){
 var sawDown=false;
 function tick(){
  fetch("/ae",{cache:"no-store"}).then(function(r){
   if(!r.ok) throw 0;
   if(sawDown) location.reload();
   else setTimeout(tick, 400);
  }).catch(function(){ sawDown=true; setTimeout(tick, 400); });
 }
 setTimeout(tick, 700);
}
function fx(v){ return (v>=10?(+v).toFixed(1):(+v).toFixed(2))+"×"; }
function msTxt(v){ return (v<1?(+v).toFixed(2):(+v).toFixed(1))+" ms"; }
function lg2(v){ return Math.log(Math.max(1,+v||1))/Math.LN2; }
function aeTxt(eye,key,fmt){
 if(!eye||eye[key]===undefined||eye[key]===null||eye[key]==="") return "--";
 return fmt(eye[key]);
}
function aeBoth(a,b,key,fmt){
 var x=aeTxt(a,key,fmt), y=aeTxt(b,key,fmt);
 return x===y?x:(x+" / "+y);
}
function aePlace(j){
 var e=j.left||j.right||{};
 if(!e.lines) return;
 ex.value=e.ms; ag.value=lg2(e.again); dg.value=lg2(e.dgain);
}
function aeShow(j){
 if(!j) return;
 var a=j.left||{}, b=j.right||{};
 if(j.again_max) AG_MAX=j.again_max;
 if(j.dgain_max) DG_MAX=j.dgain_max;
 ag.max=String(lg2(AG_MAX)); dg.max=String(lg2(DG_MAX));
 if(Date.now()>aeHold){
  exv.textContent=aeBoth(a,b,"ms",msTxt);
  agv.textContent=aeBoth(a,b,"again",fx);
  dgv.textContent=aeBoth(a,b,"dgain",fx);
  aePlace(j);
  aeauto.className=j.manual?"ghost":"";
 }
 isov.textContent=aeBoth(a,b,"iso",function(v){ return String(v); });
 if(j.light){
  aeLight=j.light;
  var want=j.light==="60"?"60":"50";
  if(document.activeElement!==lightsel && lightsel.value!==want) lightsel.value=want;
 }
}
function aePump(){
 if(aeBusy||!aeWait) return;
 aeBusy=true;
 var w=aeWait;
 aeWait=null;
 var body=Object.keys(w).map(function(k){ return k+"="+encodeURIComponent(w[k]); }).join("&");
 fetch("/ae",{method:"POST",headers:{"Content-Type":"application/x-www-form-urlencoded"},body:body})
  .then(function(r){ return r.json(); })
  .then(function(j){ aeShow(j); if(j&&j.restart) aeBack(); })
  .catch(function(){})
  .then(function(){ aeBusy=false; if(aeWait) aePump(); });
}
function aePost(body){
 var i=body.indexOf("="), k=body.slice(0,i), v=body.slice(i+1);
 if(k==="auto"||k==="light"||!aeWait) aeWait={};
 if(aeWait.auto) delete aeWait.auto;
 aeWait[k]=v;
 aePump();
}
async function aePoll(){
 try{
  aeShow(await (await fetch("/ae",{cache:"no-store"})).json());
 }catch(e){}
 setTimeout(aePoll,400);
}
function aeTouch(){ aeHold=Date.now()+1500; aeauto.className="ghost"; }
ex.oninput=function(){ aeTouch(); exv.textContent=msTxt(+ex.value); aePost("exposure_ms="+ex.value); };
ag.oninput=function(){
 aeTouch();
 var v=Math.min(AG_MAX,Math.pow(2,+ag.value));
 agv.textContent=fx(v);
 aePost("again="+v.toFixed(3));
};
dg.oninput=function(){
 aeTouch();
 var v=Math.min(DG_MAX,Math.pow(2,+dg.value));
 dgv.textContent=fx(v);
 aePost("dgain="+v.toFixed(3));
};
lightsel.onchange=function(){
 aeLight=lightsel.value;
 aePost("light="+lightsel.value);
};
aeauto.onclick=function(){
 aeHold=0;
 aeauto.className="";
 aePost("auto=1");
};
aePoll();
t();
</script></body></html>
"""

lock = threading.Lock()
latest = {
    "ov0": b"",
    "ov1": b"",
    "xyz": b"",
    "raw0": b"",
    "raw1": b"",
    "stat": b'{"color_fps":0,"depth_fps":0}',
}
shared = {
    "cam0": None,
    "cam1": None,
    "disp": bytearray(BW * BH),
    "want_raw": 0.0,
    "color_fps": 0.0,
    "trig_on": True,
    "cam0_t": 0.0,
    "cam1_t": 0.0,
    "rec_on": False,
    "rec_go": False,
    "rec_dest": {},
}

try:
    from ego_cam_sync import start_thread as start_cam_sync, SYNC as CAM_SYNC
except Exception:
    CAM_SYNC = None

    def start_cam_sync(flag, key="trig_on", fps=CAP_FPS):
        return None


try:
    from ego_record import Recorder as EgoRecorder
except Exception:
    EgoRecorder = None

REC = EgoRecorder(shared) if EgoRecorder else None
if REC is not None:
    shared["recorder"] = REC
if CAM_SYNC is not None:
    shared["cam_sync"] = CAM_SYNC

_REC_FD: dict[str, int] = {}
_REC_Q: dict[str, queue.Queue] = {}
_REC_FREE: dict[str, queue.Queue] = {}
_PIPE_SZ = 1031
_live_wake = threading.Event()


def _show_jpg(key: str, jpg: bytes) -> None:
    """Publish one JPEG and wake the live page. Keep the newest frame only."""
    if not jpg:
        return
    with lock:
        latest[key] = jpg
        shared["live_seq_" + key] = int(shared.get("live_seq_" + key) or 0) + 1
        shared["live_t_" + key] = time.monotonic()
    _live_wake.set()


_rot180 = None
_rtsp_encs = {}


def _rot180_nv12(src, dst, w: int, h: int) -> None:
    global _rot180
    if _rot180 is None:
        lib = ctypes.CDLL("/userdata/libego_stereo.so")
        fn = lib.ego_nv12_rot180_crop
        fn.argtypes = [
            ctypes.POINTER(ctypes.c_ubyte),
            ctypes.c_int,
            ctypes.c_int,
            ctypes.POINTER(ctypes.c_ubyte),
            ctypes.c_int,
        ]
        fn.restype = None
        _rot180 = fn
    n = w * h * 3 // 2
    if len(src) < n or len(dst) < n:
        raise ValueError("NV12 rotate buffer is smaller than %dx%d" % (w, h))
    try:
        s = (ctypes.c_ubyte * n).from_buffer(src)
    except TypeError:
        s = (ctypes.c_ubyte * n).from_buffer_copy(src)
    d = (ctypes.c_ubyte * n).from_buffer(dst)
    _rot180(s, int(w), int(h), d, int(w))


def _orient_nv12(raw, w: int, h: int, rot: int):
    """Clockwise, matching the page turn."""
    rot = int(rot)
    if rot == 180:
        out = bytearray(w * h * 3 // 2)
        try:
            _rot180_nv12(raw, out, w, h)
            return out, w, h
        except Exception as exc:
            print("rtsp rot180", type(exc).__name__, exc, flush=True)
    turns = {90: -1, 180: 2, 270: 1}
    k = turns.get(rot, 0)
    if not k:
        return raw, w, h
    import numpy as np

    y = np.ndarray((h, w), dtype=np.uint8, buffer=raw)
    uv = np.ndarray((h // 2, w // 2, 2), dtype=np.uint8, buffer=raw, offset=w * h)
    y = np.rot90(y, k)
    uv = np.rot90(uv, k)
    oh, ow = y.shape
    out = bytearray(ow * oh * 3 // 2)
    out[: ow * oh] = np.ascontiguousarray(y).tobytes()
    out[ow * oh :] = np.ascontiguousarray(uv).tobytes()
    return out, ow, oh


def _rtsp_encoder(w: int, h: int):
    enc = _rtsp_encs.get((int(w), int(h)))
    if isinstance(enc, (TurboEnc, MppEnc)):
        return enc
    try:
        enc = MppEnc(int(w), int(h), 55)
    except Exception as exc:
        print("rtsp enc", w, h, type(exc).__name__, exc, flush=True)
        enc = make_enc(int(w), int(h), 55)
    _rtsp_encs[(int(w), int(h))] = enc
    return enc


def _turned_depth(raw, w: int, h: int):
    """Bake the page turn into the depth picture. The page does not turn it again."""
    try:
        rot = int(shared.get("rotate") or 0)
    except (TypeError, ValueError):
        rot = 0
    if rot == 360:
        rot = 0
    if rot not in (90, 180, 270):
        return raw, w, h
    return _orient_nv12(raw, w, h, rot)


def _big_pipe(fd: int) -> None:
    try:
        with open("/proc/sys/fs/pipe-max-size", "w", encoding="ascii") as fh:
            fh.write("33554432")
    except OSError:
        pass
    for size in (16 * 1024 * 1024, 8 * 1024 * 1024, 4 * 1024 * 1024):
        try:
            fcntl.fcntl(fd, _PIPE_SZ, size)
            return
        except OSError:
            continue


_libc = ctypes.CDLL("libc.so.6", use_errno=True)
_libc.splice.argtypes = [
    ctypes.c_int,
    ctypes.c_void_p,
    ctypes.c_int,
    ctypes.c_void_p,
    ctypes.c_size_t,
    ctypes.c_uint,
]
_libc.splice.restype = ctypes.c_ssize_t
_libc.memcpy.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_size_t]
_libc.memcpy.restype = ctypes.c_void_p
_SPLICE_FD = {}
_SPLICE_BAD = False


def _splice_frame(src: int, dst: int, nbytes: int) -> bool:
    """Move one NV12 frame between pipes without a userspace copy."""
    left = nbytes
    while left > 0:
        n = _libc.splice(src, None, dst, None, left, 1)
        if n > 0:
            left -= int(n)
            continue
        err = ctypes.get_errno()
        if err == 4:
            continue
        return False
    return True


def _record_splice(key: str, src: int) -> bool:
    """Feed the camera pipe straight into the rotate/encode pipe."""
    global _SPLICE_BAD
    rec = shared.get("recorder")
    dest = (shared.get("rec_dest") or {}).get(key)
    if rec is None or not getattr(rec, "active", False) or not dest:
        fd = _SPLICE_FD.pop(key, None)
        if fd is not None:
            try:
                os.close(fd)
            except OSError:
                pass
        return False
    fd = _SPLICE_FD.get(key)
    if fd is None:
        try:
            fd = os.open(dest, os.O_WRONLY)
            _big_pipe(fd)
        except OSError as exc:
            if not _SPLICE_BAD:
                print("splice open", key, exc, flush=True)
                _SPLICE_BAD = True
            return False
        _SPLICE_FD[key] = fd
        print("record splice", key, flush=True)
    t_ns = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
    if not _splice_frame(src, fd, CAM_FRAME):
        err = ctypes.get_errno()
        try:
            os.close(fd)
        except OSError:
            pass
        _SPLICE_FD.pop(key, None)
        if not _SPLICE_BAD:
            print("splice failed", key, err, flush=True)
            _SPLICE_BAD = True
        return False
    try:
        rec.note_capture(key, t_ns)
    except Exception:
        pass
    return True


def _rec_writer(key: str) -> None:
    while True:
        buf, t_ns, ev = _REC_Q[key].get()
        try:
            rec = shared.get("recorder")
            if rec is not None and getattr(rec, "active", False):
                dest = (shared.get("rec_dest") or {}).get(key)
                if dest and _write_dest(dest, buf):
                    rec.note_capture(key, t_ns)
        finally:
            if ev is not None:
                ev.set()


def _write_dest(dest: str, frame: bytearray) -> bool:
    fd = _REC_FD.get(dest)
    if fd is None:
        try:
            fd = os.open(dest, os.O_WRONLY | os.O_NONBLOCK)
            os.set_blocking(fd, True)
            _big_pipe(fd)
        except OSError:
            return False
        _REC_FD[dest] = fd
    try:
        view = memoryview(frame)
        off = 0
        while off < len(view):
            n = os.write(fd, view[off:])
            if n <= 0:
                raise OSError("short record write")
            off += n
        return True
    except OSError:
        try:
            os.close(fd)
        except OSError:
            pass
        _REC_FD.pop(dest, None)
        return False


def _ensure_rec_writer(key: str) -> None:
    if key in _REC_Q:
        return
    _REC_Q[key] = queue.Queue(maxsize=6)
    threading.Thread(target=_rec_writer, args=(key,), daemon=True).start()


def _feed_record(key: str, frame: bytearray, ev=None) -> None:
    """Hand a full NV12 frame to the recorder without waiting for the encoder."""
    rec = shared.get("recorder")
    if rec is None or not getattr(rec, "active", False):
        for fd in list(_REC_FD.values()):
            try:
                os.close(fd)
            except OSError:
                pass
        _REC_FD.clear()
        if ev is not None:
            ev.set()
        return
    dest = (shared.get("rec_dest") or {}).get(key)
    if dest:
        _ensure_rec_writer(key)
        t_ns = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        try:
            _REC_Q[key].put_nowait((frame, t_ns, ev))
        except queue.Full:
            if ev is not None:
                ev.set()
            shared["rec_drop"] = int(shared.get("rec_drop") or 0) + 1
        return
    if ev is not None:
        ev.set()
    t_ns = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
    trig = 0
    sync = shared.get("cam_sync")
    if sync is not None:
        trig = int(getattr(sync, "pulses", 0) or 0)
        t_ns = int(getattr(sync, "last_t_ns", 0) or t_ns)
    try:
        rec.on_frame(key, frame, trig, t_ns, {})
    except Exception:
        pass


cal = {
    "running": False,
    "cols": 11,
    "rows": 8,
    "square_mm": 25.0,
    "distance_mm": DISTANCE_MM,
    "need": 15,
    "good": 0,
    "samples": [],
    "zones": {},
    "next_zone": "C",
    "hint": "",
    "last_ok": False,
    "last_dx": 0.0,
    "last_dy": 0.0,
    "last_l": [],
    "last_r": [],
    "last_t": 0.0,
    "msg": "live preview is on — press Start, then move the device",
    "result": None,
}


NPU_CAL_PATH = "/userdata/camevision/npu_depth.json"


def _npu_cal_load() -> None:
    try:
        with open(NPU_CAL_PATH, encoding="utf-8") as fh:
            data = json.load(fh)
        if isinstance(data, dict) and (not shared.get("sensor") or data.get("sensor") == shared["sensor"]):
            shared["npu_cal"] = data
    except (OSError, ValueError):
        pass


def _npu_cal_save(data: dict) -> None:
    if shared.get("sensor"):
        data = {**data, "sensor": shared["sensor"]}
    os.makedirs("/userdata/camevision", exist_ok=True)
    tmp = NPU_CAL_PATH + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(data, fh)
    os.replace(tmp, NPU_CAL_PATH)
    shared["npu_cal"] = data


def load_calib() -> None:
    try:
        with open(CALIB_PATH, "r") as fh:
            cal["result"] = json.load(fh)
    except Exception:
        cal["result"] = None
    _npu_cal_load()


def save_calib(result: dict) -> None:
    result["path"] = CALIB_PATH
    tmp = CALIB_PATH + ".tmp"
    with open(tmp, "w") as fh:
        json.dump(result, fh, indent=2)
    os.replace(tmp, CALIB_PATH)
    cal["result"] = result


load_calib()


def load_logo() -> bytes:
    for path in (LOGO_PATH, os.path.join(os.path.dirname(__file__), "camemake-logo.png")):
        try:
            with open(path, "rb") as fh:
                data = fh.read()
            if data:
                return data
        except OSError:
            continue
    return b""


LOGO = load_logo()


def load_iso_chart() -> bytes:
    for path in ("/userdata/iso12233.png", os.path.join(os.path.dirname(__file__), "iso12233.png")):
        try:
            with open(path, "rb") as fh:
                data = fh.read()
            if data:
                return data
        except OSError:
            continue
    return b""


ISO_CHART = load_iso_chart()
FOCUS = None


def load_cal_page() -> bytes:
    for path in (CAL_HTML, os.path.join(os.path.dirname(__file__), "ego_calib.html")):
        try:
            with open(path, "rb") as fh:
                return fh.read().replace(b"\r\n", b"\n")
        except OSError:
            continue
    return b"<html><body><a href='/'>back</a> missing ego_calib.html</body></html>"


CAL_PAGE = load_cal_page()


def eyes():
    return shared.get(LEFT_KEY), shared.get(RIGHT_KEY)


def _median(vals):
    if not vals:
        return 0.0
    s = sorted(vals)
    n = len(s)
    if n % 2:
        return float(s[n // 2])
    return 0.5 * (s[n // 2 - 1] + s[n // 2])


def y_half(y) -> bytearray:
    out = bytearray(320 * 200)
    mv = memoryview(y)
    dst = 0
    for j in range(0, H, 2):
        row = mv[j * W : (j + 1) * W]
        out[dst : dst + 320] = row[::2]
        dst += 320
    return out


def _as_640_y(y):
    """Accept 1920x1200 or 640x400 Y and return 640x400."""
    if len(y) >= CAM_W * CAM_H:
        out = bytearray(YSIZE)
        mv = memoryview(y)
        for j in range(H):
            src = (j * 3) * CAM_W
            out[j * W : (j + 1) * W] = mv[src : src + CAM_W : 3]
        return bytes(out)
    return y


def find_chessboard(y, cols: int, rows: int):
    """Saddle-point inner corners. Returns 1920-space (x,y) or None."""
    need = cols * rows
    src_scale = 3.0 if len(y) >= CAM_W * CAM_H else 1.0
    y = _as_640_y(y)
    small = y_half(y)
    sw, sh = 320, 200
    r = 4
    step = 2
    cands = []
    for yy in range(r + 1, sh - r - 1, step):
        for xx in range(r + 1, sw - r - 1, step):
            tl = tr = bl = br = 0
            nq = r * r
            for dy in range(r):
                top = (yy - r + dy) * sw + xx
                bot = (yy + dy) * sw + xx
                for dx in range(r):
                    tl += small[top - r + dx]
                    tr += small[top + dx]
                    bl += small[bot - r + dx]
                    br += small[bot + dx]
            tl //= nq
            tr //= nq
            bl //= nq
            br //= nq
            diag = abs((tl + br) - (tr + bl))
            same = abs(tl - br) + abs(tr - bl)
            if diag < 28 or same > 46:
                continue
            if not ((tl < 128 and br < 128 and tr > 128 and bl > 128) or (
                tl > 128 and br > 128 and tr < 128 and bl < 128
            )):
                continue
            cands.append((diag - same * 0.35, xx, yy))
    if len(cands) < need:
        return None
    cands.sort(reverse=True)
    pts = []
    for _score, xx, yy in cands:
        if any((xx - px) * (xx - px) + (yy - py) * (yy - py) < 36 for px, py in pts):
            continue
        pts.append((xx, yy))
        if len(pts) >= need * 3:
            break
    if len(pts) < need:
        return None
    dists = []
    for i, (ax, ay) in enumerate(pts):
        best = 1e9
        for j, (bx, by) in enumerate(pts):
            if i == j:
                continue
            d = (ax - bx) * (ax - bx) + (ay - by) * (ay - by)
            if d < best:
                best = d
        dists.append(best ** 0.5)
    pitch = _median(dists)
    if pitch < 6:
        return None
    pts_y = sorted(pts, key=lambda p: p[1])
    bands = []
    for p in pts_y:
        if not bands or abs(p[1] - _median([q[1] for q in bands[-1]])) > pitch * 0.55:
            bands.append([p])
        else:
            bands[-1].append(p)
    bands = [sorted(b, key=lambda p: p[0]) for b in bands if len(b) >= cols]
    if len(bands) < rows:
        return None
    # pick the most regular rows-block
    best = None
    best_err = 1e18
    for start in range(0, len(bands) - rows + 1):
        block = bands[start : start + rows]
        err = 0.0
        ok = True
        chosen = []
        for band in block:
            if len(band) < cols:
                ok = False
                break
            if len(band) == cols:
                row = band
            else:
                # densest cols-run
                run = None
                run_e = 1e18
                for i in range(0, len(band) - cols + 1):
                    sl = band[i : i + cols]
                    spac = [sl[k + 1][0] - sl[k][0] for k in range(cols - 1)]
                    e = sum(abs(v - pitch) for v in spac)
                    if e < run_e:
                        run_e = e
                        run = sl
                row = run
                err += run_e
            chosen.append(row)
        if not ok or any(x is None for x in chosen):
            continue
        if err < best_err:
            best_err = err
            best = chosen
    if not best:
        return None
    out = []
    for row in best:
        for x, yv in row:
            out.append((x * 2.0 * src_scale, yv * 2.0 * src_scale))
    if len(out) != need:
        return None
    return out


def paint_corners(nv12, corners, out: bytearray, uv_u=32, uv_v=240) -> bytearray:
    out[:] = nv12
    y = memoryview(out)
    uv = memoryview(out)[YSIZE:]
    uw = W // 2
    for x, yv in corners:
        xi, yi = int(x), int(yv)
        for dy in range(-2, 3):
            for dx in range(-2, 3):
                xx, yy = xi + dx, yi + dy
                if 0 <= xx < W and 0 <= yy < H:
                    y[yy * W + xx] = 255
        if 1 <= xi < W - 1 and 1 <= yi < H - 1:
            up = (yi // 2) * uw + (xi // 2)
            uv[up * 2] = uv_u
            uv[up * 2 + 1] = uv_v
    return out


def shift_y(y, dy: int) -> bytes:
    dy = int(round(dy))
    if dy == 0:
        return y
    out = bytearray(YSIZE)
    mv = memoryview(y)
    for j in range(H):
        sj = j - dy
        if 0 <= sj < H:
            out[j * W : (j + 1) * W] = mv[sj * W : (sj + 1) * W]
    return bytes(out)


REQUIRED_ZONES = ("C", "TL", "TR", "BL", "BR")
ZONE_HINT = {
    "C": "Move so the board sits in the CENTER of both live images.",
    "TL": "Move the device so the board is in the TOP-LEFT of the live frame.",
    "TR": "Move the device so the board is in the TOP-RIGHT of the live frame.",
    "BL": "Move the device so the board is in the BOTTOM-LEFT of the live frame.",
    "BR": "Move the device so the board is in the BOTTOM-RIGHT of the live frame.",
    "TC": "Raise the board toward the TOP edge, still at 1.00 m.",
    "BC": "Lower the board toward the BOTTOM edge, still at 1.00 m.",
    "ML": "Slide toward the LEFT edge of the live frame.",
    "MR": "Slide toward the RIGHT edge of the live frame.",
}


def display_xy(x: float, y: float):
    """Map full-res sensor pixels to the 180-rotated preview the user sees."""
    return (CAM_W - 1 - x, CAM_H - 1 - y)


def zone_of(corners) -> str:
    cx = sum(p[0] for p in corners) / len(corners)
    cy = sum(p[1] for p in corners) / len(corners)
    dx, dy = display_xy(cx, cy)
    col = 0 if dx < CAM_W * 0.38 else (2 if dx > CAM_W * 0.62 else 1)
    row = 0 if dy < CAM_H * 0.38 else (2 if dy > CAM_H * 0.62 else 1)
    return (("TL", "TC", "TR"), ("ML", "C", "MR"), ("BL", "BC", "BR"))[row][col]


def next_zone() -> str:
    have = cal.get("zones") or {}
    for z in REQUIRED_ZONES:
        if not have.get(z):
            return z
    return ""


def cal_status() -> dict:
    res = cal.get("result")
    have = cal.get("zones") or {}
    bu = bv = None
    corners = cal.get("last_l") or []
    if corners:
        cx = sum(p[0] for p in corners) / len(corners)
        cy = sum(p[1] for p in corners) / len(corners)
        dx, dy = display_xy(cx, cy)
        bu, bv = dx / float(CAM_W), dy / float(CAM_H)
    return {
        "running": cal["running"],
        "cols": cal["cols"],
        "rows": cal["rows"],
        "square_mm": cal["square_mm"],
        "distance_mm": cal["distance_mm"],
        "cap_w": CAM_W,
        "cap_h": CAM_H,
        "need": cal["need"],
        "good": cal["good"],
        "zones": have,
        "zone_n": sum(1 for z in REQUIRED_ZONES if have.get(z)),
        "next_zone": cal.get("next_zone") or next_zone(),
        "hint": cal.get("hint") or "",
        "board_u": bu,
        "board_v": bv,
        "last_ok": cal["last_ok"],
        "last_dx": cal["last_dx"],
        "last_dy": cal["last_dy"],
        "msg": cal["msg"],
        "corners_l": cal.get("last_l") or [],
        "corners_r": cal.get("last_r") or [],
        "npu": 1,
        "np": 1 if _np_ok() else 0,
        "cv": 1 if _cv_ok() else 0,
        "result": res,
    }


_CV = None
_NP = None


def _np_ok() -> bool:
    global _NP
    if _NP is None:
        try:
            import numpy  # noqa: F401
            _NP = True
        except Exception:
            _NP = False
    return _NP


def _cv_ok() -> bool:
    global _CV
    if _CV is None:
        try:
            import cv2
            import numpy  # noqa: F401

            # Two is as fast as four here and leaves cores for the encoders.
            cv2.setNumThreads(2)
            _CV = True
        except Exception:
            _CV = False
    return _CV


def accept_sample(cl, cr) -> dict:
    if not cal["running"]:
        return cal_status()
    if not cl or not cr or len(cl) < 8 or len(cr) < 8:
        cal["last_ok"] = False
        cal["hint"] = "Board not complete in both eyes. Fill more of the frame, keep 1.00 m."
        return cal_status()
    if len(cl) != len(cr):
        cl = [(sum(p[0] for p in cl) / len(cl), sum(p[1] for p in cl) / len(cl))]
        cr = [(sum(p[0] for p in cr) / len(cr), sum(p[1] for p in cr) / len(cr))]
    dxi = [a[0] - b[0] for a, b in zip(cl, cr)]
    dyi = [a[1] - b[1] for a, b in zip(cl, cr)]
    dx = _median(dxi)
    dy = _median(dyi)
    if dx <= 1.0 and -dx > 1.0:
        cl, cr = cr, cl
        dx, dy = -dx, -dy
    if dx <= 1.0:
        cal["last_ok"] = False
        cal["last_l"], cal["last_r"] = cl, cr
        cal["hint"] = "Board found, but stereo disparity is too small. Hold at 1.00 m."
        return cal_status()
    now = time.time()
    z = zone_of(cl)
    prev = cal["samples"][-1] if cal["samples"] else None
    if prev and prev.get("zone") == z and now - prev.get("t", 0) < 0.45:
        cal["last_ok"] = True
        cal["last_dx"], cal["last_dy"] = dx, dy
        cal["last_l"], cal["last_r"] = cl, cr
        return cal_status()
    cal["zones"][z] = cal["zones"].get(z, 0) + 1
    cal["samples"].append({"dx": dx, "dy": dy, "n": len(cl), "t": now, "zone": z})
    cal["good"] = len(cal["samples"])
    cal["next_zone"] = next_zone()
    zneed = sum(1 for k in REQUIRED_ZONES if cal["zones"].get(k))
    cal["last_ok"] = True
    cal["last_dx"], cal["last_dy"] = dx, dy
    cal["last_l"], cal["last_r"] = cl, cr
    cal["last_t"] = now
    cal["msg"] = "locked %s  d=%.1f px  %d frames  %d/5 zones" % (z, dx, cal["good"], zneed)
    nxt = cal["next_zone"]
    cal["hint"] = ZONE_HINT.get(nxt, "All five zones have a sample. Press Stop & save, or keep moving.")
    if cal["good"] >= cal["need"] and zneed >= 5:
        try:
            compute_calib()
            cal["running"] = False
            cal["hint"] = "Calibration saved on the NPU. You can go back to live stereo."
        except Exception as exc:
            cal["msg"] = "compute failed: %s" % exc
    return cal_status()


def compute_calib() -> dict:
    samples = cal["samples"]
    if len(samples) < 3:
        raise ValueError("need at least 3 good frames")
    dxs = [s["dx"] for s in samples]
    dys = [s["dy"] for s in samples]
    dx = _median(dxs)
    dy = _median(dys)
    if dx <= 1.0:
        raise ValueError("disparity at 1 m is too small or inverted (%.2f px)" % dx)
    dist = float(cal["distance_mm"])
    f_px = dx * dist / BASELINE_MM
    result = {
        "left": "cam0",
        "right": "cam1",
        "baseline_mm": BASELINE_MM,
        "distance_mm": dist,
        "cols": cal["cols"],
        "rows": cal["rows"],
        "square_mm": cal["square_mm"],
        "d_at_1m": dx,
        "dy": dy,
        "f_px": f_px,
        "samples": len(samples),
        "w": W,
        "h": H,
    }
    obs = shared.get("npu_obs") or {}
    npu = {
        "distance_mm": dist,
        "baseline_mm": BASELINE_MM,
        "f_px": f_px,
        "d_at_1m": dx,
        "lo": obs.get("lo"),
        "hi": obs.get("hi"),
        "center": obs.get("center"),
        "invert": True,
    }
    result["npu_depth"] = npu
    try:
        _npu_cal_save(npu)
    except OSError:
        pass
    save_calib(result)
    cal["msg"] = "saved f=%.1f px  d@1m=%.2f  dy=%.2f" % (f_px, dx, dy)
    return result


def _gray1920(nv12):
    return bytes(nv12[: CAM_W * CAM_H])


def find_board_cv(gray, cols: int, rows: int):
    """On-board lock on 1920 Y. OpenCV first, numpy saddles as fallback."""
    try:
        import numpy as np
    except Exception:
        return find_chessboard(gray, cols, rows)
    img = np.frombuffer(gray, dtype=np.uint8).reshape(CAM_H, CAM_W)
    try:
        import cv2
    except Exception:
        cv2 = None
    sizes = ((cols, rows), (rows, cols))
    if cv2 is not None:
        flags = (
            cv2.CALIB_CB_ADAPTIVE_THRESH
            | cv2.CALIB_CB_NORMALIZE_IMAGE
            | cv2.CALIB_CB_FAST_CHECK
        )
        work = img
        if img.shape[1] > 1400:
            work = cv2.resize(img, (960, 600), interpolation=cv2.INTER_AREA)
        try:
            clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
            work = clahe.apply(work)
        except Exception:
            pass
        scale = img.shape[1] / float(work.shape[1])
        for c, r in sizes[:2]:
            ok, corners = cv2.findChessboardCorners(work, (c, r), flags)
            if not ok and hasattr(cv2, "findChessboardCornersSB"):
                ok, corners = cv2.findChessboardCornersSB(
                    work, (c, r), cv2.CALIB_CB_NORMALIZE_IMAGE
                )
            if ok and corners is not None:
                cv2.cornerSubPix(
                    work,
                    corners,
                    (5, 5),
                    (-1, -1),
                    (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 20, 0.03),
                )
                pts = corners.reshape(-1, 2) * scale
                return [(float(p[0]), float(p[1])) for p in pts]
    return find_board_np(img, cols, rows)


def find_board_np(img, cols: int, rows: int):
    """Vectorized saddles on a 960-wide view. Accepts a partial grid."""
    try:
        import numpy as np
    except Exception:
        return None
    small = img[::2, ::2]
    sh, sw = small.shape
    r = 4
    tl = small[:-r, :-r].astype(np.int16)
    tr = small[:-r, r:].astype(np.int16)
    bl = small[r:, :-r].astype(np.int16)
    br = small[r:, r:].astype(np.int16)
    h = min(tl.shape[0], tr.shape[0], bl.shape[0], br.shape[0])
    w = min(tl.shape[1], tr.shape[1], bl.shape[1], br.shape[1])
    tl, tr, bl, br = tl[:h, :w], tr[:h, :w], bl[:h, :w], br[:h, :w]
    diag = np.abs((tl + br) - (tr + bl))
    same = np.abs(tl - br) + np.abs(tr - bl)
    score = diag.astype(np.int32) - same
    dark = (tl < 128) & (br < 128) & (tr > 128) & (bl > 128)
    light = (tl > 128) & (br > 128) & (tr < 128) & (bl < 128)
    ys, xs = np.where((diag > 28) & (same < 50) & (score > 8) & (dark | light))
    if len(xs) < 12:
        return None
    order = np.argsort(score[ys, xs])[::-1]
    pts = []
    for i in order[:220]:
        x, y = int(xs[i]), int(ys[i])
        if any((x - px) * (x - px) + (y - py) * (y - py) < 36 for px, py in pts):
            continue
        pts.append((x, y))
    if len(pts) < 12:
        return None
    # scale back to 1920
    out = [(p[0] * 2.0 + r, p[1] * 2.0 + r) for p in pts[: max(cols * rows, 24)]]
    return out


def focus_meter():
    global FOCUS
    if FOCUS is None:
        import ego_mtf

        FOCUS = ego_mtf.FocusMeter()
    return FOCUS


def focus_loop() -> None:
    """ISO 12233 measurement runs on the live 1920 NV12 frame while the focus test is open."""
    while True:
        meter = FOCUS
        if meter is None or not meter.running:
            time.sleep(0.08)
            continue
        shared["want_raw"] = time.monotonic()
        left, right = eyes()
        need = CAM_FRAME
        if not left or not right or len(left) < need or len(right) < need:
            time.sleep(0.03)
            continue
        # Copy the NV12 frame. Color needs the chroma plane, and the grab ring
        # can reuse the slot during the measurement.
        yl = bytes(left[:need])
        yr = bytes(right[:need])
        meter.update(yl, yr)
        time.sleep(0.04)


def cal_loop() -> None:
    """Checkerboard lock runs on the board from the live 1920 NV12 Y plane."""
    seen = None
    while True:
        if not cal["running"]:
            if not cal.get("result"):
                cal["hint"] = "Live preview is on. Press Start, then move the device around the board."
            time.sleep(0.08)
            continue
        if shared.get("sensor") == "AR0235":
            a, b = shared.get("cal_" + LEFT_KEY), shared.get("cal_" + RIGHT_KEY)
            if not a or not b or abs(a[0] - b[0]) > 18_000_000 or (a[0], b[0]) == seen:
                time.sleep(0.02)
                continue
            seen = a[0], b[0]
            left, right = a[1], b[1]
        else:
            left, right = eyes()
        if not left or not right:
            cal["hint"] = "Waiting for both cameras…"
            time.sleep(0.03)
            continue
        cl = find_board_cv(_gray1920(left), cal["cols"], cal["rows"]) or []
        cr = find_board_cv(_gray1920(right), cal["cols"], cal["rows"]) or []
        if cl and cr:
            accept_sample(cl, cr)
        elif time.time() - float(cal.get("last_t") or 0) > 1.4:
            cal["last_ok"] = False
            cal["hint"] = (
                "NPU is searching the whole frame. Hold the 11×8 board upright, "
                "facing both cameras, at 1.00 m, filling most of both images — not on the floor."
            )
        time.sleep(0.05)


class TurboEnc:
    def __init__(self, w: int, h: int, q: int = 70) -> None:
        self.w, self.h, self.q = w, h, q
        lib = CDLL(TJ)
        lib.tjInitCompress.restype = c_void_p
        lib.tjCompressFromYUVPlanes.restype = c_int
        lib.tjCompressFromYUVPlanes.argtypes = [
            c_void_p,
            POINTER(POINTER(c_ubyte)),
            c_int,
            POINTER(c_int),
            c_int,
            c_int,
            POINTER(c_void_p),
            POINTER(c_ulong),
            c_int,
            c_int,
        ]
        lib.tjDestroy.argtypes = [c_void_p]
        lib.tjFree.argtypes = [c_void_p]
        self.lib = lib
        self.hnd = lib.tjInitCompress()
        if not self.hnd:
            raise OSError("tjInitCompress")
        self.lk = threading.Lock()
        uvn = (w * h) // 4
        self._u = bytearray(uvn)
        self._v = bytearray(uvn)
        self._u_c = (c_ubyte * uvn).from_buffer(self._u)
        self._v_c = (c_ubyte * uvn).from_buffer(self._v)

    def encode(self, nv12) -> bytes:
        w, h = self.w, self.h
        ysz = w * h
        if isinstance(nv12, bytearray):
            src = nv12
        elif isinstance(nv12, memoryview) and not nv12.readonly:
            src = nv12
        else:
            src = bytearray(nv12)
        y = (c_ubyte * ysz).from_buffer(src)
        uv_len = ysz // 2
        try:
            import numpy as np

            uv = np.frombuffer(src, dtype=np.uint8, count=uv_len, offset=ysz)
            np.frombuffer(self._u, dtype=np.uint8)[:] = uv[0::2]
            np.frombuffer(self._v, dtype=np.uint8)[:] = uv[1::2]
            u = self._u_c
            v = self._v_c
        except Exception:
            uv = src[ysz : ysz + uv_len]
            self._u[:] = uv[0::2]
            self._v[:] = uv[1::2]
            u = self._u_c
            v = self._v_c
        planes = (POINTER(c_ubyte) * 3)(
            cast(y, POINTER(c_ubyte)),
            cast(u, POINTER(c_ubyte)),
            cast(v, POINTER(c_ubyte)),
        )
        strides = (c_int * 3)(w, w // 2, w // 2)
        jpeg_buf = c_void_p()
        jpeg_size = c_ulong(0)
        with self.lk:
            rc = self.lib.tjCompressFromYUVPlanes(
                self.hnd,
                planes,
                w,
                strides,
                h,
                2,
                byref(jpeg_buf),
                byref(jpeg_size),
                self.q,
                2048,
            )
        if rc != 0 or not jpeg_buf.value:
            return b""
        try:
            return string_at(jpeg_buf, jpeg_size.value)
        finally:
            self.lib.tjFree(jpeg_buf)


class FfmpegEnc:
    def __init__(self, w: int, h: int) -> None:
        self.proc = subprocess.Popen(
            [
                "ffmpeg", "-hide_banner", "-loglevel", "error",
                "-fflags", "nobuffer", "-flags", "low_delay",
                "-f", "rawvideo", "-pix_fmt", "nv12",
                "-video_size", f"{w}x{h}", "-framerate", "30", "-i", "-",
                "-q:v", "8", "-f", "mjpeg", "-flush_packets", "1", "pipe:1",
            ],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            bufsize=0,
        )
        self.jpg = b""
        self.pending = None
        self.ev = threading.Event()
        self.lk = threading.Lock()
        threading.Thread(target=self._out, daemon=True).start()
        threading.Thread(target=self._in, daemon=True).start()

    def _out(self) -> None:
        buf = b""
        assert self.proc.stdout is not None
        while True:
            chunk = self.proc.stdout.read(8192)
            if not chunk:
                break
            buf += chunk
            while True:
                a = buf.find(b"\xff\xd8")
                bpos = buf.find(b"\xff\xd9")
                if a < 0 or bpos < 0 or bpos < a:
                    if a > 0:
                        buf = buf[a:]
                    if len(buf) > 2_000_000:
                        buf = buf[-200000:]
                    break
                jpg = buf[a : bpos + 2]
                buf = buf[bpos + 2 :]
                with self.lk:
                    self.jpg = jpg

    def _in(self) -> None:
        while True:
            self.ev.wait()
            self.ev.clear()
            with self.lk:
                raw = self.pending
                self.pending = None
            if not raw:
                continue
            try:
                assert self.proc.stdin is not None
                self.proc.stdin.write(raw)
                self.proc.stdin.flush()
            except Exception:
                return

    def push(self, raw) -> None:
        with self.lk:
            self.pending = bytes(raw) if not isinstance(raw, (bytes, bytearray)) else raw
        self.ev.set()

    def get(self) -> bytes:
        with self.lk:
            return self.jpg


def make_enc(w: int, h: int, q: int = 70):
    if w * h <= 1280 * 800:
        try:
            return MppEnc(w, h, q)
        except Exception as exc:
            print("mpp enc %dx%d %s" % (w, h, exc), flush=True)
    try:
        return TurboEnc(w, h, q)
    except Exception:
        return FfmpegEnc(w, h)


class MppEnc:
    """Hardware JPEG. A 640x400 frame encodes in a few milliseconds."""

    def __init__(self, w: int, h: int, q: int = 70) -> None:
        self.w, self.h, self.q = int(w), int(h), int(q)
        self.n = self.w * self.h * 3 // 2
        lib = ctypes.CDLL("/oem/usr/lib/librockchip_mpp.so", mode=ctypes.RTLD_GLOBAL)
        lib.mpp_create.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.POINTER(ctypes.c_void_p)]
        lib.mpp_create.restype = ctypes.c_int
        lib.mpp_init.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int]
        lib.mpp_init.restype = ctypes.c_int
        lib.mpp_enc_cfg_init.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
        lib.mpp_enc_cfg_init.restype = ctypes.c_int
        lib.mpp_enc_cfg_set_s32.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
        lib.mpp_enc_cfg_set_s32.restype = ctypes.c_int
        lib.mpp_buffer_group_get.argtypes = [
            ctypes.POINTER(ctypes.c_void_p), ctypes.c_int, ctypes.c_int, ctypes.c_char_p, ctypes.c_char_p,
        ]
        lib.mpp_buffer_group_get.restype = ctypes.c_int
        lib.mpp_buffer_get_with_tag.argtypes = [
            ctypes.c_void_p, ctypes.POINTER(ctypes.c_void_p), ctypes.c_size_t, ctypes.c_char_p, ctypes.c_char_p,
        ]
        lib.mpp_buffer_get_with_tag.restype = ctypes.c_int
        lib.mpp_buffer_get_ptr_with_caller.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
        lib.mpp_buffer_get_ptr_with_caller.restype = ctypes.c_void_p
        lib.mpp_frame_init.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
        lib.mpp_frame_init.restype = ctypes.c_int
        lib.mpp_frame_set_width.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
        lib.mpp_frame_set_height.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
        lib.mpp_frame_set_hor_stride.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
        lib.mpp_frame_set_ver_stride.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
        lib.mpp_frame_set_fmt.argtypes = [ctypes.c_void_p, ctypes.c_int]
        lib.mpp_frame_set_buffer.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
        lib.mpp_packet_init.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_void_p, ctypes.c_size_t]
        lib.mpp_packet_init.restype = ctypes.c_int
        lib.mpp_packet_get_pos.argtypes = [ctypes.c_void_p]
        lib.mpp_packet_get_pos.restype = ctypes.c_void_p
        lib.mpp_packet_get_length.argtypes = [ctypes.c_void_p]
        lib.mpp_packet_get_length.restype = ctypes.c_size_t
        lib.mpp_packet_set_length.argtypes = [ctypes.c_void_p, ctypes.c_size_t]
        lib.mpp_packet_deinit.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
        lib.mpp_packet_deinit.restype = ctypes.c_int
        ctx = ctypes.c_void_p()
        mpi = ctypes.c_void_p()
        if lib.mpp_create(ctypes.byref(ctx), ctypes.byref(mpi)) != 0 or not mpi.value:
            raise OSError("mpp_create")
        if lib.mpp_init(ctx, 1, 8) != 0:
            raise OSError("mpp_init")
        control = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p)(
            ctypes.cast(mpi.value + (8 + 13 * 8), ctypes.POINTER(ctypes.c_void_p))[0]
        )
        cfg = ctypes.c_void_p()
        if lib.mpp_enc_cfg_init(ctypes.byref(cfg)) != 0:
            raise OSError("mpp cfg")
        control(ctx, 0x00320002, cfg)
        for name, val in (
            ("prep:width", self.w),
            ("prep:height", self.h),
            ("prep:hor_stride", self.w),
            ("prep:ver_stride", self.h),
            ("prep:format", 0),
            ("codec:type", 8),
            ("jpeg:q_factor", self.q),
            ("jpeg:qf_min", 10),
            ("jpeg:qf_max", 95),
            ("rc:mode", 2),
        ):
            lib.mpp_enc_cfg_set_s32(cfg, name.encode(), int(val))
        if control(ctx, 0x00320001, cfg) != 0:
            raise OSError("mpp cfg set")
        timeout = ctypes.c_int64(1000)
        control(ctx, 0x00200006, ctypes.byref(timeout))
        control(ctx, 0x00200007, ctypes.byref(timeout))
        grp = ctypes.c_void_p()
        if lib.mpp_buffer_group_get(ctypes.byref(grp), 4, 0, b"ego", b"srv") != 0:
            raise OSError("mpp group")
        buf = ctypes.c_void_p()
        if lib.mpp_buffer_get_with_tag(grp, ctypes.byref(buf), self.n, b"ego", b"srv") != 0:
            raise OSError("mpp buffer")
        ptr = lib.mpp_buffer_get_ptr_with_caller(buf, b"srv")
        if not ptr:
            raise OSError("mpp ptr")
        frame = ctypes.c_void_p()
        if lib.mpp_frame_init(ctypes.byref(frame)) != 0:
            raise OSError("mpp frame")
        lib.mpp_frame_set_width(frame, self.w)
        lib.mpp_frame_set_height(frame, self.h)
        lib.mpp_frame_set_hor_stride(frame, self.w)
        lib.mpp_frame_set_ver_stride(frame, self.h)
        lib.mpp_frame_set_fmt(frame, 0)
        lib.mpp_frame_set_buffer(frame, buf)
        self.hold = bytearray(max(self.w * self.h, 262144))
        self.hold_p = (ctypes.c_uint8 * len(self.hold)).from_buffer(self.hold)
        packet = ctypes.c_void_p()
        if lib.mpp_packet_init(ctypes.byref(packet), ctypes.cast(self.hold_p, ctypes.c_void_p), len(self.hold)) != 0:
            raise OSError("mpp packet")
        self.lib = lib
        self.ctx = ctx
        self.ptr = ptr
        self.frame = frame
        self.own_buf = buf
        self.packet = packet
        self.base_packet = packet.value
        self.control = control
        self.put = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p)(
            ctypes.cast(mpi.value + (8 + 4 * 8), ctypes.POINTER(ctypes.c_void_p))[0]
        )
        self.get = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p, ctypes.POINTER(ctypes.c_void_p))(
            ctypes.cast(mpi.value + (8 + 5 * 8), ctypes.POINTER(ctypes.c_void_p))[0]
        )
        self._pkt_ref = ctypes.byref(self.packet)
        self._info_cls = type(
            "MppBufInfo",
            (ctypes.Structure,),
            {"_fields_": [
                ("type", ctypes.c_int),
                ("size", ctypes.c_size_t),
                ("ptr", ctypes.c_void_p),
                ("hnd", ctypes.c_void_p),
                ("fd", ctypes.c_int),
                ("index", ctypes.c_int),
            ]},
        )
        self.buf_import = lib.mpp_buffer_import_with_tag
        self.buf_import.argtypes = [
            ctypes.c_void_p, ctypes.POINTER(self._info_cls), ctypes.POINTER(ctypes.c_void_p),
            ctypes.c_char_p, ctypes.c_char_p,
        ]
        self.buf_import.restype = ctypes.c_int
        self.buf_put = lib.mpp_buffer_put_with_caller
        self.buf_put.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
        self.buf_put.restype = ctypes.c_int
        self._dma_lock = threading.Lock()

    def encode(self, nv12) -> bytes:
        n = self.n
        if nv12 is None or len(nv12) < n:
            return b""
        if isinstance(nv12, bytearray):
            src = nv12
        else:
            src = bytearray(nv12[:n])
        holder = (ctypes.c_uint8 * n).from_buffer(src)
        ctypes.memmove(self.ptr, ctypes.addressof(holder), n)
        self.lib.mpp_packet_set_length(self.packet, 0)
        if self.put(self.ctx, self.frame) != 0 or self.get(self.ctx, self._pkt_ref) != 0:
            return b""
        pos = self.lib.mpp_packet_get_pos(self.packet)
        length = int(self.lib.mpp_packet_get_length(self.packet))
        if not pos or length <= 0 or length > len(self.hold):
            jpg = b""
        else:
            jpg = ctypes.string_at(pos, length)
        if self.packet.value != self.base_packet:
            # MPP's encode_get_packet overwrites the pointer with a packet of its own. Free that one
            # and point back at our packet (its buffer is self.hold). Making a new one each time
            # leaked the old one: ~450 B per encode, ~95 MB/h at 2 x 30 fps (2026-11-29 soak).
            self.lib.mpp_packet_deinit(ctypes.byref(self.packet))
            self.packet.value = self.base_packet
        return jpg

    def encode_fd(self, fd: int, size: int) -> bytes:
        """Encode a camera DMA buffer. The hardware reads it. No full-frame copy."""
        if fd < 0 or size < self.n:
            return b""
        info = self._info_cls()
        info.type = 2
        info.size = int(size)
        info.fd = int(fd)
        imported = ctypes.c_void_p()
        with self._dma_lock:
            rc = self.buf_import(None, ctypes.byref(info), ctypes.byref(imported), b"ego", b"srv")
            if rc != 0 or not imported.value:
                return b""
            try:
                self.lib.mpp_frame_set_buffer(self.frame, imported)
                self.lib.mpp_packet_set_length(self.packet, 0)
                if self.put(self.ctx, self.frame) != 0 or self.get(self.ctx, self._pkt_ref) != 0:
                    return b""
                pos = self.lib.mpp_packet_get_pos(self.packet)
                length = int(self.lib.mpp_packet_get_length(self.packet))
                if not pos or length <= 0 or length > len(self.hold):
                    jpg = b""
                else:
                    jpg = ctypes.string_at(pos, length)
                if self.packet.value != self.base_packet:
                    # See encode(): free MPP's packet, keep ours.
                    self.lib.mpp_packet_deinit(ctypes.byref(self.packet))
                    self.packet.value = self.base_packet
                return jpg
            finally:
                self.lib.mpp_frame_set_buffer(self.frame, self.own_buf)
                self.buf_put(imported, b"srv")


def _live_wh() -> tuple:
    raw = str(shared.get("res") or "1920x1200")
    if raw == "1280x800":
        return 1280, 800
    if raw == "960x600":
        return 960, 600
    return CAM_W, CAM_H


_scale_lib = None
_scale_bad = False
_scale_bufs: dict = {}


def _scale_live(cam: str, fd: int, size: int, dw: int, dh: int):
    """Hardware scale of the camera buffer. None means use the CPU path."""
    global _scale_lib, _scale_bad
    if _scale_bad or fd < 0:
        return None
    if _scale_lib is None:
        try:
            ctypes.CDLL("/oem/usr/lib/librga.so", mode=ctypes.RTLD_GLOBAL)
            lib = ctypes.CDLL("/userdata/libego_scale.so")
            lib.ego_scale_nv12.argtypes = [
                ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int,
                ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int,
            ]
            lib.ego_scale_nv12.restype = ctypes.c_int
            _scale_lib = lib
        except OSError as exc:
            _scale_bad = True
            print("scale lib", exc, flush=True)
            return None
    need = dw * dh * 3 // 2
    buf = _scale_bufs.get((cam, dw, dh))
    if buf is None or len(buf) != need:
        buf = bytearray(need)
        _scale_bufs[(cam, dw, dh)] = buf
    holder = (ctypes.c_uint8 * need).from_buffer(buf)
    rc = _scale_lib.ego_scale_nv12(
        int(fd), int(size), CAM_W, CAM_H, ctypes.addressof(holder), int(dw), int(dh),
        0 if cam == "cam0" else 1,
    )
    if rc <= 0:
        if not getattr(_scale_live, "told", False):
            _scale_live.told = True
            print("scale rc", rc, flush=True)
        return None
    return buf


def _preview_fit(src, dw: int, dh: int) -> bytearray:
    """Shrink a 1920x1200 NV12 frame to the size selected on the page."""
    import numpy as np

    y = np.frombuffer(src, dtype=np.uint8, count=CAM_W * CAM_H).reshape(CAM_H, CAM_W)
    pairs = np.frombuffer(
        src, dtype=np.uint8, count=CAM_W * CAM_H // 2, offset=CAM_W * CAM_H
    ).reshape(CAM_H // 2, CAM_W // 2, 2)
    if CAM_W % dw == 0 and CAM_H % dh == 0:
        xs, ys = CAM_W // dw, CAM_H // dh
        ysamp = np.ascontiguousarray(y[::ys, ::xs])
        ps = np.ascontiguousarray(pairs[::ys, ::xs])
    else:
        import cv2

        # A full-frame resize fills the memory bus and the camera drops frames.
        # Halve first, then scale the small picture. One thread, so it stays off the other cores.
        cv2.setNumThreads(1)
        y2 = np.ascontiguousarray(y[::2, ::2])
        p2 = np.ascontiguousarray(pairs[::2, ::2])
        ysamp = cv2.resize(y2, (dw, dh), interpolation=cv2.INTER_LINEAR)
        ps = cv2.resize(p2, (dw // 2, dh // 2), interpolation=cv2.INTER_LINEAR)
    out = np.empty(((dh * 3) // 2, dw), dtype=np.uint8)
    out[:dh] = ysamp
    out[dh:] = np.ascontiguousarray(ps).reshape(dh // 2, dw)
    return bytearray(np.ascontiguousarray(out))


def scale_nv12_live(src) -> bytearray:
    try:
        import numpy as np

        y = np.frombuffer(src, dtype=np.uint8, count=CAM_W * CAM_H).reshape(CAM_H, CAM_W)[::3, ::3]
        # Step whole U/V pairs. A byte step of 3 pairs U from one pixel with V from the next.
        pairs = np.frombuffer(
            src, dtype=np.uint16, offset=CAM_W * CAM_H, count=(CAM_W * CAM_H) // 4
        ).reshape(CAM_H // 2, CAM_W // 2)[::3, ::3]
        pairs = np.ascontiguousarray(pairs)
        out = np.empty((LIVE_H + LIVE_H // 2, LIVE_W), dtype=np.uint8)
        out[:LIVE_H] = y
        out[LIVE_H:] = pairs.view(np.uint8).reshape(LIVE_H // 2, LIVE_W)
        return bytearray(np.ascontiguousarray(out))
    except Exception:
        return scale_nv12(src, CAM_W, CAM_H, LIVE_W, LIVE_H)


def scale_nv12(src, sw: int, sh: int, dw: int, dh: int) -> bytearray:
    xs, ys = sw // dw, sh // dh
    out = bytearray(dw * dh * 3 // 2)
    ysrc = memoryview(src)[: sw * sh]
    d = 0
    for j in range(0, sh, ys):
        out[d : d + dw] = ysrc[j * sw : (j + 1) * sw : xs]
        d += dw
    uv_in = memoryview(src)[sw * sh :].cast("H")
    uv_out = memoryview(out)[dw * dh :].cast("H")
    suw, duw = sw // 2, dw // 2
    od = 0
    for j in range(0, sh // 2, ys):
        uv_out[od : od + duw] = uv_in[j * suw : (j + 1) * suw : xs]
        od += duw
    return out


def _ps_has(name: str) -> bool:
    try:
        out = subprocess.check_output(["ps"], timeout=2)
        blob = out if isinstance(out, str) else out.decode("utf-8", "ignore")
        return name in blob
    except Exception:
        return False


def _isp_blocks_on() -> bool:
    def awb(path: str) -> bool:
        try:
            return "AWBGAIN    ON" in open(path, "r").read()
        except Exception:
            return False

    return awb("/proc/rkisp-vir0") and awb("/proc/rkisp-vir2")


def _start_3a(env: dict) -> None:
    log = open("/tmp/rkaiq.log", "wb")
    subprocess.Popen(
        ["/oem/usr/bin/rkaiq_3A_server", "--silent"],
        stdin=subprocess.DEVNULL,
        stdout=log,
        stderr=subprocess.STDOUT,
        env=env,
        start_new_session=True,
    )
    shared["_isp_started_t"] = time.monotonic()


def ensure_companions() -> None:
    """Keep RKAIQ 3A and the IMU HUD alive. Reattach 3A if ISP blocks dropped."""
    # Reading the ISP state or restarting 3A during a take makes one camera drop frames.
    if shared.get("rec_on"):
        return
    env = os.environ.copy()
    env["PATH"] = "/oem/usr/bin:/usr/sbin:/sbin:/usr/bin:/bin:" + env.get("PATH", "")
    env["LD_LIBRARY_PATH"] = "/oem/usr/lib:/oem/lib:" + env.get("LD_LIBRARY_PATH", "")
    env.pop("LD_PRELOAD", None)
    if not _ps_has("rkaiq_3A_server"):
        try:
            _start_3a(env)
            print("isp: started rkaiq_3A_server", flush=True)
        except Exception as exc:
            print("isp start", exc, flush=True)
    elif (
        shared.get("cam0")
        and shared.get("cam1")
        and not _isp_blocks_on()
        and time.monotonic() - float(shared.get("_isp_started_t") or 0) > 5.0
        and int(shared.get("_isp_kick") or 0) < 2
    ):
        try:
            subprocess.call(
                ["killall", "rkaiq_3A_server"],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            time.sleep(0.5)
            _start_3a(env)
            shared["_isp_kick"] = int(shared.get("_isp_kick") or 0) + 1
            print("isp: reattached rkaiq_3A_server", flush=True)
        except Exception as exc:
            print("isp reattach", exc, flush=True)
    elif _isp_blocks_on():
        shared["_isp_kick"] = 0
    if not _ps_has("ego_imu_hud"):
        try:
            try:
                import ego_time
                env["TZ"] = ego_time.load_tz()
            except Exception:
                env["TZ"] = "UTC-8"
            log = open("/tmp/ego-imu.log", "ab")
            subprocess.Popen(
                ["/usr/bin/python3", "/userdata/ego_imu_hud.py"],
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=subprocess.STDOUT,
                env=env,
                start_new_session=True,
            )
            print("imu: started ego_imu_hud", flush=True)
        except Exception as exc:
            print("imu start", exc, flush=True)


def companion_loop() -> None:
    while True:
        try:
            ensure_companions()
        except Exception as exc:
            print("companion", exc, flush=True)
        time.sleep(3)


_V4L_REQ = 20
_V4L_BUF = 88
_V4L_PLANE = 64
_V4L_MPLANE = 9
_V4L_MMAP = 1


def _v4l_ioc(direction: int, nr: int, size: int) -> int:
    return (direction << 30) | (size << 16) | (ord("V") << 8) | nr


_VIDIOC_REQBUFS = _v4l_ioc(3, 8, _V4L_REQ)
_VIDIOC_QUERYBUF = _v4l_ioc(3, 9, _V4L_BUF)
_VIDIOC_QBUF = _v4l_ioc(3, 15, _V4L_BUF)
_VIDIOC_DQBUF = _v4l_ioc(3, 17, _V4L_BUF)
_VIDIOC_STREAMON = _v4l_ioc(1, 18, 4)
_VIDIOC_STREAMOFF = _v4l_ioc(1, 19, 4)
_VIDIOC_EXPBUF = _v4l_ioc(3, 16, 64)


def _v4l_mono_ns(buf) -> int:
    """Capture time from the camera buffer. It stays correct if encode runs long."""
    for offset in (24, 20):
        try:
            sec, usec = struct.unpack_from("qq", buf, offset)
        except struct.error:
            continue
        if sec > 0 and 0 <= usec < 1000000:
            return int(sec) * 1_000_000_000 + int(usec) * 1000
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC)


def _v4l_buf(index: int, plane) -> bytearray:
    buf = bytearray(_V4L_BUF)
    struct.pack_into("I", buf, 0, index)
    struct.pack_into("I", buf, 4, _V4L_MPLANE)
    struct.pack_into("I", buf, 60, _V4L_MMAP)
    struct.pack_into("Q", buf, 64, ctypes.addressof(plane))
    struct.pack_into("I", buf, 72, 1)
    return buf


def _grab_note(key: str, now_f: float) -> None:
    shared[key + "_t"] = now_f
    if not shared.get(key + "_tf"):
        shared[key + "_tf"] = now_f
    shared[key + "_n"] = int(shared.get(key + "_n") or 0) + 1
    base_f = float(shared[key + "_tf"])
    if now_f - base_f >= 1.0:
        rate = shared[key + "_n"] / (now_f - base_f)
        shared[key + "_fps"] = rate
        shared[key + "_n"] = 0
        shared[key + "_tf"] = now_f
        if key == "cam0" or not shared.get("cam0_fps"):
            shared["color_fps"] = rate


def _grab_yield_fifo(dev: str, key: str) -> None:
    """Hand both cameras to the recorder for one take, then return them."""
    fifo = "/tmp/%s.nv12" % key
    try:
        os.remove(fifo)
    except OSError:
        pass
    os.mkfifo(fifo)
    used = int(shared.get("cap_fps") or CAP_FPS)
    proc = subprocess.Popen(
        [
            "v4l2-ctl", "-d", dev,
            "--set-fmt-video=width=%d,height=%d,pixelformat=NV12" % (CAM_W, CAM_H),
            "--set-parm=%d" % used,
            "--stream-mmap=8", "--stream-skip=4",
            "--stream-to=%s" % fifo, "--stream-poll",
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )
    fd = -1
    try:
        fd = os.open(fifo, os.O_RDONLY | os.O_NONBLOCK)
        deadline = time.monotonic() + 2.0
        ready = False
        while proc.poll() is None and time.monotonic() < deadline:
            if not shared.get("rec_on"):
                return
            ready_fds, _, _ = select.select([fd], [], [], 0.05)
            if ready_fds:
                ready = True
                break
        if not ready:
            return
        os.set_blocking(fd, True)
        _big_pipe(fd)
        shared["grab_fd_" + key] = fd
        shared["grab_yield_" + key] = True
        while shared.get("rec_on") and proc.poll() is None:
            time.sleep(0.02)
        shared["grab_yield_" + key] = False
        while shared.get("rec_pair") and proc.poll() is None:
            time.sleep(0.02)
    finally:
        shared["grab_yield_" + key] = False
        try:
            os.killpg(proc.pid, 9)
        except OSError:
            try:
                proc.kill()
            except OSError:
                pass
        try:
            proc.wait(timeout=1)
        except Exception:
            pass
        if fd >= 0:
            try:
                os.close(fd)
            except OSError:
                pass


_rate_lock = threading.Lock()
_rate_ready = False
_rate_fps = None


def _arm_rate() -> None:
    """Set the sensor rate before either eye streams. The 3A server holds the control."""
    global _rate_ready, _rate_fps
    with _rate_lock:
        used = int(shared.get("cap_fps") or CAP_FPS)
        if _rate_ready and _rate_fps == used:
            return
        # 60 uses the short frame. 15 and 24 stretch the 30 fps frame to that rate.
        sensor_fps = 60 if used >= 50 else 30
        link = 1 if sensor_fps >= 50 else 0
        vts = int(round(216_000_000 / (2250.0 * float(max(1, used)))))
        vblank = 400 if used >= 50 else max(2000, vts - CAM_H)
        subprocess.call(["killall", "rkaiq_3A_server"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(0.4)
        for sub in ("/dev/v4l-subdev10", "/dev/v4l-subdev5"):
            for args in (
                ["v4l2-ctl", "-d", sub, "--set-subdev-fps", "pad=0,fps=%d" % int(sensor_fps)],
                ["v4l2-ctl", "-d", sub, "--set-ctrl", "vertical_blanking=%d" % vblank],
            ):
                try:
                    subprocess.run(args, timeout=3, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                except (OSError, subprocess.TimeoutExpired):
                    pass
        env = os.environ.copy()
        env["PATH"] = "/oem/usr/bin:/usr/sbin:/sbin:/usr/bin:/bin:" + env.get("PATH", "")
        env["LD_LIBRARY_PATH"] = "/oem/usr/lib:/oem/lib:" + env.get("LD_LIBRARY_PATH", "")
        env.pop("LD_PRELOAD", None)
        try:
            _iq_update(fps=int(used))
        except Exception as exc:
            print("iq fps", exc, flush=True)
        try:
            _start_3a(env)
        except Exception as exc:
            print("3a restart", exc, flush=True)
        if CAM_SYNC is not None:
            try:
                CAM_SYNC.set_fps(float(used))
            except Exception as exc:
                print("sync fps", exc, flush=True)
        # The 3A server rewrites the frame. Put the length and the clock back last.
        for sub in ("/dev/v4l-subdev10", "/dev/v4l-subdev5"):
            for args in (
                ["v4l2-ctl", "-d", sub, "--set-ctrl", "vertical_blanking=%d" % vblank],
                ["v4l2-ctl", "-d", sub, "--set-ctrl", "link_frequency=%d" % link],
                ["v4l2-ctl", "-d", sub, "--set-ctrl", "horizontal_flip=1,vertical_flip=1"],
            ):
                try:
                    subprocess.run(args, timeout=3, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                except (OSError, subprocess.TimeoutExpired):
                    pass
        _rate_ready = True
        _rate_fps = used
        got = []
        try:
            import ego_cam_sync as _sync
            for bus in (3, 6):
                got.append((_sync._i2c_rd(bus, 0x320E) << 8) | _sync._i2c_rd(bus, 0x320F))
        except Exception as exc:
            got = [str(exc)]
        print("sensor rate %d link %d blank %d vts %s" % (used, link, vblank, got), flush=True)

        def _hold_rate(fps: int) -> None:
            time.sleep(0.8)
            if int(shared.get("cap_fps") or 0) != fps:
                return
            if CAM_SYNC is None:
                return
            try:
                CAM_SYNC.set_fps(float(fps))
            except Exception as exc:
                print("hold fps", exc, flush=True)

        threading.Thread(target=_hold_rate, args=(int(used),), daemon=True).start()


def _sched_record(key: str, on: bool) -> None:
    """Keep each eye on its own core while recording, ahead of the page and the stop request."""
    cpu = (2 if key == "cam0" else 3) if on else (0 if key == "cam0" else 1)
    try:
        os.sched_setaffinity(0, {cpu})
    except OSError:
        pass
    try:
        if not getattr(_sched_record, "_ready", False):
            _libc.sched_setscheduler.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.POINTER(ctypes.c_int)]
            _libc.sched_setscheduler.restype = ctypes.c_int
            _sched_record._ready = True
        prio = ctypes.c_int(12 if on else 0)
        _libc.sched_setscheduler(0, 1 if on else 0, ctypes.byref(prio))
    except Exception:
        pass


_wb_lib = None
_wb_lock = threading.Lock()
_wb_ref = [128, 128]
_wb_off = [0, 0]


def _wb_load():
    """Chroma helper. The right sensor is shifted onto the left sensor."""
    global _wb_lib
    if _wb_lib is False:
        return None
    if _wb_lib is not None:
        return _wb_lib
    try:
        lib = ctypes.CDLL("/userdata/libego_wb.so")
        lib.ego_uv_mean.argtypes = [
            ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int,
            ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int),
        ]
        lib.ego_uv_mean.restype = None
        lib.ego_uv_add.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int]
        lib.ego_uv_add.restype = None
        _wb_lib = lib
    except OSError as exc:
        _wb_lib = False
        print("wb lib", exc, flush=True)
        return None
    return _wb_lib


def _wb_mean(buf, w: int, h: int):
    """Average chroma of the real picture, not only the clipped highlights.

    Matching only the brightest pixels left the walls and ceiling on different
    white balances while the lights already agreed.
    """
    ysz = int(w) * int(h)
    if buf is None or w < 8 or h < 8 or len(buf) < ysz + ysz // 2:
        return None
    try:
        import numpy as np
        y = np.frombuffer(buf, dtype=np.uint8, count=ysz).reshape(h, w)
        uv = np.frombuffer(buf, dtype=np.uint8, count=ysz // 2, offset=ysz).reshape(h // 2, w)
        ys = y[::8, ::8]
        uu = uv[::4, 0::8]
        vv = uv[::4, 1::8]
        rows = min(ys.shape[0], uu.shape[0], vv.shape[0])
        cols = min(ys.shape[1], uu.shape[1], vv.shape[1])
        ys = ys[:rows, :cols]
        uu = uu[:rows, :cols].astype(np.int32)
        vv = vv[:rows, :cols].astype(np.int32)
        mask = (ys >= 40) & (ys <= 220)
        if int(mask.sum()) < 64:
            return int(uu.mean()), int(vv.mean())
        return int(uu[mask].mean()), int(vv[mask].mean())
    except Exception as exc:
        if not getattr(_wb_mean, "told", False):
            _wb_mean.told = True
            print("wb mean", type(exc).__name__, exc, flush=True)
    lib = _wb_load()
    if lib is None:
        return None
    hold = ctypes.c_char.from_buffer(buf)
    u = ctypes.c_int()
    v = ctypes.c_int()
    lib.ego_uv_mean(ctypes.addressof(hold), int(w), int(h), 16, ctypes.byref(u), ctypes.byref(v))
    return int(u.value), int(v.value)


def _wb_note(buf, w: int, h: int) -> None:
    _ae_sample(buf, w, h)
    got = _wb_mean(buf, w, h)
    if got is None:
        return
    with _wb_lock:
        _wb_ref[0], _wb_ref[1] = got


def _wb_apply(buf, w: int, h: int):
    """Move the right eye's chroma onto the left eye. buf is a writable NV12."""
    lib = _wb_load()
    if lib is None:
        return buf
    tick = getattr(_wb_apply, "tick", 0) + 1
    _wb_apply.tick = tick
    got = _wb_mean(buf, w, h) if tick % 2 == 1 else None
    if got is not None:
        with _wb_lock:
            du = _wb_ref[0] - got[0]
            dv = _wb_ref[1] - got[1]
            _wb_off[0] = (_wb_off[0] + du) // 2
            _wb_off[1] = (_wb_off[1] + dv) // 2
    with _wb_lock:
        du, dv = _wb_off
    if du or dv:
        n = (w * h) // 2
        hold = ctypes.c_char.from_buffer(buf)
        lib.ego_uv_add(ctypes.addressof(hold) + w * h, n, int(du), int(dv))
    return buf


def _grab_mmap(dev: str, key: str, ring, busy, slot_box) -> None:
    """Read the camera by mapping its buffers. A pipe between v4l2-ctl and
    Python could not carry two 1920x1200 streams at 60."""
    _arm_rate()
    fd = os.open(dev, os.O_RDWR | os.O_NONBLOCK)
    maps = []
    pump_stop = threading.Event()
    work = queue.Queue(maxsize=1)
    try:
        req = bytearray(_V4L_REQ)
        struct.pack_into("III", req, 0, 8, _V4L_MPLANE, _V4L_MMAP)
        fcntl.ioctl(fd, _VIDIOC_REQBUFS, req)
        count = struct.unpack_from("I", req, 0)[0]
        if count < 2:
            return
        planes = []
        src = []
        dma = []
        lengths = []
        for i in range(count):
            plane = (ctypes.c_char * _V4L_PLANE)()
            queued = _v4l_buf(i, plane)
            fcntl.ioctl(fd, _VIDIOC_QUERYBUF, queued)
            raw = bytes(plane)
            length = struct.unpack_from("I", raw, 4)[0]
            offset = struct.unpack_from("I", raw, 8)[0]
            if length < CAM_FRAME:
                return
            mm = mmap.mmap(
                fd, length, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE, offset=offset
            )
            maps.append(mm)
            planes.append(plane)
            src.append(ctypes.addressof(ctypes.c_char.from_buffer(mm)))
            lengths.append(length)
            exp = bytearray(64)
            struct.pack_into("IIII", exp, 0, _V4L_MPLANE, i, 0, 0x80000)
            got = -1
            try:
                fcntl.ioctl(fd, _VIDIOC_EXPBUF, exp)
                got = struct.unpack_from("i", exp, 16)[0]
            except OSError as exc:
                print("expbuf", key, i, exc, flush=True)
            dma.append(got)
            fcntl.ioctl(fd, _VIDIOC_QBUF, queued)
        fcntl.ioctl(fd, _VIDIOC_STREAMON, struct.pack("I", _V4L_MPLANE))
        sub = "/dev/v4l-subdev10" if dev == CAM0 else "/dev/v4l-subdev5"
        subprocess.call(
            ["v4l2-ctl", "-d", sub, "--set-ctrl", "horizontal_flip=1,vertical_flip=1"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        _sensor_pose()
        used = int(shared.get("cap_fps") or CAP_FPS)
        shared["_grab_fps_" + key] = used
        dma_ok = bool(dma) and all(item >= 0 for item in dma)
        print("grab %s dma %s buffers %d" % (key, dma_ok, count), flush=True)
        shared["wb_apply"] = _wb_apply
        shared["wb_note"] = _wb_note
        eye = "ov0" if key == "cam0" else "ov1"
        work = queue.Queue(maxsize=1)
        done = queue.Queue()
        pump_stop = threading.Event()

        def _qbuf(index: int) -> None:
            try:
                fcntl.ioctl(fd, _VIDIOC_QBUF, _v4l_buf(index, planes[index]))
            except OSError:
                pass

        def _pump() -> None:
            try:
                os.sched_setaffinity(0, {2 if key == "cam0" else 3})
            except Exception:
                pass
            enc = None
            made = 0
            t0 = time.monotonic()
            while not pump_stop.is_set():
                try:
                    index = work.get(timeout=0.1)
                except queue.Empty:
                    continue
                if index < 0:
                    break
                shared["pump_busy_" + key] = True
                if shared.get("rec_on"):
                    shared["pump_busy_" + key] = False
                    done.put(index)
                    continue
                if enc is None:
                    enc = shared.get("enc_" + key)
                jpg = b""
                t_enc = time.monotonic()
                lw, lh = _live_wh()
                if (lw, lh) != (CAM_W, CAM_H):
                    small = (shared.get("encs_" + key) or {}).get((lw, lh))
                    if small is not None:
                        try:
                            raw = _scale_live(key, int(dma[index]), int(lengths[index]), lw, lh)
                            if raw is None:
                                raw = _preview_fit(maps[index], lw, lh)
                            if key == "cam1":
                                _wb_note(raw, lw, lh)
                            else:
                                if not isinstance(raw, bytearray):
                                    raw = bytearray(raw)
                                _wb_apply(raw, lw, lh)
                            jpg = small.encode(raw)
                        except Exception as exc:
                            if not shared.get("_fit_err_" + key):
                                shared["_fit_err_" + key] = str(exc)
                                print("preview fit", key, exc, flush=True)
                            jpg = b""
                elif enc is not None and dma_ok:
                    try:
                        if key == "cam1":
                            _wb_note(maps[index], CAM_W, CAM_H)
                            jpg = enc.encode_fd(dma[index], lengths[index])
                        else:
                            scratch = shared.get("_wb_scratch")
                            if not isinstance(scratch, bytearray) or len(scratch) < CAM_FRAME:
                                scratch = bytearray(CAM_FRAME)
                                shared["_wb_scratch"] = scratch
                            ctypes.memmove(
                                ctypes.addressof(ctypes.c_char.from_buffer(scratch)),
                                ctypes.addressof(ctypes.c_char.from_buffer(maps[index])),
                                CAM_FRAME,
                            )
                            _wb_apply(scratch, CAM_W, CAM_H)
                            jpg = enc.encode(scratch)
                    except Exception as exc:
                        if not shared.get("_dma_err_" + key):
                            shared["_dma_err_" + key] = str(exc)
                            print("encode_fd", key, exc, flush=True)
                        jpg = b""
                if not jpg and enc is not None and (lw, lh) == (CAM_W, CAM_H):
                    try:
                        jpg = enc.encode(maps[index])
                    except Exception:
                        jpg = b""
                shared["ej_" + eye] = (time.monotonic() - t_enc) * 1000.0
                jpg = _jpeg_eoi(jpg)
                if jpg:
                    _show_jpg(eye, jpg)
                    shared["fast_jpg"] = True
                    made += 1
                now = time.monotonic()
                if now - t0 >= 1.0:
                    shared["pv_" + eye] = made / (now - t0)
                    made = 0
                    t0 = now
                shared["pump_busy_" + key] = False
                done.put(index)

        pump = threading.Thread(target=_pump, daemon=True)
        pump.start()
        dq_plane = (ctypes.c_char * _V4L_PLANE)()
        while True:
            if shared.get("fps_setup") or shared.get("rec_release"):
                return
            if shared.get("rec_on") and not shared.get("rec_go"):
                shared["grab_held_" + key] = True
                while shared.get("rec_on") and not shared.get("rec_go") and not shared.get("rec_release"):
                    time.sleep(0.005)
                shared["grab_held_" + key] = False
                if not shared.get("rec_on"):
                    continue
            if shared.get("rec_on") and shared.get("rec_go"):
                rec = shared.get("recorder")
                if rec is not None and getattr(rec, "direct", False):
                    shared["grab_yield_" + key] = True
                    fed = 0
                    _sched_record(key, True)
                    try:
                        wait_pump = time.monotonic() + 0.5
                        while shared.get("pump_busy_" + key) and time.monotonic() < wait_pump:
                            time.sleep(0.005)
                        while True:
                            try:
                                finished = done.get_nowait()
                            except queue.Empty:
                                break
                            _qbuf(finished)
                        shared["grab_ready_" + key] = True
                        wait_both = time.monotonic() + 0.5
                        while shared.get("rec_on") and not shared.get("rec_release") and time.monotonic() < wait_both:
                            if shared.get("grab_ready_cam0") and shared.get("grab_ready_cam1"):
                                break
                            time.sleep(0.002)
                        if not shared.get("rec_arm"):
                            shared["rec_arm"] = time.monotonic() + 0.05
                        while shared.get("rec_on") and time.monotonic() < float(shared.get("rec_arm") or 0):
                            time.sleep(0.002)
                        drain_until = time.monotonic() + 0.02
                        while time.monotonic() < drain_until and shared.get("rec_on"):
                            ready, _, _ = select.select([fd], [], [], 0)
                            if not ready:
                                break
                            dq = _v4l_buf(0, dq_plane)
                            try:
                                fcntl.ioctl(fd, _VIDIOC_DQBUF, dq)
                            except OSError:
                                break
                            idx = struct.unpack_from("I", dq, 0)[0]
                            try:
                                fcntl.ioctl(fd, _VIDIOC_QBUF, _v4l_buf(idx, planes[idx]))
                            except OSError:
                                pass
                        def _gate(t_ns):
                            seq = 0
                            if CAM_SYNC is not None and getattr(CAM_SYNC, "_hw", False):
                                seq = CAM_SYNC.pulse_seq_at(t_ns)
                            start_seq = int(shared.get("rec_start_seq") or 0)
                            stop_seq = int(shared.get("rec_stop_seq") or 0)
                            if seq:
                                if start_seq and seq < start_seq:
                                    return "skip"
                                if stop_seq and seq >= stop_seq:
                                    return "stop"
                                return "keep"
                            start_ns = int(shared.get("rec_start_ns") or 0)
                            stop_ns = int(shared.get("rec_stop_ns") or 0)
                            if start_ns and t_ns < start_ns:
                                return "skip"
                            if stop_ns and t_ns + 1000000 >= stop_ns:
                                return "stop"
                            return "keep"

                        while shared.get("rec_on") and not shared.get("fps_setup"):
                            while True:
                                try:
                                    finished = done.get_nowait()
                                except queue.Empty:
                                    break
                                _qbuf(finished)
                            released = bool(shared.get("rec_release"))
                            ready, _, _ = select.select([fd], [], [], 0.12 if released else 0.2)
                            if not ready:
                                if released:
                                    break
                                continue
                            dq = _v4l_buf(0, dq_plane)
                            try:
                                fcntl.ioctl(fd, _VIDIOC_DQBUF, dq)
                            except OSError:
                                continue
                            idx = struct.unpack_from("I", dq, 0)[0]
                            t_ns = _v4l_mono_ns(dq)
                            gate = _gate(t_ns)
                            if gate != "keep":
                                try:
                                    fcntl.ioctl(fd, _VIDIOC_QBUF, _v4l_buf(idx, planes[idx]))
                                except OSError:
                                    pass
                                if gate == "stop":
                                    break
                                continue
                            if not (0 <= idx < len(dma)):
                                try:
                                    fcntl.ioctl(fd, _VIDIOC_QBUF, _v4l_buf(idx, planes[idx]))
                                except OSError:
                                    pass
                                continue
                            try:
                                if key == "cam1":
                                    try:
                                        _wb_note(maps[idx], CAM_W, CAM_H)
                                    except Exception:
                                        pass
                                # At 60 the color match stays on the live picture. Doing it
                                # inside this thread as well held the matched eye at 53 fps.
                                raw = maps[idx] if key == "cam0" and int(shared.get("cap_fps") or 0) < 50 else None
                                rec.offer_frame(key, int(dma[idx]), int(lengths[idx]), raw, t_ns)
                                fed += 1
                            except Exception as exc:
                                if fed < 3:
                                    print("rec offer", key, exc, flush=True)
                            try:
                                fcntl.ioctl(fd, _VIDIOC_QBUF, _v4l_buf(idx, planes[idx]))
                            except OSError:
                                pass
                        while True:
                            ready, _, _ = select.select([fd], [], [], 0)
                            if not ready:
                                break
                            dq = _v4l_buf(0, dq_plane)
                            try:
                                fcntl.ioctl(fd, _VIDIOC_DQBUF, dq)
                            except OSError:
                                break
                            idx = struct.unpack_from("I", dq, 0)[0]
                            t_ns = _v4l_mono_ns(dq)
                            gate = _gate(t_ns)
                            if gate != "keep":
                                try:
                                    fcntl.ioctl(fd, _VIDIOC_QBUF, _v4l_buf(idx, planes[idx]))
                                except OSError:
                                    pass
                                break
                            if not (0 <= idx < len(dma)):
                                try:
                                    fcntl.ioctl(fd, _VIDIOC_QBUF, _v4l_buf(idx, planes[idx]))
                                except OSError:
                                    pass
                                continue
                            try:
                                if key == "cam1":
                                    try:
                                        _wb_note(maps[idx], CAM_W, CAM_H)
                                    except Exception:
                                        pass
                                raw = maps[idx] if key == "cam0" and int(shared.get("cap_fps") or 0) < 50 else None
                                rec.offer_frame(key, int(dma[idx]), int(lengths[idx]), raw, t_ns)
                                fed += 1
                            except Exception:
                                pass
                            try:
                                fcntl.ioctl(fd, _VIDIOC_QBUF, _v4l_buf(idx, planes[idx]))
                            except OSError:
                                pass
                    finally:
                        print("rec feed %s %d" % (key, fed), flush=True)
                        _sched_record(key, False)
                        shared["grab_yield_" + key] = False
                        shared["grab_ready_" + key] = False
                        shared["rec_arm"] = 0
                    continue
                rfd, wfd = os.pipe()
                _big_pipe(rfd)
                _big_pipe(wfd)
                shared["grab_fd_" + key] = rfd
                shared["grab_yield_" + key] = True
                feed = bytearray(CAM_FRAME)
                feed_p = ctypes.addressof((ctypes.c_char * CAM_FRAME).from_buffer(feed))
                fed = 0
                try:
                    while shared.get("rec_on") and not shared.get("rec_release"):
                        ready, _, _ = select.select([fd], [], [], 0.2)
                        if not ready:
                            continue
                        dq = _v4l_buf(0, dq_plane)
                        try:
                            fcntl.ioctl(fd, _VIDIOC_DQBUF, dq)
                        except OSError:
                            continue
                        idx = struct.unpack_from("I", dq, 0)[0]
                        if 0 <= idx < len(src):
                            _libc.memcpy(feed_p, src[idx], CAM_FRAME)
                            off = 0
                            view = memoryview(feed)
                            while off < CAM_FRAME and shared.get("rec_on"):
                                try:
                                    wrote = os.write(wfd, view[off:])
                                except OSError as exc:
                                    if fed < 3:
                                        print("rec write", key, exc, flush=True)
                                    wrote = 0
                                if wrote <= 0:
                                    break
                                off += wrote
                            if off == CAM_FRAME:
                                fed += 1
                        try:
                            fcntl.ioctl(fd, _VIDIOC_QBUF, _v4l_buf(idx, planes[idx]))
                        except OSError:
                            pass
                finally:
                    print("rec feed %s %d" % (key, fed), flush=True)
                    shared["grab_yield_" + key] = False
                    try:
                        os.close(wfd)
                    except OSError:
                        pass
                    wait_pair = time.monotonic() + 2.0
                    while shared.get("rec_pair") and time.monotonic() < wait_pair:
                        time.sleep(0.02)
                    try:
                        os.close(rfd)
                    except OSError:
                        pass
                continue
            while True:
                try:
                    finished = done.get_nowait()
                except queue.Empty:
                    break
                try:
                    fcntl.ioctl(fd, _VIDIOC_QBUF, _v4l_buf(finished, planes[finished]))
                except OSError:
                    pass
            ready, _, _ = select.select([fd], [], [], 0.2)
            if not ready:
                continue
            dq = _v4l_buf(0, dq_plane)
            try:
                fcntl.ioctl(fd, _VIDIOC_DQBUF, dq)
            except OSError:
                continue
            idx = struct.unpack_from("I", dq, 0)[0]
            if idx < 0 or idx >= len(planes):
                continue
            showing_depth = shared.get("view") == "depth" or cal.get("running")
            if (
                key == "cam0"
                and float(shared.get("depth_probe") or 0) > time.monotonic()
                and 0 <= idx < len(maps)
            ):
                try:
                    import numpy as np
                    y = np.frombuffer(maps[idx], dtype=np.uint8, count=CAM_W * CAM_H).reshape(CAM_H, CAM_W)
                    shared["cam0_coarse"] = np.ascontiguousarray(y[::12, ::12][:100, :160])
                except Exception:
                    pass
            if shared.get("depth_rtsp") and key == "cam0" and 0 <= idx < len(src):
                try:
                    import numpy as np
                    nbytes = CAM_W * CAM_H
                    buf = shared.get("_coarse_y")
                    if not isinstance(buf, bytearray) or len(buf) != nbytes:
                        buf = bytearray(nbytes)
                        shared["_coarse_y"] = buf
                    _libc.memcpy(
                        ctypes.addressof((ctypes.c_char * nbytes).from_buffer(buf)),
                        src[idx],
                        nbytes,
                    )
                    y = np.frombuffer(buf, dtype=np.uint8).reshape(CAM_H, CAM_W)
                    shared["cam0_coarse"] = np.ascontiguousarray(y[::12, ::12][:100, :160])
                except Exception:
                    pass
            lw, lh = _live_wh()
            need_full = (
                cal.get("running")
                or shared.get("rec_on")
                or (time.monotonic() - float(shared.get("want_raw") or 0.0) < 5.0)
            )
            if (
                dma_ok
                and not showing_depth
                and not need_full
                and shared.get("enc_" + key) is not None
            ):
                try:
                    work.put_nowait(idx)
                except queue.Full:
                    try:
                        stale = work.get_nowait()
                    except queue.Empty:
                        stale = -1
                    if isinstance(stale, int) and stale >= 0:
                        _qbuf(stale)
                    try:
                        work.put_nowait(idx)
                    except queue.Full:
                        _qbuf(idx)
                _grab_note(key, time.monotonic())
                continue
            slot = slot_box[0]
            if not busy[slot].wait(0.01):
                shared["rec_drop"] = int(shared.get("rec_drop") or 0) + 1
                slot_box[0] = (slot + 1) % 8
                try:
                    fcntl.ioctl(fd, _VIDIOC_QBUF, _v4l_buf(idx, planes[idx]))
                except OSError:
                    pass
                continue
            busy[slot].clear()
            try:
                need_full = (
                    cal.get("running")
                    or shared.get("rec_on")
                    or (time.monotonic() - float(shared.get("want_raw") or 0.0) < 5.0)
                )
                if need_full:
                    holder = (ctypes.c_char * CAM_FRAME).from_buffer(ring[slot])
                    _libc.memcpy(ctypes.addressof(holder), src[idx], CAM_FRAME)
                    shared[key] = ring[slot]
                    preview_src = ring[slot]
                else:
                    preview_src = maps[idx]
                showing_depth = shared.get("view") == "depth" or cal.get("running")
                lw, lh = _live_wh()
                if not showing_depth and (lw, lh) == (CAM_W, CAM_H) and not need_full:
                    holder = (ctypes.c_char * CAM_FRAME).from_buffer(ring[slot])
                    _libc.memcpy(ctypes.addressof(holder), src[idx], CAM_FRAME)
                    shared[key] = ring[slot]
                    preview_src = ring[slot]
                try:
                    if not showing_depth:
                        if (lw, lh) == (CAM_W, CAM_H):
                            shared[key + "_pv"] = ring[slot]
                        else:
                            shared[key + "_pv"] = _preview_fit(preview_src, lw, lh)
                except Exception:
                    pass
                if (showing_depth or shared.get("depth_rtsp")) and key == "cam0":
                    try:
                        import numpy as np
                        y = np.frombuffer(preview_src, dtype=np.uint8, count=CAM_W * CAM_H).reshape(CAM_H, CAM_W)
                        shared["cam0_coarse"] = np.ascontiguousarray(y[::12, ::12][:100, :160])
                    except Exception:
                        pass
                now_f = time.monotonic()
                _grab_note(key, now_f)
                if need_full:
                    _feed_record(key, ring[slot], busy[slot])
                else:
                    busy[slot].set()
                slot_box[0] = (slot + 1) % 8
            except Exception:
                busy[slot].set()
                raise
            finally:
                try:
                    fcntl.ioctl(fd, _VIDIOC_QBUF, _v4l_buf(idx, planes[idx]))
                except OSError:
                    pass
    finally:
        pump_stop.set()
        try:
            work.put_nowait(-1)
        except Exception:
            pass
        while True:
            try:
                finished = done.get_nowait()
            except queue.Empty:
                break
            try:
                fcntl.ioctl(fd, _VIDIOC_QBUF, _v4l_buf(finished, planes[finished]))
            except OSError:
                pass
        if fd >= 0:
            try:
                fcntl.ioctl(fd, _VIDIOC_STREAMOFF, struct.pack("I", _V4L_MPLANE))
            except OSError:
                pass
            try:
                os.close(fd)
            except OSError:
                pass
        for mm in maps:
            try:
                mm.close()
            except Exception:
                pass


def grab(dev: str, key: str) -> None:
    try:
        os.sched_setaffinity(0, {0 if key == "cam0" else 1})
    except Exception:
        pass
    try:
        os.nice(-5)
    except Exception:
        pass
    ring = [bytearray(CAM_FRAME) for _ in range(8)]
    busy = [threading.Event() for _ in ring]
    for ev in busy:
        ev.set()
    slot_box = [0]

    def _hold_release() -> bool:
        if not shared.get("rec_release"):
            return False
        shared["grab_idle_" + key] = True
        while shared.get("rec_release"):
            time.sleep(0.05)
        shared["grab_idle_" + key] = False
        return True

    while True:
        if shared.get("fps_setup"):
            shared["grab_down_" + key] = True
            while shared.get("fps_setup"):
                time.sleep(0.05)
            shared["grab_down_" + key] = False
            continue
        if _hold_release():
            continue
        opened = time.monotonic()
        try:
            _grab_mmap(dev, key, ring, busy, slot_box)
        except Exception as exc:
            print("grab %s: %s" % (key, exc), flush=True)
        if time.monotonic() - opened < 1.0:
            time.sleep(0.2)


def _c_u8(buf):
    if isinstance(buf, bytearray):
        return (c_ubyte * len(buf)).from_buffer(buf)
    mv = memoryview(buf)
    if mv.readonly:
        return (c_ubyte * len(buf)).from_buffer_copy(buf)
    return (c_ubyte * len(buf)).from_buffer(mv)


def y_down(y, src_w: int = 0, src_h: int = 0) -> bytearray:
    sw = src_w or (CAM_W if len(y) >= CAM_W * CAM_H else W)
    sh = src_h or (CAM_H if len(y) >= CAM_W * CAM_H else H)
    if sw == BW and sh == BH:
        return bytearray(y[: BW * BH])
    if _cv_ok():
        import cv2
        import numpy as np

        img = np.frombuffer(y, dtype=np.uint8, count=sw * sh).reshape(sh, sw)
        small = cv2.resize(img, (BW, BH), interpolation=cv2.INTER_AREA)
        return bytearray(np.ascontiguousarray(small).tobytes())
    try:
        import numpy as np

        img = np.frombuffer(y, dtype=np.uint8, count=sw * sh).reshape(sh, sw)
        xs, ys = max(1, sw // BW), max(1, sh // BH)
        small = np.ascontiguousarray(img[::ys, ::xs][:BH, :BW])
        return bytearray(small.tobytes())
    except Exception:
        out = bytearray(BW * BH)
        xs, ys = max(1, sw // BW), max(1, sh // BH)
        mv = memoryview(y)
        dst = 0
        for j in range(0, BH * ys, ys):
            row = mv[j * sw : (j + 1) * sw]
            out[dst : dst + BW] = row[::xs][:BW]
            dst += BW
        return out


def grid_y(nv12) -> bytearray:
    """1920x1200 NV12 → BWxBH luma for matching. Decimate then box-average."""
    if not _cv_ok():
        return y_down(nv12[: CAM_W * CAM_H], CAM_W, CAM_H)
    import cv2
    import numpy as np

    img = np.frombuffer(nv12, dtype=np.uint8, count=CAM_W * CAM_H).reshape(CAM_H, CAM_W)
    small = cv2.resize(img, (BW, BH), interpolation=cv2.INTER_AREA)
    # The sensors read out upside down; matching needs upright rows and a
    # left-to-right disparity axis.
    small = np.ascontiguousarray(small[::-1, ::-1])
    # Flat walls and blown highlights carry no matchable detail without this.
    clahe = shared.get("_clahe")
    if clahe is None:
        clahe = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8))
        shared["_clahe"] = clahe
    return bytearray(np.ascontiguousarray(clahe.apply(small)).tobytes())


def _quad_basis(x, y):
    import numpy as np

    return np.stack([np.ones_like(x), x, y, x * x, x * y, y * y], axis=-1)


def fit_align(left, right) -> str:
    """Fit the vertical epipolar error across the frame from ORB matches.

    A quadratic surface absorbs offset, roll and the lens distortion that a
    single shift cannot, and only the vertical axis is touched so disparity
    stays valid. A fit is installed only when it beats the one in use.
    """
    import cv2
    import numpy as np

    # Fit at 320x200. The surface is smooth, and the 640 grid made the
    # pixel residuals look like a wild warp.
    fw, fh = min(320, left.shape[1]), min(200, left.shape[0])
    if left.shape[1] != fw:
        left = cv2.resize(left, (fw, fh), interpolation=cv2.INTER_AREA)
        right = cv2.resize(right, (fw, fh), interpolation=cv2.INTER_AREA)
    nd_fit = max(8, int(round(ND * fw / float(BW))))
    orb = cv2.ORB_create(nfeatures=1500, scaleFactor=1.25, nlevels=5, fastThreshold=6)
    k1, d1 = orb.detectAndCompute(left, None)
    k2, d2 = orb.detectAndCompute(right, None)
    if d1 is None or d2 is None or len(k1) < 40 or len(k2) < 40:
        return "few features"
    bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
    pairs = bf.match(d1, d2)
    if len(pairs) < 40:
        return "few matches"
    p1 = np.float32([k1[m.queryIdx].pt for m in pairs])
    p2 = np.float32([k2[m.trainIdx].pt for m in pairs])
    # Disparity must be positive and inside the search range.
    ok = (p1[:, 0] - p2[:, 0] > 0.5) & (p1[:, 0] - p2[:, 0] < nd_fit * 1.5)
    ok &= np.abs(p1[:, 1] - p2[:, 1]) < fh * 0.12
    p1, p2 = p1[ok], p2[ok]
    if len(p1) < 20:
        return "few pairs %d" % len(p1)
    # The rig is rigid, so pairs seen in different scenes all constrain the
    # same surface. Pooling them makes the fit far steadier than one frame.
    buf = (shared.get("align_pts") or [])[-11:] + [(p1, p2)]
    shared["align_pts"] = buf
    P1 = np.concatenate([a for a, _ in buf])
    P2 = np.concatenate([b for _, b in buf])
    if len(P1) < 80:
        return "collecting %d" % len(P1)
    r = (P1[:, 1] - P2[:, 1]).astype(np.float64)
    xn, yn = P1[:, 0] / float(fw), P1[:, 1] / float(fh)
    A = np.stack([np.ones_like(r), xn, yn], axis=1)
    keep = np.ones(len(r), dtype=bool)
    coef = None
    for thr in (6.0, 3.0, 1.5, 1.0, 0.7):
        sol, *_ = np.linalg.lstsq(A[keep], r[keep], rcond=None)
        res = np.abs(A @ sol - r)
        nxt = res <= thr
        if int(nxt.sum()) < 30:
            break
        coef, keep = sol, nxt
    if coef is None:
        return "no consensus"
    inl = int(keep.sum())
    after = float(np.median(np.abs(A[keep] @ coef - r[keep])))
    before = float(np.median(np.abs(r)))
    best = shared.get("align_res")
    if best is not None and after >= best:
        return "ok %.2f" % best
    X, Y = np.meshgrid(np.arange(BW, dtype=np.float32), np.arange(BH, dtype=np.float32))
    shift = (coef[0] + coef[1] * (X / float(BW)) + coef[2] * (Y / float(BH)))
    shift = shift * (float(BH) / float(fh))
    shift = np.clip(shift, -12.0, 12.0)
    shared["align"] = (
        np.ascontiguousarray(X),
        np.ascontiguousarray((Y - shift).astype(np.float32)),
    )
    shared["align_res"] = after
    shared["align_px"] = "%.2f->%.2f" % (before, after)
    shared["align_n"] = inl
    return "ok"


def apply_align(R) -> bytearray:
    maps = shared.get("align")
    if maps is None:
        return R
    try:
        import cv2
        import numpy as np

        img = np.frombuffer(R, dtype=np.uint8, count=BW * BH).reshape(BH, BW)
        out = cv2.remap(img, maps[0], maps[1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        return bytearray(np.ascontiguousarray(out).tobytes())
    except Exception:
        return R


def _box_sum(a, k: int = 5):
    """Separable box sum. `a` is 2D int16/int32."""
    import numpy as np

    r = k // 2
    p = np.pad(a, ((r, r), (r, r)), mode="edge")
    z = np.zeros((p.shape[0], 1), dtype=np.int32)
    c = np.concatenate([z, np.cumsum(p, axis=1, dtype=np.int32)], axis=1)
    h = c[:, k:] - c[:, :-k]
    z = np.zeros((1, h.shape[1]), dtype=np.int32)
    c = np.concatenate([z, np.cumsum(h, axis=0, dtype=np.int32)], axis=0)
    return c[k:] - c[:-k]


def _box_mean(a, k: int):
    """Separable box mean for float32 maps."""
    import numpy as np

    r = k // 2
    p = np.pad(a.astype(np.float32, copy=False), ((r, r), (r, r)), mode="edge")
    z = np.zeros((p.shape[0], 1), dtype=np.float32)
    c = np.concatenate([z, np.cumsum(p, axis=1, dtype=np.float32)], axis=1)
    h = c[:, k:] - c[:, :-k]
    z = np.zeros((1, h.shape[1]), dtype=np.float32)
    c = np.concatenate([z, np.cumsum(h, axis=0, dtype=np.float32)], axis=0)
    return (c[k:] - c[:-k]) / float(k * k)


def _cv_matcher(nd: int):
    """Semi-global matcher for dense output, block matcher when CPU is short."""
    global _CV_BM
    import cv2

    algo = shared.get("algo") or "sgbm"
    nd = max(16, (nd + 15) // 16 * 16)
    key = (nd, algo)
    if _CV_BM is not None and shared.get("_bm_key") == key:
        return _CV_BM
    if algo == "sgbm":
        bs = 3
        m = cv2.StereoSGBM_create(
            minDisparity=0,
            numDisparities=nd,
            blockSize=bs,
            P1=8 * bs * bs,
            P2=32 * bs * bs,
            disp12MaxDiff=2,
            uniquenessRatio=4,
            speckleWindowSize=0,
            speckleRange=0,
            preFilterCap=31,
            mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY,
        )
    else:
        m = cv2.StereoBM_create(numDisparities=nd, blockSize=15)
        m.setPreFilterType(cv2.STEREO_BM_PREFILTER_XSOBEL)
        m.setPreFilterSize(5)
        m.setPreFilterCap(31)
        m.setTextureThreshold(0)
        m.setUniquenessRatio(0)
        m.setSpeckleWindowSize(0)
        m.setSpeckleRange(0)
        m.setDisp12MaxDiff(-1)
        m.setMinDisparity(0)
    _CV_BM = m
    shared["_bm_key"] = key
    return m


def _fast_disp(left, right, nd: int = 16):
    """Block match on the small grid. This is the path that can hold about 20 fps."""
    import cv2

    m = shared.get("_fast_bm")
    if m is None:
        m = cv2.StereoBM_create(numDisparities=16, blockSize=9)
        m.setMinDisparity(0)
        m.setUniquenessRatio(8)
        m.setTextureThreshold(8)
        m.setSpeckleWindowSize(0)
        m.setDisp12MaxDiff(2)
        shared["_fast_bm"] = m
    return m.compute(left, right)


def _disp16(left, right, nd: int):
    """Raw 1/16 px disparity, speckles removed."""
    import cv2

    t = time.monotonic()
    # Without padding the matcher writes off the first ND columns wholesale,
    # even though far detail there is visible to both eyes. Give it room to
    # evaluate the full range and cut the padding back off afterwards.
    pad = max(16, (nd + 15) // 16 * 16)
    lp = cv2.copyMakeBorder(left, 0, 0, pad, 0, cv2.BORDER_REPLICATE)
    rp = cv2.copyMakeBorder(right, 0, 0, pad, 0, cv2.BORDER_REPLICATE)
    raw = _cv_matcher(nd).compute(lp, rp)[:, pad:]
    shared["sgbm_ms"] = (time.monotonic() - t) * 1000
    try:
        cv2.filterSpeckles(raw, 0, 32, 48)
    except Exception:
        pass
    shared["spk_ms"] = (time.monotonic() - t) * 1000 - shared["sgbm_ms"]
    return raw


def _refine(left, right, d0, nd: int, span: int = 2, win: int = 3):
    """Search a few disparities around an estimate, at this grid resolution.

    The global pass stays coarse. This local search is what puts centimetre
    edges back: a 3-pixel window follows a finger instead of averaging it
    into the palm, and strong image edges are allowed to move off the
    estimate with less evidence than a flat wall.
    """
    import cv2
    import numpy as np

    h, w = left.shape
    grid = shared.get("_ref_grid")
    if grid is None or grid[0].shape != (h, w):
        xs = np.broadcast_to(np.arange(w, dtype=np.float32)[None, :], (h, w))
        ys = np.broadcast_to(np.arange(h, dtype=np.float32)[:, None], (h, w))
        grid = (
            np.ascontiguousarray(xs),
            np.ascontiguousarray(ys),
            np.ascontiguousarray(xs.astype(np.int16)),
        )
        shared["_ref_grid"] = grid
    mx = cv2.subtract(grid[0], d0.astype(np.float32))
    rw = cv2.remap(right, mx, grid[1], cv2.INTER_NEAREST, borderMode=cv2.BORDER_REPLICATE)
    rp = cv2.copyMakeBorder(rw, 0, 0, span, span, cv2.BORDER_REPLICATE)
    n = 2 * span + 1
    stack = shared.get("_ref_stack")
    if stack is None or stack.shape != (n, h, w):
        stack = np.empty((n, h, w), dtype=np.uint16)
        shared["_ref_stack"] = stack
    for i, k in enumerate(range(-span, span + 1)):
        sh = np.ascontiguousarray(rp[:, span - k : span - k + w])
        cv2.boxFilter(
            cv2.absdiff(left, sh), cv2.CV_16U, (win, win), dst=stack[i], normalize=False
        )
    take = np.argmin(stack, axis=0).astype(np.int16)
    cost = np.min(stack, axis=0)
    # Flat walls match every candidate equally, so they stay on the estimate.
    # Image edges (a finger, a 1 cm part) are allowed to move with less gain.
    gain = cv2.subtract(stack[span], cost)
    edge = cv2.convertScaleAbs(cv2.Sobel(left, cv2.CV_16S, 1, 0, ksize=3))
    need = np.where(edge > 24, win * win, win * win * 3)
    off = np.where(gain > need, take - np.int16(span), np.int16(0))
    pick = np.clip(d0 + off, 0, nd - 1)
    good = (cost <= win * win * 24) | (grid[2] < pick)
    return np.where(good, pick, np.int16(0)).astype(np.uint8)


def _fill_small(d, nd: int):
    """Close pinholes from a 3x3 neighbourhood. Do not smear valid edges."""
    import cv2
    import numpy as np

    valid = d >= 1
    if valid.all():
        return d
    num = cv2.boxFilter((d * valid).astype(np.float32), -1, (3, 3), normalize=False)
    den = cv2.boxFilter(valid.astype(np.float32), -1, (3, 3), normalize=False)
    fill = num / np.maximum(den, 1e-6)
    return np.where(valid, d, np.clip(np.rint(fill), 1, nd - 1).astype(np.uint8))


def _densify(d, nd: int = 0):
    """Fill unmatched pixels from a normalized pyramid of the valid ones.

    Coarse levels cover both small dropouts and the wide strip where the eyes
    do not overlap, at a fraction of the cost of iterated dilation.
    """
    import cv2
    import numpy as np

    nd = nd or ND
    bh, bw = d.shape
    valid = d >= 1
    inv = ~valid
    if not valid.any():
        return d
    if inv.any():
        num = (d * valid).astype(np.float32)
        den = valid.astype(np.float32)
        pyr = []
        for div in (4, 8, 16, 32, 64):
            w, h = max(2, bw // div), max(2, bh // div)
            pyr.append(
                (
                    cv2.resize(num, (w, h), interpolation=cv2.INTER_AREA),
                    cv2.resize(den, (w, h), interpolation=cv2.INTER_AREA),
                )
            )
        cur = None
        for n, m in reversed(pyr):
            got = m > 1e-6
            v = n / np.maximum(m, 1e-6)
            if cur is None:
                cur = np.where(got, v, 0.0)
            else:
                up = cv2.resize(cur, (m.shape[1], m.shape[0]), interpolation=cv2.INTER_LINEAR)
                cur = np.where(got, v, up)
        fill = cv2.resize(cur, (bw, bh), interpolation=cv2.INTER_LINEAR)
        d = np.where(inv, np.clip(fill, 1, nd - 1).astype(np.uint8), d)
    return cv2.medianBlur(d, 3)


def _fill_holes(disp):
    """numpy-only gap fill for boards without OpenCV."""
    import numpy as np

    z = disp.astype(np.float32)
    for k, need in ((5, 0.18), (9, 0.22)):
        w = (disp >= 1).astype(np.float32)
        if float(w.sum()) < 80:
            return
        sm = _box_mean(z * w, k)
        sw = _box_mean(w, k)
        miss = (disp < 1) & (sw > need)
        z = np.where(miss, sm / np.maximum(sw, 1e-4), z)
        disp[:] = np.clip(np.rint(z), 0, ND - 1).astype(np.uint8)
        disp[z < 0.75] = 0


def stereo_fast(a, b) -> bytearray:
    """Match a 160x100 sample of each eye. This is the 20 fps depth path."""
    import numpy as np

    def small(nv):
        img = np.frombuffer(nv, dtype=np.uint8, count=CAM_W * CAM_H).reshape(CAM_H, CAM_W)
        return np.ascontiguousarray(img[11::12, 11::12][::-1, ::-1])

    lc = small(a)
    rc = small(b)
    if not _cv_ok():
        return bytearray(BW * BH)
    import cv2

    swap = shared.get("swap")
    if swap is None:
        left = _fast_disp(lc, rc)
        right = _fast_disp(rc, lc)
        fa = float(np.count_nonzero(left >= 16))
        fb = float(np.count_nonzero(right >= 16))
        swap = fb > fa * 1.25
        shared["swap"] = swap
        raw = right if swap else left
    elif swap:
        raw = _fast_disp(rc, lc)
    else:
        raw = _fast_disp(lc, rc)
    dc = np.clip(raw >> 4, 0, 15).astype(np.uint8)
    dc[raw < 16] = 0
    d = cv2.resize(dc, (BW, BH), interpolation=cv2.INTER_LINEAR)
    d = np.clip(np.rint(d.astype(np.float32) * (float(BW) / 160.0)), 0, ND - 1).astype(np.uint8)
    shared["hit"] = int(np.count_nonzero(d))
    shared["bm_kind"] = "fast"
    return bytearray(np.ascontiguousarray(d[::-1, ::-1]).tobytes())


def stereo_bm(L, R) -> bytearray:
    try:
        import numpy as np

        left = np.frombuffer(L, dtype=np.uint8, count=BW * BH).reshape(BH, BW)
        right = np.frombuffer(R, dtype=np.uint8, count=BW * BH).reshape(BH, BW)
        if _cv_ok():
            import cv2

            acc = str(shared.get("depth_acc") or "fast")
            if acc == "fast":
                cw, chh, ndc = 160, 100, 16
            else:
                cw, chh = max(80, BW // 4), max(50, BH // 4)
                ndc = max(16, ((ND // 4) + 15) // 16 * 16)
            lc = cv2.resize(left, (cw, chh), interpolation=cv2.INTER_AREA)
            rc = cv2.resize(right, (cw, chh), interpolation=cv2.INTER_AREA)
            match = _fast_disp if acc == "fast" else (lambda a, b, n: _disp16(a, b, n))
            swap = shared.get("swap")
            if swap is None:
                a = match(lc, rc, ndc)
                b = match(rc, lc, ndc)
                fa = float(np.count_nonzero(a >= 16)) / float(a.size)
                fb = float(np.count_nonzero(b >= 16)) / float(b.size)
                swap = fb > fa * 1.25
                shared["swap"] = swap
                shared["orient_win"] = "%.2f/%.2f" % (fa, fb)
                raw = b if swap else a
            elif swap:
                raw = match(rc, lc, ndc)
            else:
                raw = match(lc, rc, ndc)
            dc = np.clip(raw >> 4, 0, ndc - 1).astype(np.uint8)
            dc[raw < 16] = 0
            shared["pts"] = int(np.count_nonzero(dc)) * (BW * BH // max(1, cw * chh))
            scale = float(BW) / float(max(1, cw))
            if acc == "fast":
                d = cv2.resize(dc, (BW, BH), interpolation=cv2.INTER_LINEAR)
                d = np.clip(np.rint(d.astype(np.float32) * scale), 0, ND - 1).astype(np.uint8)
                shared["hit"] = int(np.count_nonzero(d))
                shared["ref_ms"] = 0.0
                shared["dens_ms"] = 0.0
                shared["bm_kind"] = "fast"
                d = np.ascontiguousarray(d[::-1, ::-1])
                return bytearray(d.tobytes())
            t_f = time.monotonic()
            dc = _densify(dc, ndc)
            mw, mh = max(160, BW // 2), max(100, BH // 2)
            lm = cv2.resize(left, (mw, mh), interpolation=cv2.INTER_AREA)
            rm = cv2.resize(right, (mw, mh), interpolation=cv2.INTER_AREA)
            d1 = cv2.resize(dc, (mw, mh), interpolation=cv2.INTER_LINEAR).astype(np.int16)
            d1 = (d1 * (mw // max(1, cw))).astype(np.int16)
            d1 = _refine(lm, rm, d1, max(ND // 2, 16), span=2, win=3)
            if acc == "mid":
                d = cv2.resize(d1, (BW, BH), interpolation=cv2.INTER_LINEAR)
                d = np.clip(np.rint(d.astype(np.float32) * (float(BW) / float(max(1, mw)))), 0, ND - 1).astype(np.uint8)
                shared["hit"] = int(np.count_nonzero(d))
                shared["ref_ms"] = (time.monotonic() - t_f) * 1000
                shared["bm_kind"] = "mid"
                d = np.ascontiguousarray(d[::-1, ::-1])
                return bytearray(d.tobytes())
            d0 = cv2.resize(d1, (BW, BH), interpolation=cv2.INTER_LINEAR).astype(np.int16)
            d0 = (d0 * (BW // max(1, mw))).astype(np.int16)
            d = _refine(left, right, d0, ND, span=1, win=3)
            shared["ref_ms"] = (time.monotonic() - t_f) * 1000
            shared["hit"] = int(np.count_nonzero(d))
            t_f = time.monotonic()
            d = _fill_small(d, ND)
            # Blend only still surfaces. A moving hand must keep its outline.
            prev = shared.get("_prev_d")
            if prev is not None and prev.shape == d.shape:
                calm = cv2.absdiff(d, prev) < 2
                d = np.where(calm, ((d.astype(np.uint16) + prev) >> 1).astype(np.uint8), d)
            shared["_prev_d"] = d
            shared["dens_ms"] = (time.monotonic() - t_f) * 1000
            # Back to sensor orientation; the page flips both views for display.
            d = np.ascontiguousarray(d[::-1, ::-1])
            shared["bm_kind"] = shared.get("algo") or "sgbm"
            return bytearray(d.tobytes())
        if NATIVE is not None:
            raw = bytearray(BW * BH)
            NATIVE.ego_stereo_bm(_c_u8(L), _c_u8(R), _c_u8(raw), BW, BH, ND, TH)
            disp = np.frombuffer(raw, dtype=np.uint8, count=BW * BH).reshape(BH, BW).copy()
            _fill_holes(disp)
            shared["bm_kind"] = "native"
            return bytearray(np.ascontiguousarray(disp).tobytes())
        best = np.full((BH, BW), 1 << 30, dtype=np.int32)
        disp = np.zeros((BH, BW), dtype=np.uint8)
        win = 7
        area = win * win
        for d in range(1, ND):
            sad = np.abs(
                left[:, d:].astype(np.int16) - right[:, : BW - d].astype(np.int16)
            )
            cost = _box_sum(sad, win) // area
            better = cost < best[:, d:]
            best[:, d:][better] = cost[better]
            disp[:, d:][better] = d
        disp[best >= TH] = 0
        _fill_holes(disp)
        shared["bm_kind"] = "np"
        return bytearray(np.ascontiguousarray(disp).tobytes())
    except Exception as exc:
        if shared.get("_bm_err") != type(exc).__name__:
            shared["_bm_err"] = type(exc).__name__
            print("stereo_bm", type(exc).__name__, exc, flush=True)
        disp = bytearray(BW * BH)
        mL = memoryview(L)
        mR = memoryview(R)
        for y in range(BH):
            row = y * BW
            for x in range(ND, BW):
                p = row + x
                lv = mL[p]
                best = 1 << 30
                bd = 0
                d = 0
                while d < ND:
                    s = lv - mR[p - d]
                    if s < 0:
                        s = -s
                    if s < best:
                        best = s
                        bd = d
                    d += 1
                if best < TH:
                    disp[p] = bd
        shared["bm_kind"] = "py"
        return disp


def paint_nv12(src, disp, out: bytearray) -> bytearray:
    out[:] = src
    if NATIVE is not None:
        NATIVE.ego_paint_nv12(
            _c_u8(out), W, H, _c_u8(disp), BW, BH, LUT_Y, LUT_U, LUT_V, ND
        )
        return out
    y = memoryview(out)
    uv = memoryview(out)[YSIZE:]
    uw = W // 2
    xs, ys = W // BW, H // BH
    for j in range(BH):
        for i in range(BW):
            d = disp[j * BW + i]
            if d < 2:
                continue
            yy, uu, vv = LUT[min(255, d * SCALE)]
            y0 = j * ys * W + i * xs
            y[y0] = (y[y0] * 2 + yy) // 3
            urow = (j * ys // 2) * uw + (i * xs // 2)
            p = urow * 2
            uv[p] = uu
            uv[p + 1] = vv
    return out


def _blur5(z):
    import numpy as np

    k = np.array([1.0, 4.0, 6.0, 4.0, 1.0], dtype=np.float32) / 16.0
    p = np.pad(z, ((0, 0), (2, 2)), mode="edge")
    h = k[0] * p[:, 0:-4] + k[1] * p[:, 1:-3] + k[2] * p[:, 2:-2] + k[3] * p[:, 3:-1] + k[4] * p[:, 4:]
    p = np.pad(h, ((2, 2), (0, 0)), mode="edge")
    return k[0] * p[0:-4] + k[1] * p[1:-3] + k[2] * p[2:-2] + k[3] * p[3:-1] + k[4] * p[4:]


def _up2(src):
    """2x bilinear upsample."""
    import numpy as np

    right = np.empty_like(src)
    right[:, :-1] = src[:, 1:]
    right[:, -1] = src[:, -1]
    h = np.empty((src.shape[0], src.shape[1] * 2), dtype=src.dtype)
    h[:, 0::2] = src
    h[:, 1::2] = (src + right) * 0.5
    down = np.empty_like(h)
    down[:-1] = h[1:]
    down[-1] = h[-1]
    out = np.empty((src.shape[0] * 2, src.shape[1] * 2), dtype=src.dtype)
    out[0::2] = h
    out[1::2] = (h + down) * 0.5
    return out


def _up3(src):
    """3x bilinear upsample."""
    import numpy as np

    right = np.empty_like(src)
    right[:, :-1] = src[:, 1:]
    right[:, -1] = src[:, -1]
    h = np.empty((src.shape[0], src.shape[1] * 3), dtype=src.dtype)
    h[:, 0::3] = src
    h[:, 1::3] = (src * 2.0 + right) / 3.0
    h[:, 2::3] = (src + right * 2.0) / 3.0
    down = np.empty_like(h)
    down[:-1] = h[1:]
    down[-1] = h[-1]
    out = np.empty((src.shape[0] * 3, src.shape[1] * 3), dtype=src.dtype)
    out[0::3] = h
    out[1::3] = (h * 2.0 + down) / 3.0
    out[2::3] = (h + down * 2.0) / 3.0
    return out


def _up_to(src, dw: int, dh: int):
    sh, sw = src.shape
    if sh == dh and sw == dw:
        return src
    if dw == sw * 2 and dh == sh * 2:
        return _up2(src)
    if dw == sw * 3 and dh == sh * 3:
        return _up3(src)
    if dw == sw * 6 and dh == sh * 6:
        return _up3(_up2(src))
    if dw == sw * 12 and dh == sh * 12:
        return _up3(_up2(_up2(src)))
    cur = src
    while cur.shape[1] * 2 <= dw and cur.shape[0] * 2 <= dh:
        cur = _up2(cur)
    while cur.shape[1] * 3 <= dw and cur.shape[0] * 3 <= dh:
        cur = _up3(cur)
    if cur.shape[0] == dh and cur.shape[1] == dw:
        return cur
    return _up2(cur)[:dh, :dw] if cur.shape[0] * 2 >= dh else cur[:dh, :dw]


def _depth_size():
    raw = str(shared.get("depth_res") or "1920x1200")
    sizes = {
        "1280x800": (1280, 800),
        "960x600": (960, 600),
        "1296x972": (1296, 972),
        "864x648": (864, 648),
        "648x486": (648, 486),
    }
    return sizes.get(raw, (1920, 1200))


def _depth_grid():
    """Match size and disparity range for each accuracy.

    A 75 mm baseline at f≈1260 needs about 48 disparities on a 12× sample
    before a hand at 20 cm stays inside the search. Semi-global matching
    fills the low-texture walls a block matcher leaves blank.
    """
    acc = str(shared.get("depth_acc") or "fast")
    if acc == "fine":
        return 320, 200, 64, 3, "fine"
    if acc == "mid":
        return 240, 150, 48, 3, "mid"
    return 160, 100, 48, 3, "fast"


def _depth_y(nv, mw, mh):
    import cv2
    import numpy as np

    y = np.frombuffer(nv, dtype=np.uint8, count=CAM_W * CAM_H).reshape(CAM_H, CAM_W).copy()
    small = cv2.resize(y, (mw, mh), interpolation=cv2.INTER_AREA)
    small = np.ascontiguousarray(small[::-1, ::-1])
    clahe = shared.get("_clahe")
    if clahe is None:
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        shared["_clahe"] = clahe
    return clahe.apply(small)


def _depth_matcher(nd, bs):
    import cv2

    key = ("sgbm", int(nd), int(bs))
    if shared.get("_dbm_key") == key and shared.get("_dbm") is not None:
        return shared["_dbm"]
    matcher = cv2.StereoSGBM_create(
        minDisparity=0,
        numDisparities=int(nd),
        blockSize=int(bs),
        P1=8 * bs * bs,
        P2=32 * bs * bs,
        disp12MaxDiff=2,
        uniquenessRatio=5,
        speckleWindowSize=20,
        speckleRange=2,
        preFilterCap=31,
        mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY,
    )
    shared["_dbm"] = matcher
    shared["_dbm_key"] = key
    return matcher


def _depth_compute(matcher, left, right, nd):
    import cv2

    pad = int(nd)
    left_p = cv2.copyMakeBorder(left, 0, 0, pad, 0, cv2.BORDER_REPLICATE)
    right_p = cv2.copyMakeBorder(right, 0, 0, pad, 0, cv2.BORDER_REPLICATE)
    return matcher.compute(left_p, right_p)[:, pad:]


def _depth_score(raw, nd):
    import numpy as np

    d = np.clip(raw >> 4, 0, nd - 1)
    return int(np.count_nonzero((d > 1) & (d < nd - 1)))


def _depth_align(left, right):
    """Shift the right eye vertically so both rows describe the same scene point."""
    import cv2
    import numpy as np

    h, w = left.shape
    now = time.monotonic()
    cached = shared.get("_depth_align")
    if cached and cached[0] == (h, w) and now - cached[1] < 4.0:
        return cv2.remap(right, cached[2], cached[3], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    orb = shared.get("_depth_orb")
    if orb is None:
        orb = cv2.ORB_create(nfeatures=500, scaleFactor=1.2, nlevels=3, fastThreshold=10)
        shared["_depth_orb"] = orb
    k1, d1 = orb.detectAndCompute(left, None)
    k2, d2 = orb.detectAndCompute(right, None)
    if d1 is None or d2 is None or len(k1) < 24 or len(k2) < 24:
        return right
    pairs = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(d1, d2)
    if len(pairs) < 16:
        return right
    p1 = np.float32([k1[m.queryIdx].pt for m in pairs])
    p2 = np.float32([k2[m.trainIdx].pt for m in pairs])
    dx = p1[:, 0] - p2[:, 0]
    dy = p1[:, 1] - p2[:, 1]
    keep = (dx > 0.4) & (dx < float(w) * 0.45) & (np.abs(dy) < 14)
    if int(keep.sum()) < 12:
        return right
    p1, dy = p1[keep], dy[keep]
    design = np.stack(
        [np.ones(len(p1)), p1[:, 0] / float(w), p1[:, 1] / float(h)], axis=1
    )
    sol, *_ = np.linalg.lstsq(design, dy.astype(np.float64), rcond=None)
    xs, ys = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    shift = np.clip(sol[0] + sol[1] * (xs / float(w)) + sol[2] * (ys / float(h)), -14, 14)
    mx = np.ascontiguousarray(xs)
    my = np.ascontiguousarray(ys - shift.astype(np.float32))
    shared["_depth_align"] = ((h, w), now, mx, my)
    return cv2.remap(right, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)


def depth_match(a, b) -> bytearray:
    """One matcher for every accuracy. The grid changes; the picture always updates."""
    import cv2
    import numpy as np

    mw, mh, nd, bs, kind = _depth_grid()
    lc = _depth_y(a, mw, mh)
    rc = _depth_align(lc, _depth_y(b, mw, mh))
    matcher = _depth_matcher(nd, bs)
    order = shared.get("depth_order")
    if order not in (0, 1):
        forward = _depth_compute(matcher, lc, rc, nd)
        backward = _depth_compute(matcher, rc, lc, nd)
        left_score = _depth_score(forward, nd)
        right_score = _depth_score(backward, nd)
        order = 1 if right_score > left_score else 0
        if max(left_score, right_score) >= (mw * mh) // 20:
            shared["depth_order"] = order
        raw = backward if order else forward
    elif order:
        raw = _depth_compute(matcher, rc, lc, nd)
    else:
        raw = _depth_compute(matcher, lc, rc, nd)
    disp = np.clip(raw >> 4, 0, nd - 1).astype(np.uint8)
    disp[raw < 16] = 0
    disp = cv2.medianBlur(disp, 3)
    valid = disp >= 1
    if 0.12 < float(valid.mean()) < 0.9:
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        closed = cv2.morphologyEx(valid.astype(np.uint8), cv2.MORPH_CLOSE, kernel)
        holes = (closed > 0) & (~valid)
        if int(holes.sum()) > 8:
            painted = cv2.inpaint(disp, (holes.astype(np.uint8) * 255), 3, cv2.INPAINT_TELEA)
            disp = disp.copy()
            disp[holes] = painted[holes]
    disp = np.ascontiguousarray(disp[::-1, ::-1])
    shared["disp_wh"] = (mw, mh)
    shared["hit"] = int(np.count_nonzero(disp))
    shared["bm_kind"] = kind
    return bytearray(disp.tobytes())


def render_xyz(disp, left=None) -> bytearray:
    """Depth picture at the selected resolution. Empty matches stay white."""
    try:
        import numpy as np

        mw, mh = shared.get("disp_wh") or (BW, BH)
        if int(mw) * int(mh) != len(disp):
            mw, mh = BW, BH
        d = np.frombuffer(disp, dtype=np.uint8, count=int(mw) * int(mh)).reshape(int(mh), int(mw))
        dw, dh = _depth_size()
        shared["depth_frame"] = (dw, dh)
        dframe = dw * dh * 3 // 2
        valid = d >= 1
        # Spread the palette over the depth actually present, so the map keeps
        # its full colour range instead of saturating in one band.
        if int(np.count_nonzero(valid)) >= 80:
            vals = d[valid].astype(np.float32)
            lo = float(np.percentile(vals, 5))
            hi = float(np.percentile(vals, 95))
        else:
            vals = None
            lo, hi = 0.0, 1.0
        prev = shared.get("_span")
        if prev and vals is not None:
            lo = prev[0] * 0.8 + lo * 0.2
            hi = prev[1] * 0.8 + hi * 0.2
        if vals is not None:
            shared["_span"] = (lo, hi)
        idx_s = np.zeros(d.shape, dtype=np.uint8)
        if vals is not None:
            idx_s[valid] = np.clip(
                (vals - lo) * (255.0 / max(8.0, hi - lo)), 0, 255
            ).astype(np.uint8)
        color = str(shared.get("depth_color") or "jet")
        cache = shared.get("_heat_lut")
        if cache is None or cache[0] != color:
            table = _DEPTH_LUTS.get(color) or LUT
            g = [min(255, int(round(255.0 * (i / 255.0) ** 0.7))) for i in range(256)]
            lut_y = np.array([[table[g[i]][0]] for i in range(256)], dtype=np.uint8)
            lut_u = np.array([[table[g[i]][1]] for i in range(256)], dtype=np.uint8)
            lut_v = np.array([[table[g[i]][2]] for i in range(256)], dtype=np.uint8)
            shared["_heat_lut"] = (color, lut_y, lut_u, lut_v)
        else:
            _, lut_y, lut_u, lut_v = cache
        uw, uh = dw // 2, dh // 2
        buf = shared.get("_heat_nv12")
        nv = shared.get("_heat_np")
        if buf is None or len(buf) != dframe or nv is None:
            buf = bytearray(dframe)
            nv = np.frombuffer(buf, dtype=np.uint8)
            shared["_heat_nv12"] = buf
            shared["_heat_np"] = nv
        if vals is None:
            nv[: dw * dh] = 235
            nv[dw * dh :] = 128
            shared["_heat_err"] = ""
            return buf
        if _cv_ok():
            import cv2

            big = cv2.resize(idx_s, (dw, dh), interpolation=cv2.INTER_LINEAR)
            half = cv2.resize(idx_s, (uw, uh), interpolation=cv2.INTER_LINEAR)
            y = cv2.LUT(big, lut_y)
            u = cv2.LUT(half, lut_u)
            v = cv2.LUT(half, lut_v)
            mask = cv2.resize(valid.astype(np.uint8), (dw, dh), interpolation=cv2.INTER_LINEAR)
            hmask = cv2.resize(valid.astype(np.uint8), (uw, uh), interpolation=cv2.INTER_LINEAR)
            y[mask < 1] = 235
            u[hmask < 1] = 128
            v[hmask < 1] = 128
        else:
            big = _up_to(idx_s.astype(np.float32), dw, dh).astype(np.uint8)
            half = big[::2, ::2]
            y = lut_y[big, 0]
            u = lut_u[half, 0]
            v = lut_v[half, 0]
        nv[: dw * dh] = y.reshape(-1)
        uv = nv[dw * dh :].reshape(-1, 2)
        uv[:, 0] = u.reshape(-1)
        uv[:, 1] = v.reshape(-1)
        shared["_heat_err"] = ""
        return buf
    except Exception as exc:
        if not shared.get("_heat_err"):
            print("render_xyz", type(exc).__name__, exc, flush=True)
        shared["_heat_err"] = type(exc).__name__
        shared["depth_frame"] = (XW, XH)
        out = bytearray(XFRAME)
        y = memoryview(out)
        uv = memoryview(out)[XW * XH :]
        xs, ys = max(1, XW // BW), max(1, XH // BH)
        uw = XW // 2
        for j in range(BH):
            for i in range(BW):
                dv = disp[j * BW + i]
                yy, uu, vv = (16, 128, 128) if dv < 1 else LUT[min(255, dv * SCALE)]
                y0 = j * ys * XW + i * xs
                y[y0 : y0 + xs] = bytes([yy]) * xs
                for r in range(1, ys):
                    y[y0 + r * XW : y0 + r * XW + xs] = y[y0 : y0 + xs]
                up = ((j * ys) // 2) * uw + ((i * xs) // 2)
                uv[up * 2] = uu
                uv[up * 2 + 1] = vv
        return out


def set_stat(**kw) -> None:
    parts = []
    for k, v in kw.items():
        if isinstance(v, float):
            parts.append('"%s":%.2f' % (k, v))
        elif isinstance(v, int):
            parts.append('"%s":%d' % (k, v))
        else:
            parts.append('"%s":"%s"' % (k, v))
    with lock:
        latest["stat"] = ("{" + ",".join(parts) + "}").encode()


_plane_ready = queue.Queue(maxsize=1)
_plane_free = queue.Queue()


def _npu_tiles_nv12(planes) -> bytearray:
    """Assemble the NPU's 12×12 tiles into a full-resolution depth picture."""
    import cv2
    import numpy as np

    cache = getattr(_npu_tiles_nv12, "cache", None)
    if cache is None:
        cache = {
            "f": np.empty(144 * 100 * 160, np.float32),
            "u8": np.empty(144 * 100 * 160, np.uint8),
            "idx": np.empty((1200, 1920), np.uint8),
        }
        _npu_tiles_nv12.cache = cache
    flat = cache["f"]
    np.copyto(flat, np.asarray(planes).reshape(-1), casting="unsafe")
    np.multiply(flat, 255.0, out=flat)
    np.clip(flat, 0.0, 255.0, out=flat)
    raw = cache["u8"]
    raw[:] = flat
    tiles = raw.reshape(12, 12, 100, 160)
    idx = np.ascontiguousarray(np.transpose(tiles, (2, 0, 3, 1)).reshape(1200, 1920))
    rim = 12
    if idx.shape[0] > rim * 2 and idx.shape[1] > rim * 2:
        core = np.ascontiguousarray(idx[rim:-rim, rim:-rim])
        idx = cv2.copyMakeBorder(core, rim, rim, rim, rim, cv2.BORDER_REPLICATE)
    dw, dh = _depth_size()
    if (dw, dh) != (1920, 1200):
        idx = cv2.resize(idx, (dw, dh), interpolation=cv2.INTER_LINEAR)
    else:
        dh, dw = idx.shape
    color = str(shared.get("depth_color") or "jet")
    lut = shared.get("_heat_lut")
    if lut is None or lut[0] != color:
        table = _DEPTH_LUTS.get(color) or LUT
        bend = [min(255, int(round(255.0 * (i / 255.0) ** 0.7))) for i in range(256)]
        lut_y = np.array([[table[bend[i]][0]] for i in range(256)], dtype=np.uint8)
        lut_u = np.array([[table[bend[i]][1]] for i in range(256)], dtype=np.uint8)
        lut_v = np.array([[table[bend[i]][2]] for i in range(256)], dtype=np.uint8)
        shared["_heat_lut"] = (color, lut_y, lut_u, lut_v)
    else:
        _, lut_y, lut_u, lut_v = lut
    y = cv2.LUT(idx, lut_y)
    half = cv2.resize(idx, (dw // 2, dh // 2), interpolation=cv2.INTER_AREA)
    u = cv2.LUT(half, lut_u)
    v = cv2.LUT(half, lut_v)
    dframe = dw * dh * 3 // 2
    buf = shared.get("_npu_nv12")
    nv = shared.get("_npu_np")
    if buf is None or len(buf) != dframe or nv is None:
        buf = bytearray(dframe)
        nv = np.frombuffer(buf, dtype=np.uint8)
        shared["_npu_nv12"] = buf
        shared["_npu_np"] = nv
    nv[: dw * dh] = y.reshape(-1)
    chroma = nv[dw * dh :].reshape(-1, 2)
    chroma[:, 0] = u.reshape(-1)
    chroma[:, 1] = v.reshape(-1)
    shared["depth_frame"] = (dw, dh)
    shared["disp_wh"] = (1920, 1200)
    return buf


def _npu_fast_paint() -> None:
    """Encode the fast depth map off the infer thread so 15 and 20 can be asked honestly."""
    seen = None
    while True:
        norm = shared.get("_npu_paint")
        if norm is None or norm is seen:
            time.sleep(0.002)
            continue
        seen = norm
        try:
            import cv2
            import numpy as np

            dw, dh = _depth_size()
            color = str(shared.get("depth_color") or "jet")
            lut = shared.get("_heat_lut")
            if lut is None or lut[0] != color:
                table = _DEPTH_LUTS.get(color) or LUT
                bend = [min(255, int(round(255.0 * (i / 255.0) ** 0.7))) for i in range(256)]
                lut_y = np.array([[table[bend[i]][0]] for i in range(256)], dtype=np.uint8)
                lut_u = np.array([[table[bend[i]][1]] for i in range(256)], dtype=np.uint8)
                lut_v = np.array([[table[bend[i]][2]] for i in range(256)], dtype=np.uint8)
                shared["_heat_lut"] = (color, lut_y, lut_u, lut_v)
            else:
                _, lut_y, lut_u, lut_v = lut
            y = cv2.resize(cv2.LUT(norm, lut_y), (dw, dh), interpolation=cv2.INTER_NEAREST)
            half = cv2.resize(norm, (dw // 2, dh // 2), interpolation=cv2.INTER_NEAREST)
            u = cv2.LUT(half, lut_u)
            v = cv2.LUT(half, lut_v)
            dframe = dw * dh * 3 // 2
            raw = bytearray(dframe)
            nv = np.frombuffer(raw, dtype=np.uint8)
            nv[: dw * dh] = y.reshape(-1)
            chroma = nv[dw * dh :].reshape(-1, 2)
            chroma[:, 0] = u.reshape(-1)
            chroma[:, 1] = v.reshape(-1)
            frame, ew, eh = _turned_depth(raw, int(dw), int(dh))
            enc = (shared.get("enc_depth") or {}).get((int(ew), int(eh)))
            if enc is None:
                enc = _rtsp_encoder(int(ew), int(eh))
                shared.setdefault("enc_depth", {})[(int(ew), int(eh))] = enc
            if isinstance(enc, (TurboEnc, MppEnc)):
                jpg = enc.encode(frame)
                if jpg:
                    _show_jpg("xyz", jpg)
            shared["depth_frame"] = (dw, dh)
            shared["_paint_n"] = int(shared.get("_paint_n") or 0) + 1
            now = time.monotonic()
            t0p = float(shared.get("_paint_t0") or 0.0)
            if t0p <= 0.0:
                shared["_paint_t0"] = now
            elif now - t0p >= 1.0:
                shared["depth_fps"] = shared["_paint_n"] / (now - t0p)
                shared["heat_fps"] = shared["depth_fps"]
                shared["_paint_n"] = 0
                shared["_paint_t0"] = now
        except Exception as exc:
            shared["_depth_err"] = "paint_" + type(exc).__name__


def npu_depth_loop() -> None:
    """One-camera depth on the NPU, then a full-frame upsample on the NPU."""
    threading.Thread(target=_npu_fast_paint, daemon=True).start()
    try:
        open("/sys/class/devfreq/22000000.npu/min_freq", "w").write("950000000\n")
    except Exception:
        pass
    try:
        import cv2
        import numpy as np
        from ctypes import Structure, byref, c_int, c_ubyte, c_uint8, c_uint32, c_uint64, c_void_p

        cv2.setNumThreads(1)
        lib = ctypes.CDLL("/oem/usr/lib/librknnrt.so")
    except Exception as exc:
        shared["_depth_err"] = "npu_" + type(exc).__name__
        open("/tmp/ego-npu.log", "w").write("import %s %s\n" % (type(exc).__name__, exc))
        return
    lib.rknn_init.argtypes = [ctypes.POINTER(c_uint64), c_void_p, c_uint32, c_uint32, c_void_p]
    lib.rknn_init.restype = c_int
    lib.rknn_inputs_set.argtypes = [c_uint64, c_uint32, c_void_p]
    lib.rknn_inputs_set.restype = c_int
    lib.rknn_run.argtypes = [c_uint64, c_void_p]
    lib.rknn_run.restype = c_int
    lib.rknn_outputs_get.argtypes = [c_uint64, c_uint32, c_void_p, c_void_p]
    lib.rknn_outputs_get.restype = c_int
    lib.rknn_outputs_release.argtypes = [c_uint64, c_uint32, c_void_p]
    lib.rknn_outputs_release.restype = c_int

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

    def _open_model(path):
        data = open(path, "rb").read()
        blob = (c_ubyte * len(data)).from_buffer_copy(data)
        ctx = c_uint64()
        if lib.rknn_init(byref(ctx), blob, c_uint32(len(data)), c_uint32(0), None) != 0:
            return None
        return ctx, blob

    def _run_model(ctx, sample, dest) -> bool:
        entered = _In()
        entered.index = 0
        entered.buf = sample.ctypes.data
        entered.size = sample.nbytes
        entered.pass_through = 0
        entered.type = 1
        entered.fmt = 1
        if lib.rknn_inputs_set(ctx, 1, byref(entered)) != 0 or lib.rknn_run(ctx, None) != 0:
            return False
        slot = _Out()
        slot.want_float = 0
        slot.is_prealloc = 1
        slot.index = 0
        slot.buf = dest.ctypes.data
        slot.size = dest.nbytes
        if lib.rknn_outputs_get(ctx, 1, byref(slot), None) != 0:
            return False
        lib.rknn_outputs_release(ctx, 1, byref(slot))
        return True

    opened = _open_model("/userdata/models/depth_one.rknn")
    if not opened:
        shared["_depth_err"] = "npu_load"
        open("/tmp/ego-npu.log", "w").write("coarse model did not start\n")
        return
    coarse, _coarse_blob = opened
    opened = _open_model("/userdata/models/depth_up.rknn")
    if not opened:
        shared["_depth_err"] = "npu_up"
        open("/tmp/ego-npu.log", "w").write("upsample model did not start\n")
        return
    up, _up_blob = opened
    plane_n = 144 * 100 * 160
    coarse_out = np.empty((100, 160), np.float16)
    up_out = np.empty((144, 100, 160), np.float16)
    for _ in range(2):
        _plane_free.put(np.zeros(plane_n, np.float16))
    shared["npu_on"] = True
    shared["bm_kind"] = "npu"
    shared["_depth_err"] = ""
    open("/tmp/ego-npu.log", "w").write("npu depth on\n")
    n = 0
    t0 = time.monotonic()
    seen = None
    prev = None
    grid_h, grid_w = 100, 160
    while True:
        if shared.get("rec_on"):
            time.sleep(0.05)
            continue
        show = (
            shared.get("view") == "depth"
            or shared.get("depth_rtsp")
            or os.path.isfile("/userdata/camevision-uvc.on")
            or float(shared.get("depth_probe") or 0) > time.monotonic()
        )
        if not show and not cal.get("running"):
            time.sleep(0.05)
            continue
        frame = shared.get("cam0_coarse")
        if frame is None or frame is seen:
            time.sleep(0.001)
            continue
        seen = frame
        try:
            t_a = time.monotonic()
            small = frame
            if int(small.shape[0]) < grid_h or int(small.shape[1]) < grid_w:
                time.sleep(0.002)
                continue
            cap = int(shared.get("depth_cap") or 20)
            period = 1.0 / float(max(1, min(20, cap)))
            next_t = float(shared.get("_depth_next") or 0.0)
            nowp = time.monotonic()
            if nowp < next_t:
                time.sleep(next_t - nowp)
            shared["_depth_next"] = time.monotonic() + period
            flat = small.reshape(-1)
            step = max(1, int(flat.size) // 256)
            sample_px = flat[::step]
            lo = float(sample_px.min())
            hi = float(sample_px.max())
            if float(small.mean()) >= 235.0 and (hi - lo) <= 24.0:
                prev = None
                shared["depth_blank"] = True
                shared["_span"] = None
                if not shared.get("_blank_sent"):
                    blank = bytearray(grid_h * grid_w)
                    shared["disp_wh"] = (grid_w, grid_h)
                    shared["disp"] = blank
                    shared["_blank_sent"] = True
                shared["depth_ms"] = (time.monotonic() - t_a) * 1000
                n += 1
                now = time.monotonic()
                if now - t0 >= 1.0:
                    shared["depth_fps"] = n / (now - t0)
                    n = 0
                    t0 = now
                continue
            shared["depth_blank"] = False
            shared["_blank_sent"] = False
            t_inf = time.monotonic()
            nx, ny = 1, 1
            sample = (small.astype(np.float16) * np.float16(1.0 / 255.0)).reshape(1, grid_h, grid_w, 1)
            t_run = time.monotonic()
            ran = _run_model(coarse, np.ascontiguousarray(sample), coarse_out)
            shared["npu_ms"] = (time.monotonic() - t_run) * 1000.0
            if not ran:
                shared["_depth_err"] = "npu_infer"
                time.sleep(0.02)
                continue
            mosaic = coarse_out.astype(np.float32)
            # The model edge is not scene depth. Copy the inside out so the
            # picture has no colored rim.
            if mosaic.shape[0] > 20 and mosaic.shape[1] > 20:
                mosaic[:8] = mosaic[8]
                mosaic[-8:] = mosaic[-9]
                mosaic[:, :8] = mosaic[:, 8:9]
                mosaic[:, -8:] = mosaic[:, -9:-8]
            if n % 4 == 0 or not shared.get("npu_obs"):
                cy, cx = mosaic.shape[0] // 2, mosaic.shape[1] // 2
                shared["npu_obs"] = {
                    "lo": float(np.percentile(mosaic, 2)),
                    "hi": float(np.percentile(mosaic, 98)),
                    "center": float(np.median(mosaic[max(0, cy - 2) : cy + 3, max(0, cx - 2) : cx + 3])),
                    "t": time.time(),
                }
            saved = shared.get("npu_cal") or {}
            if saved.get("hi") is not None and saved.get("lo") is not None and float(saved["hi"]) > float(saved["lo"]):
                lo, hi = float(saved["lo"]), float(saved["hi"])
            else:
                obs = shared.get("npu_obs") or {}
                lo = float(obs.get("lo") or 0.0)
                hi = float(obs.get("hi") or 1.0)
            norm = np.clip((mosaic - lo) * (255.0 / max(1e-3, hi - lo)), 0, 255).astype(np.uint8)
            if saved.get("invert", True):
                norm = 255 - norm
            if prev is not None and prev.shape == norm.shape:
                norm = ((norm.astype(np.uint16) * 3 + prev) >> 2).astype(np.uint8)
            prev = norm
            acc = str(shared.get("depth_acc") or "fast")
            shared["bm_kind"] = "npu-" + acc
            shared["disp_wh"] = (nx * grid_w, ny * grid_h)
            infer_ms = (time.monotonic() - t_inf) * 1000
            t_paint = time.monotonic()
            if show and acc == "fast":
                shared["_npu_paint"] = norm.copy()
            elif show:
                dw, dh = _depth_size()
                raw = None
                if acc != "fast":
                    up_in = sample
                    if acc == "mid":
                        soft = cv2.GaussianBlur(sample.reshape(grid_h, grid_w).astype(np.float32), (5, 5), 0)
                        up_in = np.ascontiguousarray(soft.astype(np.float16).reshape(1, grid_h, grid_w, 1))
                    if _run_model(up, np.ascontiguousarray(up_in), up_out):
                        raw = _npu_tiles_nv12(up_out)
                        infer_ms = (time.monotonic() - t_inf) * 1000
                        shared["_depth_err"] = ""
                    else:
                        shared["_depth_err"] = "npu_up_run"
                        if shared.get("_up_logged") != acc:
                            shared["_up_logged"] = acc
                            open("/tmp/ego-npu.log", "a").write("upsample %s failed\n" % acc)
                if raw is None:
                    color = str(shared.get("depth_color") or "jet")
                    lut = shared.get("_heat_lut")
                    if lut is None or lut[0] != color:
                        table = _DEPTH_LUTS.get(color) or LUT
                        bend = [min(255, int(round(255.0 * (i / 255.0) ** 0.7))) for i in range(256)]
                        lut_y = np.array([[table[bend[i]][0]] for i in range(256)], dtype=np.uint8)
                        lut_u = np.array([[table[bend[i]][1]] for i in range(256)], dtype=np.uint8)
                        lut_v = np.array([[table[bend[i]][2]] for i in range(256)], dtype=np.uint8)
                        shared["_heat_lut"] = (color, lut_y, lut_u, lut_v)
                    else:
                        _, lut_y, lut_u, lut_v = lut
                    ysmall = cv2.LUT(norm, lut_y)
                    y = cv2.resize(ysmall, (dw, dh), interpolation=cv2.INTER_LINEAR)
                    half = cv2.resize(norm, (dw // 2, dh // 2), interpolation=cv2.INTER_LINEAR)
                    u = cv2.LUT(half, lut_u)
                    v = cv2.LUT(half, lut_v)
                    dframe = dw * dh * 3 // 2
                    raw = shared.get("_depth_jpg_nv")
                    if raw is None or len(raw) != dframe:
                        raw = bytearray(dframe)
                        shared["_depth_jpg_nv"] = raw
                    nv = np.frombuffer(raw, dtype=np.uint8)
                    nv[: dw * dh] = y.reshape(-1)
                    chroma = nv[dw * dh :].reshape(-1, 2)
                    chroma[:, 0] = u.reshape(-1)
                    chroma[:, 1] = v.reshape(-1)
                if raw is not None:
                    frame, ew, eh = _turned_depth(raw, int(dw), int(dh))
                    enc = (shared.get("enc_depth") or {}).get((int(ew), int(eh)))
                    if enc is None:
                        enc = _rtsp_encoder(int(ew), int(eh))
                    if isinstance(enc, (TurboEnc, MppEnc)):
                        jpg = enc.encode(frame)
                        if jpg:
                            _show_jpg("xyz", jpg)
                shared["depth_frame"] = (dw, dh)
            shared["depth_ms"] = infer_ms
            shared["heat_ms"] = (time.monotonic() - t_paint) * 1000 if show else 0.0
            if shared.get("_depth_err") != "npu_up_run":
                shared["_depth_err"] = ""
            n += 1
            now = time.monotonic()
            if now - t0 >= 1.0:
                fps = n / (now - t0)
                n = 0
                t0 = now
                if not (show and acc == "fast"):
                    shared["depth_fps"] = fps
                    shared["heat_fps"] = fps
                if shared.get("view") != "depth":
                    continue
                dw, dh = shared.get("depth_frame") or _depth_size()
                if _ox_board():
                    _ox_set_stat()
                elif AR_CAMERA is None:
                    set_stat(
                        color_fps=float(shared.get("color_fps") or 0.0),
                        depth_fps=fps,
                        heat_fps=fps,
                        w=_live_wh()[0],
                        h=_live_wh()[1],
                        dw=int(dw),
                        dh=int(dh),
                        kind=str(shared.get("bm_kind") or "npu"),
                        bm_ms=float(shared.get("depth_ms") or 0.0),
                        npu_ms=float(shared.get("npu_ms") or 0.0),
                        paint=float(shared.get("heat_ms") or 0.0),
                        grid="%dx%d" % (nx, ny),
                        heat_err=shared.get("_heat_err") or "",
                        bm_err=shared.get("_depth_err") or "",
                        trig=1 if shared.get("trig_on") else 0,
                        rec_on=1 if shared.get("rec_on") else 0,
                        sd_on=1 if os.path.ismount("/mnt/sdcard") else 0,
                    )
        except Exception as exc:
            shared["_depth_err"] = "npu_" + type(exc).__name__
            print("npu depth", type(exc).__name__, exc, flush=True)
            time.sleep(0.05)


def bm_loop(ex) -> None:
    try:
        os.nice(10)
    except Exception:
        pass
    try:
        import cv2
        cv2.setNumThreads(3)
    except Exception:
        pass
    n = 0
    t0 = time.monotonic()
    last_ms = 0.0
    seen = (None, None)
    while True:
        if shared.get("rec_on"):
            now_r = time.monotonic()
            if now_r - float(shared.get("_rec_stat_t") or 0) > 0.2:
                shared["_rec_stat_t"] = now_r
                rec = shared.get("recorder")
                st = rec.status() if rec else {}
                set_stat(
                    color_fps=float(shared.get("color_fps") or 0.0),
                    depth_fps=float(shared.get("depth_fps") or 0.0),
                    heat_fps=float(shared.get("heat_fps") or 0.0),
                    w=_live_wh()[0],
                    h=_live_wh()[1],
                    kind=(shared.get("bm_kind") or "") if shared.get("view") == "depth" else "",
                    rec_on=1,
                    rec_fps=float((st or {}).get("fps") or 0),
                    rec_storage=(st or {}).get("storage") or "",
                    rec_saving=1 if shared.get("rec_saving") else 0,
                    rec_saving_kind=str(shared.get("rec_saving_kind") or ""),
                    rec_path=str(shared.get("rec_saved_path") or ""),
                    rec_saved_kind=str(shared.get("rec_saved_kind") or ""),
                    sd_on=1 if os.path.ismount("/mnt/sdcard") else 0,
                )
            time.sleep(0.05)
            continue
        if shared.get("view") != "depth" or shared.get("npu_on"):
            time.sleep(0.05)
            continue
        a, b = eyes()
        if not a or not b or (a is seen[0] and b is seen[1]):
            time.sleep(0.003)
            continue
        seen = (a, b)
        t_a = time.monotonic()
        try:
            d = depth_match(a, b)
        except Exception as exc:
            if shared.get("_bm_err") != type(exc).__name__:
                shared["_bm_err"] = type(exc).__name__
                print("depth_match", type(exc).__name__, exc, flush=True)
            time.sleep(0.05)
            continue
        shared["disp"] = d
        last_ms = (time.monotonic() - t_a) * 1000
        n += 1
        now = time.monotonic()
        if now - t0 >= 1.0:
            fps = n / (now - t0)
            n = 0
            t0 = now
            shared["depth_fps"] = fps
            dw, dh = shared.get("depth_frame") or _depth_size()
            gw, gh = shared.get("disp_wh") or (0, 0)
            cells = max(1, int(gw) * int(gh))
            set_stat(
                color_fps=float(shared.get("color_fps") or 0.0),
                depth_fps=fps,
                heat_fps=float(shared.get("heat_fps") or 0.0),
                w=_live_wh()[0],
                h=_live_wh()[1],
                dw=int(dw),
                dh=int(dh),
                kind=shared.get("bm_kind") or "",
                bm_ms=last_ms,
                hit=100.0 * float(shared.get("hit") or 0) / float(cells),
                grid="%dx%d" % (int(gw), int(gh)),
                heat_ms=float(shared.get("heat_ms") or 0.0),
                heat_err=shared.get("_heat_err") or "",
                bm_err=shared.get("_bm_err") or "",
                trig=1 if shared.get("trig_on") else 0,
                rec_on=1 if shared.get("rec_on") else 0,
                sd_on=1 if os.path.ismount("/mnt/sdcard") else 0,
                rec_saving=1 if shared.get("rec_saving") else 0,
                rec_path=str(shared.get("rec_saved_path") or ""),
            )
        cap = int(shared.get("depth_cap") or 20)
        leftover = (1.0 / float(max(1, min(20, cap)))) - (time.monotonic() - t_a)
        if leftover > 0:
            time.sleep(leftover)


def heat_loop(ex) -> None:
    try:
        os.nice(5)
    except Exception:
        pass
    last = None
    n = 0
    t0 = time.monotonic()
    while True:
        if shared.get("npu_on"):
            time.sleep(0.05)
            continue
        d = shared.get("disp")
        if not d or d is last:
            time.sleep(0.004)
            continue
        last = d
        t_r = time.monotonic()
        raw = render_xyz(d)
        shared["heat_ms"] = (time.monotonic() - t_r) * 1000
        dw, dh = shared.get("depth_frame") or _depth_size()
        frame, ew, eh = _turned_depth(raw, int(dw), int(dh))
        enc = (shared.get("enc_depth") or {}).get((int(ew), int(eh))) or ex
        if not isinstance(enc, (TurboEnc, MppEnc)):
            enc = _rtsp_encoder(int(ew), int(eh))
        if len(frame) != int(ew) * int(eh) * 3 // 2:
            continue
        try:
            if isinstance(enc, (TurboEnc, MppEnc)):
                jpg = enc.encode(frame)
                if jpg:
                    _show_jpg("xyz", jpg)
            else:
                enc.push(raw)
        except Exception as exc:
            shared["_heat_err"] = type(exc).__name__
            continue
        n += 1
        now = time.monotonic()
        if now - t0 >= 1.0:
            shared["heat_fps"] = n / (now - t0)
            n = 0
            t0 = now


def _jpeg_eoi(jpg) -> bytes:
    """Keep a complete JPEG. The phone drops a frame that does not end on FFD9."""
    if not jpg:
        return b""
    if not isinstance(jpg, (bytes, bytearray)):
        try:
            jpg = bytes(jpg)
        except Exception:
            return b""
    start = jpg.find(b"\xff\xd8")
    if start < 0:
        return b""
    end = jpg.rfind(b"\xff\xd9")
    if end < start:
        return b""
    return bytes(jpg[start : end + 2])


def _publish_named_jpg(path: str, jpg: bytes) -> None:
    if not path or not jpg:
        return
    tmp = path + ".new"
    try:
        with open(tmp, "wb") as fh:
            fh.write(jpg)
        os.replace(tmp, path)
    except OSError:
        pass


class EncWorker:
    def __init__(self, enc, key: str, path: str = "", cpu: int = 2) -> None:
        self.enc = enc
        self.key = key
        self.path = path
        self.cpu = cpu
        self.frame = None
        self.ev = threading.Event()
        self.done = threading.Event()
        self.done.set()
        self.n = 0
        self.t0 = time.monotonic()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self) -> None:
        while True:
            self.ev.wait()
            self.ev.clear()
            frame = self.frame
            cpu = self.cpu
            if self.key == "ov1" and shared.get("view") == "depth":
                cpu = 2
            try:
                os.sched_setaffinity(0, {cpu})
            except Exception:
                pass
            jpg = b""
            t_enc = time.monotonic()
            enc = self.enc
            if isinstance(enc, dict) and frame is not None:
                n = len(frame)
                enc = None
                for wh, item in self.enc.items():
                    if wh[0] * wh[1] * 3 // 2 == n:
                        enc = item
                        break
            if enc is not None and frame is not None:
                try:
                    jpg = enc.encode(frame)
                except Exception:
                    jpg = b""
            shared["ej_" + self.key] = (time.monotonic() - t_enc) * 1000.0
            jpg = _jpeg_eoi(jpg)
            if jpg:
                _show_jpg(self.key, jpg)
            self.n += 1
            now = time.monotonic()
            if now - self.t0 >= 1.0:
                shared["pv_" + self.key] = self.n / (now - self.t0)
                self.n = 0
                self.t0 = now
            self.done.set()

    def submit(self, frame) -> bool:
        """One encode at a time. A busy worker keeps the last JPEG."""
        if not self.done.is_set():
            return False
        self.frame = frame
        self.done.clear()
        self.ev.set()
        return True

    def join(self) -> None:
        self.done.wait()


def _publish_live_jpg(jpg: bytes) -> None:
    if not jpg:
        return
    tmp = LIVE_JPG + ".new"
    try:
        with open(tmp, "wb") as fh:
            fh.write(jpg)
        os.replace(tmp, LIVE_JPG)
    except OSError:
        pass


def _uvc_on() -> bool:
    now = time.monotonic()
    if now - float(shared.get("_uvc_chk") or 0.0) >= 1.0:
        shared["_uvc_on"] = os.path.isfile("/userdata/camevision-uvc.on")
        shared["_uvc_chk"] = now
    return bool(shared.get("_uvc_on"))


def _stamp_uvc(jpg: bytes, stream: int) -> bytes:
    if len(jpg) < 4 or jpg[:2] != b"\xff\xd8":
        return jpg
    live = _ae_manual or _ae_auto
    total = _ae_again_regs(live["again"])[2] * _ae_dgain_regs(live["dgain"])[2]
    lines = int(live.get("lines") or 0) & 0xFFFF
    gain = int(total * 100) & 0xFFFF
    iso = int(round(total * _AE_ISO_PER_X)) & 0xFFFF
    light = {"auto": 0, "50": 50, "60": 60}.get(_ae_light, 0) & 0xFFFF
    fps = int(float(shared.get("cap_fps") or 0) * 100) & 0xFFFF
    depth = int(float(shared.get("depth_fps") or 0) * 100) & 0xFFFF
    color = str(shared.get("depth_color") or "").encode("ascii", "ignore")[:8].ljust(8, b"\0")
    now = time.time()
    mono = time.monotonic_ns()
    body = b"CVU1" + struct.pack(
        "<BHHQIIHHHH8s",
        stream & 0xFF,
        lines,
        gain,
        mono,
        int(now) & 0xFFFFFFFF,
        int((now % 1) * 1000000000) & 0xFFFFFFFF,
        iso,
        light,
        fps,
        depth,
        color,
    )
    seg = b"\xff\xef" + struct.pack(">H", len(body) + 2) + body
    return jpg[:2] + seg + jpg[2:]


def _publish_uvc_file(path: str, jpg: bytes, stream: int) -> None:
    if not jpg:
        return
    stamped = _stamp_uvc(jpg, stream)
    if shared.get("_uvc_file_" + path) == len(stamped) and shared.get("_uvc_id_" + path) == id(jpg):
        return
    shared["_uvc_file_" + path] = len(stamped)
    shared["_uvc_id_" + path] = id(jpg)
    tmp = path + ".new"
    try:
        with open(tmp, "wb") as fh:
            fh.write(stamped)
        os.replace(tmp, path)
    except OSError:
        pass


def _publish_uvc_triplet() -> None:
    if not _uvc_on():
        return
    with lock:
        j0 = latest.get("ov0") or b""
        j1 = latest.get("ov1") or b""
        jd = latest.get("xyz") or b""
    _publish_uvc_file("/tmp/camevision-uvc-cam0.jpg", j0, 0)
    _publish_uvc_file("/tmp/camevision-uvc-cam1.jpg", j1, 1)
    _publish_uvc_file("/tmp/camevision-uvc-depth.jpg", jd, 2)
    _uvc_apply_controls()


def _uvc_apply_controls() -> None:
    """A PC using the camera as a USB webcam (UVC) can set exposure and gain.

    The bridge writes the PC's values to /tmp/camevision-uvc-<eye>.json. Manual (ae=1)
    goes into the page's manual mode, so it reaches the sensor gain registers; auto (ae=2)
    hands back to the page's auto exposure. UVC gain 0..128 has no unit: it maps on a log
    scale to total sensor gain 1x .. analog max x digital max, split analog first.
    """
    global _ae_manual
    now = time.monotonic()
    if now - float(shared.get("_uvc_apply") or 0.0) < 1.0:
        return
    shared["_uvc_apply"] = now
    for name in ("cam1", "cam0"):
        try:
            data = json.loads(open("/tmp/camevision-uvc-%s.json" % name, encoding="utf-8").read())
        except (OSError, ValueError):
            continue
        if int(data.get("touched") or 0) != 1:
            continue
        stamp = (int(data.get("ae") or 0), int(data.get("exposure") or 0), int(data.get("gain") or 0))
        if shared.get("_uvc_set") == stamp:
            return
        shared["_uvc_set"] = stamp
        if stamp[0] == 1:
            lines = int(round(max(1, stamp[1]) * 1e-4 / _ae_line_s))
            total = (_AE_AGAIN_MAX * _AE_DGAIN_MAX) ** (max(0, min(128, stamp[2])) / 128.0)
            again, dgain = _ae_total_split(total)
            want = {"lines": _ae_flicker_snap(lines), "again": again, "dgain": dgain}
            shared["_uvc_manual"] = True
        elif shared.get("_uvc_manual"):
            want = None
            shared["_uvc_manual"] = False
        else:
            return
        with _ae_guard:
            _ae_manual = want
            try:
                _ae_light_save()
            except OSError:
                pass
        _ae_apply(want or dict(_ae_auto), force=True)
        _ae_publish()
        return


def _save_preview_files() -> None:
    paths = (("ov0", "/tmp/ego-phone-right.jpg"), ("ov1", "/tmp/ego-phone-left.jpg"))
    last = {}
    while True:
        for key, path in paths:
            with lock:
                jpg = latest.get(key) or b""
            if jpg and jpg is not last.get(key):
                last[key] = jpg
                _publish_named_jpg(path, jpg)
        time.sleep(0.1)


def color_loop(e0, e1, er0, er1) -> None:
    try:
        os.sched_setaffinity(0, {2})
    except Exception:
        pass
    n = 0
    t0 = time.monotonic()
    last_enc = 0.0
    last_uvc = 0.0
    # Right is ov0 / CAM0. Left is ov1 / CAM1. One missing eye must not hide the other.
    w0 = EncWorker(e0, "ov0", "/tmp/ego-phone-right.jpg", 2) if isinstance(e0, (TurboEnc, MppEnc, dict)) else None
    w1 = EncWorker(e1, "ov1", "/tmp/ego-phone-left.jpg", 3) if isinstance(e1, (TurboEnc, MppEnc, dict)) else None
    threading.Thread(target=_save_preview_files, daemon=True).start()
    seen = (None, None)
    while True:
        if shared.get("rec_on") or (shared.get("view") == "depth" and not _uvc_on()):
            time.sleep(0.02)
            continue
        full_fast = shared.get("fast_jpg") and _live_wh() == (CAM_W, CAM_H)
        a, b = eyes()
        pa = shared.get("cam0_pv")
        pb = shared.get("cam1_pv")
        new_a = pa is not None and pa is not seen[0]
        new_b = pb is not None and pb is not seen[1]
        if not new_a and not new_b:
            time.sleep(0.02 if full_fast else 0.05)
        else:
            t_a = time.monotonic()
            if full_fast:
                pass
            elif w0 and w1:
                if new_a and w0.done.is_set() and w0.submit(pa):
                    seen = (pa, seen[1])
                if new_b and w1.done.is_set() and w1.submit(pb):
                    seen = (seen[0], pb)
            else:
                if new_a:
                    e0.push(scale_nv12_live(a))
                    seen = (a, seen[1])
                if new_b:
                    e1.push(scale_nv12_live(b))
                    seen = (seen[0], b)
            last_enc = (time.monotonic() - t_a) * 1000
            n += 1
        want = cal["running"] or (time.monotonic() - shared.get("want_raw", 0.0) < 5.0)
        if want:
            with lock:
                latest["raw0"] = latest.get("ov0") or b""
                latest["raw1"] = latest.get("ov1") or b""
        now_u = time.monotonic()
        if now_u - last_uvc >= UVC_PERIOD:
            last_uvc = now_u
            try:
                if _uvc_on():
                    _publish_uvc_triplet()
                else:
                    with lock:
                        _publish_live_jpg(latest.get("ov0") or b"")
            except Exception:
                pass
        now = time.monotonic()
        if now - t0 >= 1.0:
            n = 0
            t0 = now
            shared["enc_ms"] = last_enc
            if CFG.get("depth_rtsp"):
                _rtsp_sync()
            set_stat(
                color_fps=float(shared.get("color_fps") or 0.0),
                c0=float(shared.get("cam0_fps") or 0.0),
                c1=float(shared.get("cam1_fps") or 0.0),
                pv0=float(shared.get("pv_ov0") or 0.0),
                pv1=float(shared.get("pv_ov1") or 0.0),
                ej0=float(shared.get("ej_ov0") or 0.0),
                ej1=float(shared.get("ej_ov1") or 0.0),
                sc0=float(shared.get("sc0") or 0.0),
                sc1=float(shared.get("sc1") or 0.0),
                wr0=float(shared.get("wr_ov0") or 0.0),
                wr1=float(shared.get("wr_ov1") or 0.0),
                depth_fps=float(shared.get("depth_fps") or 0.0) if shared.get("view") == "depth" or shared.get("depth_rtsp") else 0.0,
                heat_fps=float(shared.get("heat_fps") or 0.0) if shared.get("view") == "depth" or shared.get("depth_rtsp") else 0.0,
                w=_live_wh()[0],
                h=_live_wh()[1],
                kind=(shared.get("bm_kind") or "") if shared.get("view") == "depth" or shared.get("depth_rtsp") else "",
                trig=1 if shared.get("trig_on") else 0,
                rec_on=1 if shared.get("rec_on") else 0,
                rec_saving=1 if shared.get("rec_saving") else 0,
                rec_saving_kind=str(shared.get("rec_saving_kind") or ""),
                rec_path=str(shared.get("rec_saved_path") or ""),
                rec_saved_kind=str(shared.get("rec_saved_kind") or ""),
                sd_on=1 if os.path.ismount("/mnt/sdcard") else 0,
            )


def pump_ff(enc, key: str) -> None:
    last = b""
    while True:
        jpg = enc.get()
        if jpg and jpg is not last:
            last = jpg
            _show_jpg(key, jpg)
        time.sleep(0.002)


def _peer_gone(conn: socket.socket) -> bool:
    """True once the client has closed: the socket reads as ready with nothing to read (EOF)."""
    try:
        ready, _, _ = select.select([conn], [], [], 0)
        if not ready:
            return False
        return conn.recv(1, socket.MSG_PEEK) == b""
    except (OSError, ValueError):
        return True


def send_mjpeg(conn: socket.socket, key: str) -> None:
    try:
        try:
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            # One picture in the kernel queue. A larger buffer shows an old frame.
            conn.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 8 * 1024)
            low = getattr(socket, "TCP_NOTSENT_LOWAT", 25)
            conn.setsockopt(socket.IPPROTO_TCP, low, 2048)
        except OSError:
            pass
        conn.sendall(
            b"HTTP/1.1 200 OK\r\nCache-Control: no-store\r\n"
            b"Content-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n"
        )
        seen = -1
        idle_check = time.monotonic()
        while True:
            if key in ("ov0", "ov1"):
                shared["want_raw"] = time.monotonic()
            with lock:
                seq = int(shared.get("live_seq_" + key) or 0)
                jpg = latest.get(key) or b""
            if jpg and seq != seen:
                seen = seq
                conn.sendall(
                    b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                    + str(len(jpg)).encode()
                    + b"\r\n\r\n"
                    + jpg
                    + b"\r\n"
                )
            else:
                _live_wake.clear()
                with lock:
                    seq = int(shared.get("live_seq_" + key) or 0)
                    jpg = latest.get(key) or b""
                if jpg and seq != seen:
                    continue
                # A stream with no new frames (/raw* once want_raw lapses) never fails a send, so a
                # client that left was never noticed: one thread per old client, polling forever
                # (85 such threads halved the preview rate in the 2026-11-29 soak).
                now = time.monotonic()
                if now - idle_check >= 1.0:
                    idle_check = now
                    if _peer_gone(conn):
                        return
                _live_wake.wait(0.02)
    except Exception:
        pass
    finally:
        try:
            conn.close()
        except Exception:
            pass


def _send(conn: socket.socket, ctype: bytes, body: bytes) -> None:
    conn.sendall(
        b"HTTP/1.1 200 OK\r\nContent-Type: " + ctype + b"\r\n"
        b"Cache-Control: no-store\r\nContent-Length: "
        + str(len(body)).encode()
        + b"\r\n\r\n"
        + body
    )


def _read_http(conn: socket.socket):
    data = b""
    while b"\r\n\r\n" not in data:
        chunk = conn.recv(4096)
        if not chunk:
            break
        data += chunk
        if len(data) > 400000:
            break
    head, _, rest = data.partition(b"\r\n\r\n")
    lines = head.split(b"\r\n")
    path = b"/"
    query = b""
    method = b"GET"
    if lines:
        parts = lines[0].split(b" ")
        if len(parts) >= 2:
            method = parts[0]
            raw = parts[1]
            path, _, query = raw.partition(b"?")
    length = 0
    for line in lines[1:]:
        if line.lower().startswith(b"content-length:"):
            try:
                length = int(line.split(b":", 1)[1].strip() or b"0")
            except ValueError:
                length = 0
    body = rest
    while len(body) < length:
        chunk = conn.recv(min(4096, length - len(body)))
        if not chunk:
            break
        body += chunk
    return method, path, query, body


def phone_jpeg(which: str) -> bytes:
    """phone-preview-eye: last finished scaled JPEG for this eye alone.

    Left is ov1 (CAM1), right is ov0 (CAM0), matching the live page.
    Does not encode. Recording is a separate 1920x1200 at 30 fps path.
    """
    key = {"left": "ov1", "right": "ov0"}.get(which, "xyz")
    with lock:
        jpg = latest.get(key) or b""
    return _jpeg_eoi(jpg)


def _cal_json() -> bytes:
    return json.dumps(cal_status()).encode()


# Page right is CAM0 / m00 / subdev10. Page left is CAM1 / m01 / subdev5.
#
# Exposure and gain, measured on the board (EXPOSURE.md):
#   - The SC233HGS kernel driver maps V4L2 analogue_gain to the fine-gain register only
#     (0x3e09 = code >> 8, 1.0x to 2.0x), so the page writes the gain registers itself.
#   - Analog gain  = 2^n (0x3e08 = 0x00,0x01,0x03,0x07,0x0f,0x1f) x 0x3e09 / 64 (0x40..0x7f).
#   - Digital gain = 2^m (0x3e06 = 0x00,0x01,0x03,0x07,0x0f)      x 0x3e07 / 128 (0x80..0xfe).
#   - The driver mirrors fine gain into 0x3e0b and writes 0x3e3d = fine >> 2; so does the page.
#   - Exposure stays on V4L2_CID_EXPOSURE, which the driver writes correctly (0x3e00..0x3e02).
#   - rkaiq writes one exposure when it starts and then never adapts, so auto exposure is here.
# Limits are the IQ file's CISAgainRange (53.975) and CISDgainRange (31.75).
_AE_RIGHT = "/dev/v4l-subdev10"
_AE_LEFT = "/dev/v4l-subdev5"
_AE_EYES = (_AE_LEFT, _AE_RIGHT)
_AE_EXPOSURE_ID = 0x00980911
_VIDIOC_G_CTRL = 0xC008561B
_VIDIOC_S_CTRL = 0xC008561C
_ae_line_s = 2250 / 216000000.0
_AE_AGAIN_MAX = 53.975
_AE_DGAIN_MAX = 31.75
_AE_ISO_PER_X = 50  # Rockchip rkaiq: iso = gain * 50
_AE_TARGET = 110.0  # mean luma of the left eye's processed picture, 0..255
_AE_SENSOR = 0x30
_I2C_RDWR = 0x0707
_I2C_M_RD = 0x0001
_ae_manual = None  # {"lines": int, "again": float, "dgain": float} while manual
_ae_auto = {"lines": 1920, "again": 1.0, "dgain": 1.0}
_ae_req = 0
_ae_guard = threading.Lock()
_ae_fds: dict[str, int] = {}
_ae_i2c: dict[str, int] = {}
_ae_luma = {"y": None, "t": 0.0, "n": 0}
_ae_last: dict[str, tuple] = {}


class _I2cMsg(ctypes.Structure):
    _fields_ = [("addr", ctypes.c_uint16), ("flags", ctypes.c_uint16),
                ("len", ctypes.c_uint16), ("buf", ctypes.c_void_p)]


class _I2cRdwr(ctypes.Structure):
    _fields_ = [("msgs", ctypes.c_void_p), ("nmsgs", ctypes.c_uint32)]


def _ae_bus(dev: str) -> int | None:
    """I2C bus of a sensor subdev, from its name, e.g. 'm01_f_sc233hgs 6-0030'."""
    try:
        name = open("/sys/class/video4linux/%s/name" % os.path.basename(dev)).read().strip()
        return int(name.rsplit(" ", 1)[1].split("-", 1)[0])
    except (OSError, ValueError, IndexError):
        return None


def _ae_i2c_fd(dev: str) -> int | None:
    fd = _ae_i2c.get(dev)
    if fd is None:
        bus = _ae_bus(dev)
        if bus is None:
            return None
        fd = os.open("/dev/i2c-%d" % bus, os.O_RDWR)
        _ae_i2c[dev] = fd
    return fd


def _ae_i2c_drop(dev: str) -> None:
    fd = _ae_i2c.pop(dev, None)
    if fd is not None:
        try:
            os.close(fd)
        except OSError:
            pass


def _ae_xfer(dev: str, out: bytes, nread: int = 0) -> bytes:
    fd = _ae_i2c_fd(dev)
    if fd is None:
        raise OSError("no i2c bus for %s" % dev)
    wbuf = ctypes.create_string_buffer(out, len(out))
    rbuf = ctypes.create_string_buffer(max(1, nread))
    msgs = (_I2cMsg * 2)()
    msgs[0] = _I2cMsg(_AE_SENSOR, 0, len(out), ctypes.addressof(wbuf))
    count = 1
    if nread:
        msgs[1] = _I2cMsg(_AE_SENSOR, _I2C_M_RD, nread, ctypes.addressof(rbuf))
        count = 2
    req = _I2cRdwr(ctypes.addressof(msgs), count)
    fcntl.ioctl(fd, _I2C_RDWR, req)
    return rbuf.raw[:nread]


def _ae_reg_read(dev: str, reg: int, n: int) -> bytes:
    return _ae_xfer(dev, bytes([reg >> 8, reg & 0xFF]), n)


def _ae_reg_write(dev: str, reg: int, val: int) -> None:
    _ae_xfer(dev, bytes([reg >> 8, reg & 0xFF, val & 0xFF]))


def _ae_fd(dev: str) -> int:
    fd = _ae_fds.get(dev)
    if fd is None:
        fd = os.open(dev, os.O_RDWR)
        _ae_fds[dev] = fd
    return fd


def _ae_put(fd: int, cid: int, val: int) -> None:
    fcntl.ioctl(fd, _VIDIOC_S_CTRL, struct.pack("Ii", cid, int(val)))


# SC233HGS continuous trigger (datasheet V1.4 section 2.2): the programmed frame (VTS) must be a
# little shorter than the trigger period. VTS 3200 at 30 fps is exactly the period, so a pulse
# that comes a little late leaves the next one landing before the sensor is ready and both eyes
# skip that frame: about 1 in 1600, 29.97 fps (2026-11-29 soak on 5a67a6e3). 4 %, as the Cap
# recorder (ego_sd_record.py VTS_MARGIN). The driver's vblank floor (2000) cannot go below
# VTS 3200, so the registers are written here, and held: STREAMON, 3A and a rate change all
# write VTS 3200 again.
_TRIG_VTS_MARGIN = 1.04
_REG_VTS = 0x320E
_REG_TRIG = 0x3222
_REG_HOLD = 0x3800


def _trig_vts(fps: float | None = None) -> int:
    fps = float(fps or shared.get("cap_fps") or 30)
    return int(216_000_000 / (2250.0 * max(1.0, fps) * _TRIG_VTS_MARGIN))


def _ae_lines_max() -> int:
    # Exposure stays inside the shortened frame (VTS - 8), or a long exposure stretches it again.
    top = 1500 if int(shared.get("cap_fps") or 30) >= 50 else 3192
    return min(top, _trig_vts() - 8)


def _vts_keep() -> None:
    """Hold each eye that is in trigger mode at the trigger VTS (one group-hold write if it moved)."""
    want = _trig_vts()
    for dev in _AE_EYES:
        try:
            if not _ae_reg_read(dev, _REG_TRIG, 1)[0] & 0x01:
                continue  # free-running: its own VTS sets the rate, leave it
            raw = _ae_reg_read(dev, _REG_VTS, 2)
            if ((raw[0] << 8) | raw[1]) == want:
                continue
            _ae_reg_write(dev, _REG_HOLD, 0x00)
            _ae_reg_write(dev, _REG_VTS, (want >> 8) & 0xFF)
            _ae_reg_write(dev, _REG_VTS + 1, want & 0xFF)
            _ae_reg_write(dev, _REG_HOLD, 0x10)
            _ae_reg_write(dev, _REG_HOLD, 0x40)
        except OSError:
            _ae_i2c_drop(dev)


def _ae_split(gain: float, top: float, steps: int, unit: int, lo: int, hi: int) -> tuple:
    """Gain -> (coarse register, fine register, real gain) on the sensor's 2^n x fine ladder."""
    gain = max(1.0, min(top, float(gain)))
    n = 0
    while n < steps and 2.0 ** (n + 1) <= gain:
        n += 1
    fine = max(lo, min(hi, int(round(gain / (2.0 ** n) * unit))))
    return (1 << n) - 1, fine, (2.0 ** n) * fine / unit


def _ae_again_regs(again: float) -> tuple:
    return _ae_split(again, _AE_AGAIN_MAX, 5, 64, 0x40, 0x7F)


def _ae_dgain_regs(dgain: float) -> tuple:
    return _ae_split(dgain, _AE_DGAIN_MAX, 4, 128, 0x80, 0xFE)


def _ae_decode(raw: bytes) -> dict:
    """raw = registers 0x3e00..0x3e09."""
    lines = (raw[0] << 12) | (raw[1] << 4) | (raw[2] >> 4)
    a_n = bin(raw[8] & 0x1F).count("1")
    d_n = bin(raw[6] & 0x0F).count("1")
    again = (2.0 ** a_n) * raw[9] / 64.0
    dgain = (2.0 ** d_n) * raw[7] / 128.0
    return {
        "lines": lines,
        "ms": round(lines * _ae_line_s * 1000.0, 2),
        "again": round(again, 3),
        "dgain": round(dgain, 3),
        "gain": round(again * dgain, 3),
        "iso": int(round(again * dgain * _AE_ISO_PER_X)),
        "regs": "%02x %02x %02x %02x" % (raw[6], raw[7], raw[8], raw[9]),
    }


def _ae_eye(dev: str) -> dict:
    """What the sensor is doing now, read from its registers."""
    try:
        return _ae_decode(_ae_reg_read(dev, 0x3E00, 10))
    except OSError:
        _ae_i2c_drop(dev)
        return {}


def _ae_write(dev: str, want: dict, force: bool = False) -> None:
    lines = _ae_flicker_snap(want["lines"])
    a_c, a_f, _ = _ae_again_regs(want["again"])
    d_c, d_f, _ = _ae_dgain_regs(want["dgain"])
    key = (lines, a_c, a_f, d_c, d_f)
    if not force and _ae_last.get(dev) == key:
        return
    try:
        _ae_put(_ae_fd(dev), _AE_EXPOSURE_ID, lines)
    except OSError:
        old = _ae_fds.pop(dev, None)
        if old is not None:
            try:
                os.close(old)
            except OSError:
                pass
        return
    try:
        for reg, val in ((0x3E06, d_c), (0x3E07, d_f), (0x3E08, a_c), (0x3E09, a_f),
                         (0x3E0B, a_f), (0x3E3D, a_f >> 2)):
            _ae_reg_write(dev, reg, val)
    except OSError:
        _ae_i2c_drop(dev)
        return
    _ae_last[dev] = key


def _ae_apply(want: dict, force: bool = False) -> None:
    for dev in _AE_EYES:
        _ae_write(dev, want, force)


def _ae_sample(buf, w: int, h: int) -> None:
    """Mean luma of the left eye's picture, a few times a second, for auto exposure."""
    now = time.monotonic()
    if now - _ae_luma["t"] < 0.15:
        return
    try:
        import numpy as np

        y = np.frombuffer(buf, dtype=np.uint8, count=int(w) * int(h))[::61]
        _ae_luma["y"] = float(y.mean())
        _ae_luma["t"] = now
        _ae_luma["n"] += 1
    except Exception:
        pass


def _ae_flicker_lines() -> int:
    hz = 60 if _ae_light == "60" else 50
    return int(round(1.0 / (2.0 * hz) / _ae_line_s))


def _ae_flicker_snap(lines) -> int:
    """Auto or manual exposure to whole flicker steps, at least one."""
    lines_max = _ae_lines_max()
    step = _ae_flicker_lines()
    if step > lines_max:
        return max(3, min(lines_max, int(lines)))
    n = max(1, min(lines_max // step, int(round(float(lines) / step))))
    return n * step


def _ae_plan(total: float) -> dict:
    """Total exposure (rows x gain) -> exposure first, then analog gain, then digital gain.
    Exposure is whole mains-flicker steps, at least one step, so lamps do not flicker."""
    lines_max = _ae_lines_max()
    step = _ae_flicker_lines()
    lines = max(3.0, min(float(lines_max), total))
    if step <= lines_max:
        lines = float(max(1, int(lines // step)) * step)
    rest = max(1.0, total / lines)
    again = min(_AE_AGAIN_MAX, rest)
    dgain = max(1.0, min(_AE_DGAIN_MAX, rest / again))
    return {"lines": int(lines), "again": again, "dgain": dgain}


def _ae_step() -> None:
    """One auto exposure update from the left eye's mean luma."""
    y = _ae_luma["y"]
    if y is None or time.monotonic() - _ae_luma["t"] > 1.0:
        return
    cur = _ae_auto
    a_real = _ae_again_regs(cur["again"])[2]
    d_real = _ae_dgain_regs(cur["dgain"])[2]
    total = cur["lines"] * a_real * d_real
    ratio = _AE_TARGET / max(1.0, y)
    if abs(math.log(ratio)) < math.log(1.08):
        return
    # The picture is gamma-encoded (about 1/2.2); half of the log error per step.
    step = max(0.5, min(2.0, ratio ** (2.2 * 0.5)))
    top = _ae_lines_max() * _AE_AGAIN_MAX * _AE_DGAIN_MAX
    want = _ae_plan(max(3.0, min(top, total * step)))
    _ae_auto.update(want)


def _ae_publish() -> None:
    with _ae_guard:
        manual = None if _ae_manual is None else dict(_ae_manual)
        light = _ae_light
    snap = {
        "left": _ae_eye(_AE_LEFT),
        "right": _ae_eye(_AE_RIGHT),
        "manual": 1 if manual else 0,
        "light": light,
        "luma": None if _ae_luma["y"] is None else round(_ae_luma["y"], 1),
        "target": _AE_TARGET,
        "again_max": _AE_AGAIN_MAX,
        "dgain_max": _AE_DGAIN_MAX,
        "lines_max": _ae_lines_max(),
    }
    shared["ae_eyes"] = {
        "cam0": dict(snap["right"], exposure_us=int(round(snap["right"].get("lines", 0) * _ae_line_s * 1e6))),
        "cam1": dict(snap["left"], exposure_us=int(round(snap["left"].get("lines", 0) * _ae_line_s * 1e6))),
    }
    raw = json.dumps(snap).encode()
    with lock:
        latest["ae"] = raw


def _ae_loop() -> None:
    tick = 0
    while True:
        with _ae_guard:
            manual = None if _ae_manual is None else dict(_ae_manual)
        if manual is None and not shared.get("rec_on"):
            _ae_step()
        # Rewrite every 2 s in case rkaiq or a stream restart put the driver's values back.
        if tick % 8 == 0 and shared.get("trig_on"):
            _vts_keep()
        _ae_apply(manual or dict(_ae_auto), force=(tick % 8 == 0))
        if tick % 2 == 0:
            _ae_publish()
        tick += 1
        time.sleep(0.25)


_AE_LIGHT_FILE = "/userdata/ego-light.conf"
_AE_FREQ_50 = "ae_antiFlicker_50hz_freq"
_AE_FREQ_60 = "ae_antiFlicker_60hz_freq"
_AE_FREQS = (_AE_FREQ_50, _AE_FREQ_60, "ae_antiFlicker_auto_freq")
_AE_IQ_PATHS = (
    "/userdata/iqfiles/sc233hgs_camevision-sc233hgs_default.json",
    "/etc/iqfiles/sc233hgs_camevision-sc233hgs_default.json",
    "/oem/usr/share/iqfiles/sc233hgs_camevision-sc233hgs_default.json",
)
_ae_light = "50"


def _ae_light_save() -> None:
    rows = ["light=%s" % _ae_light]
    manual = _ae_manual
    if manual:
        for key in ("lines", "again", "dgain"):
            if manual.get(key) is not None:
                rows.append("%s=%s" % (key, manual[key]))
        if manual.get("lines") is not None:
            total = float(manual.get("again") or 1.0) * float(manual.get("dgain") or 1.0)
            rows.append("gain=%.2f" % total)
            rows.append("iso=%d" % int(round(total * _AE_ISO_PER_X)))
    tmp = _AE_LIGHT_FILE + ".tmp"
    with open(tmp, "w", encoding="utf-8") as handle:
        handle.write("\n".join(rows) + "\n")
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(tmp, _AE_LIGHT_FILE)


def _ae_total_split(total: float) -> tuple:
    """A total gain -> analog first, then digital."""
    total = max(1.0, float(total))
    again = min(_AE_AGAIN_MAX, total)
    return again, max(1.0, min(_AE_DGAIN_MAX, total / again))


def _ae_light_load() -> None:
    global _ae_light, _ae_manual
    try:
        text = open(_AE_LIGHT_FILE, encoding="utf-8").read()
    except OSError:
        return
    vals = {}
    for line in text.splitlines():
        if "=" not in line:
            continue
        key, val = line.split("=", 1)
        vals[key.strip()] = val.strip()
    if vals.get("light") in ("50", "60"):
        _ae_light = vals["light"]
    try:
        if "lines" not in vals:
            return
        manual = {"lines": int(float(vals["lines"])), "again": 1.0, "dgain": 1.0}
        if "again" in vals or "dgain" in vals:
            manual["again"] = float(vals.get("again") or 1.0)
            manual["dgain"] = float(vals.get("dgain") or 1.0)
        elif "gain" in vals:
            # Release 1.3 saved gain and ISO as two multipliers of one total gain.
            total = float(vals["gain"]) * float(vals.get("iso") or 100.0) / 100.0
            manual["again"], manual["dgain"] = _ae_total_split(total)
        _ae_manual = manual
    except ValueError:
        pass


def _iq_paths() -> list:
    paths = list(_AE_IQ_PATHS)
    extra = "/userdata/iqfiles-all/sc233hgs_camevision-sc233hgs_default.json"
    if extra not in paths:
        paths.append(extra)
    return paths


def _iq_update(fps: int | None = None, light: str | None = None) -> bool:
    """Write the saved frame rate and mains frequency into every IQ copy."""
    token = None
    if light in ("50", "60"):
        token = _AE_FREQ_60 if light == "60" else _AE_FREQ_50
    changed = False
    for path in _iq_paths():
        if not os.path.isfile(path):
            continue
        try:
            data = json.load(open(path, encoding="utf-8"))
        except (OSError, ValueError):
            continue
        file_changed = False
        for scene in data.get("main_scene") or []:
            try:
                comm = scene["sub_scene"][0]["scene_isp35"]["ae_calib"]["commCtrl"]
            except (KeyError, IndexError, TypeError):
                continue
            if fps is not None:
                frm = comm.setdefault("frmRate", {})
                want = int(fps)
                if int(frm.get("sw_aeT_frmRate_val") or 0) != want or frm.get("sw_aeT_frmRate_mode") != "ae_frmRate_fix_mode":
                    frm["sw_aeT_frmRate_mode"] = "ae_frmRate_fix_mode"
                    frm["sw_aeT_frmRate_val"] = want
                    file_changed = True
            if token:
                flick = comm.setdefault("antiFlicker", {})
                if flick.get("sw_aeT_antiFlicker_freq") != token or int(flick.get("sw_aeT_antiFlicker_en") or 0) != 1:
                    flick["sw_aeT_antiFlicker_en"] = 1
                    flick["sw_aeT_antiFlicker_freq"] = token
                    file_changed = True
        if not file_changed:
            continue
        try:
            _ae_iq_write(path, json.dumps(data, separators=(",", ":")))
            changed = True
        except OSError:
            subprocess.call(["mount", "-o", "remount,rw", "/oem"])
            try:
                _ae_iq_write(path, json.dumps(data, separators=(",", ":")))
                changed = True
            except OSError:
                pass
    return changed


def _ae_iq_write(path: str, text: str) -> None:
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as handle:
        handle.write(text)
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(tmp, path)


def _ae_3a_restart() -> None:
    subprocess.call("killall rkaiq_3A_server rkaiq_tool_server 2>/dev/null || true", shell=True)
    time.sleep(1)
    subprocess.Popen(
        ["setsid", "/oem/usr/bin/rkaiq_3A_server", "--silent"],
        stdin=subprocess.DEVNULL,
        stdout=open("/userdata/rkaiq.log", "ab"),
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    for _ in range(20):
        time.sleep(1)
        try:
            stat = open("/proc/rkisp-vir0", encoding="utf-8", errors="replace").read()
        except OSError:
            continue
        if "AWBGAIN    ON" in stat:
            return


def _ae_schedule_restart() -> None:
    script = """#!/bin/sh
LOCK=/tmp/ego-light-restart.lock
if ! mkdir "$LOCK" 2>/dev/null; then
 exit 0
fi
trap 'rmdir "$LOCK" 2>/dev/null' EXIT
sleep 0.6
ps | grep ego_stereo.py | grep -v grep | awk '{print $1}' | while read p; do kill "$p"; done
killall v4l2-ctl 2>/dev/null || true
sleep 1
killall rkaiq_3A_server rkaiq_tool_server 2>/dev/null || true
sleep 1
python3 - << 'PY'
import json, subprocess
try:
    fps = int(json.load(open("/userdata/camevision/viewer.json")).get("fps") or 30)
except Exception:
    fps = 30
fps = 60 if fps >= 50 else fps
link = 1 if fps >= 50 else 0
vts = int(round(216000000 / (2250.0 * max(1, fps))))
vblank = 400 if fps >= 50 else max(2000, vts - 1200)
def ctl(args):
    try:
        subprocess.run(args, timeout=2, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except Exception:
        pass
for sub in ("/dev/v4l-subdev10", "/dev/v4l-subdev5"):
    ctl(["v4l2-ctl", "-d", sub, "--set-ctrl", "link_frequency=%d" % link])
    ctl(["v4l2-ctl", "-d", sub, "--set-subdev-fps", "pad=0,fps=%d" % fps])
    ctl(["v4l2-ctl", "-d", sub, "--set-ctrl", "vertical_blanking=%d" % vblank])
    ctl(["v4l2-ctl", "-d", sub, "--set-ctrl", "horizontal_flip=1,vertical_flip=1"])
PY
setsid /oem/usr/bin/rkaiq_3A_server --silent </dev/null >/userdata/rkaiq.log 2>&1 &
n=0
while [ $n -lt 20 ]; do
 if grep -q 'AWBGAIN    ON' /proc/rkisp-vir0 2>/dev/null; then
  break
 fi
 n=$((n + 1))
 sleep 1
done
setsid /usr/bin/python3 /userdata/ego_stereo.py </dev/null >/userdata/ego-stereo.log 2>&1 &
"""
    path = "/tmp/ego-light-restart.sh"
    with open(path, "w", encoding="utf-8", newline="\n") as handle:
        handle.write(script)
    os.chmod(path, 0o755)
    subprocess.Popen(
        ["/bin/sh", path],
        stdin=subprocess.DEVNULL,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )


def _ae_light_boot() -> None:
    _ae_light_load()
    _ae_apply(_ae_manual or dict(_ae_auto), force=True)
    token_light = "60" if _ae_light == "60" else "50"
    _iq_update(light=token_light)


_OX_BUSES = (3, 6)  # bus 3 is CAM0 / right, bus 6 is CAM1 / left
_OX_LINE_S = 7.0e-6
_OX_AGAIN_MAX = 15.5
_OX_DGAIN_MAX = 15.5
_ox_ae = {
    "lines": 0x0800,
    "again": 1.0,
    "dgain": 1.0,
    "manual": False,
    "light": "50",
    "hdr": False,
}
_ox_ae_lock = threading.Lock()


def _ox_i2c(bus: int, reg: int, val: int | None = None) -> int:
    fd = os.open("/dev/i2c-%d" % bus, os.O_RDWR)
    try:
        fcntl.ioctl(fd, 0x0706, 0x36)
        if val is None:
            os.write(fd, bytes(((reg >> 8) & 0xFF, reg & 0xFF)))
            return os.read(fd, 1)[0]
        os.write(fd, bytes(((reg >> 8) & 0xFF, reg & 0xFF, val & 0xFF)))
        return val & 0xFF
    finally:
        os.close(fd)


def _ox_put(bus: int, reg: int, val: int) -> None:
    """Write once and confirm once. A streaming sensor often reads back the
    value from the previous frame, and repeating the write tears that frame."""
    val &= 0xFF
    last = "none"
    for _ in range(2):
        try:
            _ox_i2c(bus, reg, val)
        except OSError as exc:
            last = str(exc)
            time.sleep(0.002)
            continue
        time.sleep(0.002)
        try:
            got = _ox_i2c(bus, reg)
        except OSError as exc:
            last = str(exc)
            continue
        if got == val:
            return
        last = "%02x" % got
    print("ox i2c%d 0x%04x want %02x got %s" % (bus, reg, val, last), flush=True)


def _ox_gain_bytes(real: float, limit: float) -> tuple[int, int]:
    real = max(1.0, min(limit, float(real)))
    whole = int(real)
    frac = int(round((real - whole) * 16.0))
    if frac >= 16:
        whole += 1
        frac = 0
    if whole > 15:
        whole, frac = 15, 15
    return whole & 0x1F, (frac & 0x0F) << 4


def _ox_gain_real(hi: int, lo: int) -> float:
    return float(hi & 0x1F) + ((lo >> 4) & 0x0F) / 16.0


def _ox_lines_max() -> int:
    fps = int(CFG.get("fps") or 10)
    if fps >= 30:
        frame_s = 1.0 / 30.0
    elif fps >= 20:
        frame_s = 1.0 / 20.0
    else:
        frame_s = 1.0 / 10.0
    return max(16, int((frame_s - 0.002) / _OX_LINE_S))


def _ox_flicker_step() -> int:
    step_s = 0.01 if _ox_ae.get("light") != "60" else (1.0 / 120.0)
    return max(1, int(round(step_s / _OX_LINE_S)))


def _ox_snap_lines(lines: int) -> int:
    step = _ox_flicker_step()
    lines = max(step, min(_ox_lines_max(), int(lines)))
    snapped = max(step, int(round(lines / step)) * step)
    return min(_ox_lines_max(), snapped)


def _ox_hold_sync() -> None:
    """The loaded module leaves the frame at the 68 fps table (VTS 0x0850)
    and 0x3823 with the stall bit set. The 20 Hz pulse then cuts the frame
    in half, so the picture flickers and the meter reads about half.
    A long VTS makes the pulse the frame clock. 0x3823 bit5 follows the
    pulse and bit4 must stay clear."""
    for bus in _OX_BUSES:
        try:
            sync = _ox_i2c(bus, 0x3823)
            vts = (_ox_i2c(bus, 0x380E) << 8) | _ox_i2c(bus, 0x380F)
        except OSError:
            continue
        if sync != 0x20:
            _ox_put(bus, 0x3823, 0x20)
        if vts != 0x4000:
            _ox_put(bus, 0x380E, 0x40)
            _ox_put(bus, 0x380F, 0x00)


def _ox_apply_locked() -> None:
    lines = _ox_snap_lines(_ox_ae["lines"])
    _ox_ae["lines"] = lines
    ag_h, ag_l = _ox_gain_bytes(_ox_ae["again"], _OX_AGAIN_MAX)
    dg_h, dg_l = _ox_gain_bytes(_ox_ae["dgain"], _OX_DGAIN_MAX)
    _ox_ae["again"] = _ox_gain_real(ag_h, ag_l)
    _ox_ae["dgain"] = _ox_gain_real(dg_h, dg_l)
    for bus in _OX_BUSES:
        _ox_put(bus, 0x3501, (lines >> 8) & 0xFF)
        _ox_put(bus, 0x3502, lines & 0xFF)
        _ox_put(bus, 0x3508, ag_h)
        _ox_put(bus, 0x3509, ag_l)
        _ox_put(bus, 0x350A, dg_h)
        _ox_put(bus, 0x350B, dg_l)
    _ox_hold_sync()


def _ox_word(bus: int, hi: int, lo: int) -> int | None:
    """Read a 16-bit sensor register twice. A split read comes back as
    0x0095 or 0x0500 and the page slider jumps even though the frame did not."""
    a = (_ox_i2c(bus, hi) << 8) | _ox_i2c(bus, lo)
    b = (_ox_i2c(bus, hi) << 8) | _ox_i2c(bus, lo)
    if a != b:
        return None
    return a


def _ox_eye(bus: int) -> dict:
    try:
        lines = _ox_word(bus, 0x3501, 0x3502)
        ag = _ox_word(bus, 0x3508, 0x3509)
        dg = _ox_word(bus, 0x350A, 0x350B)
        if lines is None or ag is None or dg is None:
            raise OSError("split read")
        again = _ox_gain_real((ag >> 8) & 0xFF, ag & 0xFF)
        dgain = _ox_gain_real((dg >> 8) & 0xFF, dg & 0xFF)
    except OSError:
        lines = int(_ox_ae["lines"])
        again = float(_ox_ae["again"])
        dgain = float(_ox_ae["dgain"])
    if again < 1.0:
        again = 1.0
    if dgain < 1.0:
        dgain = 1.0
    ms = lines * _OX_LINE_S * 1000.0
    return {
        "lines": lines,
        "ms": round(ms, 2),
        "again": round(again, 3),
        "dgain": round(dgain, 3),
        "iso": int(round(again * dgain * 50.0)),
    }


def _ox_ae_publish() -> None:
    with _ox_ae_lock:
        left = _ox_eye(6)
        right = _ox_eye(3)
        light = _ox_ae["light"]
        manual = _ox_ae["manual"]
        hdr = 1 if _ox_ae["hdr"] else 0
    snap = {
        "left": left,
        "right": right,
        "manual": 1 if manual else 0,
        "light": light,
        "again_max": _OX_AGAIN_MAX,
        "dgain_max": _OX_DGAIN_MAX,
        "lines_max": _ox_lines_max(),
        "hdr": hdr,
    }
    raw = json.dumps(snap).encode()
    with lock:
        latest["ae"] = raw


def _ox_ae_from_body(body: bytes) -> None:
    form = {}
    for bit in body.split(b"&"):
        if b"=" not in bit:
            continue
        key, val = bit.split(b"=", 1)
        form[key.decode("ascii", "replace")] = val.decode("ascii", "replace")
    with _ox_ae_lock:
        if form.get("auto") == "1":
            _ox_ae["manual"] = False
        elif form.get("light") in ("50", "60"):
            _ox_ae["light"] = form["light"]
            _ox_ae["lines"] = _ox_snap_lines(_ox_ae["lines"])
        else:
            try:
                if "exposure_ms" in form:
                    _ox_ae["lines"] = int(round(float(form["exposure_ms"]) / 1000.0 / _OX_LINE_S))
                    _ox_ae["manual"] = True
                if "again" in form:
                    _ox_ae["again"] = float(form["again"])
                    _ox_ae["manual"] = True
                if "dgain" in form:
                    _ox_ae["dgain"] = float(form["dgain"])
                    _ox_ae["manual"] = True
            except ValueError:
                pass
        _ox_apply_locked()
        light = _ox_ae["light"]
    try:
        global _ae_light, _ae_manual
        _ae_light = light
        _ae_manual = {"lines": _ox_ae["lines"], "again": _ox_ae["again"], "dgain": _ox_ae["dgain"]} if _ox_ae["manual"] else None
        _ae_light_save()
    except OSError:
        pass


def _ox_hdr(on: bool) -> None:
    with _ox_ae_lock:
        _ox_ae["hdr"] = bool(on)
    try:
        open("/tmp/ox-hdr", "w").write("1\n" if on else "0\n")
    except OSError as exc:
        print("ox hdr %s" % exc, flush=True)
    _ox_ae_publish()


def _ox_ymean(name: str) -> float | None:
    try:
        return float(open("/tmp/ox-y-%s" % name).read())
    except (OSError, ValueError):
        return None


def _ox_ae_loop() -> None:
    outside = 0
    while True:
        time.sleep(0.4)
        _ox_hold_sync()
        y0, y1 = _ox_ymean("cam0"), _ox_ymean("cam1")
        samples = [y for y in (y0, y1) if y is not None]
        if not samples:
            _ox_ae_publish()
            continue
        # A torn frame reads about half of the other eye. One of those
        # was pulling the average under the floor and the loop then
        # doubled the exposure, which is the flicker.
        if len(samples) == 2 and min(samples) < max(samples) * 0.75:
            y = max(samples)
        else:
            y = sum(samples) / len(samples)
        with _ox_ae_lock:
            if _ox_ae["manual"]:
                outside = 0
            else:
                step = _ox_flicker_step()
                before = (_ox_ae["lines"], round(_ox_ae["again"], 3), round(_ox_ae["dgain"], 3))
                if 80 <= y <= 150:
                    outside = 0
                else:
                    outside += 1
                # Four reads is about 1.6 s. A single dark frame must not move.
                if outside >= 4:
                    outside = 0
                    if y > 150:
                        if _ox_ae["dgain"] > 1.05:
                            _ox_ae["dgain"] = max(1.0, _ox_ae["dgain"] - 0.25)
                        elif _ox_ae["again"] > 1.05:
                            _ox_ae["again"] = max(1.0, _ox_ae["again"] - 0.25)
                        elif _ox_ae["lines"] > step:
                            _ox_ae["lines"] = max(step, _ox_ae["lines"] - step)
                    elif y < 80:
                        # Gain moves by a quarter. A flicker step doubles the light.
                        if _ox_ae["again"] < _OX_AGAIN_MAX:
                            _ox_ae["again"] = min(_OX_AGAIN_MAX, _ox_ae["again"] + 0.25)
                        elif _ox_ae["dgain"] < _OX_DGAIN_MAX:
                            _ox_ae["dgain"] = min(_OX_DGAIN_MAX, _ox_ae["dgain"] + 0.25)
                        elif _ox_ae["lines"] + step <= _ox_lines_max():
                            _ox_ae["lines"] = _ox_ae["lines"] + step
                after = (_ox_ae["lines"], round(_ox_ae["again"], 3), round(_ox_ae["dgain"], 3))
                if after != before:
                    _ox_apply_locked()
        _ox_ae_publish()


def _ae_from_body(body: bytes) -> bool:
    """POST /ae. auto=1, light=50|60, exposure_ms, again, dgain.
    gain (a total gain) and iso (total gain x 50) are still accepted from older clients."""
    global _ae_manual, _ae_req, _ae_light
    form = {}
    for bit in body.split(b"&"):
        if b"=" not in bit:
            continue
        key, val = bit.split(b"=", 1)
        form[key.decode("ascii", "replace")] = val.decode("ascii", "replace")
    freq = None
    with _ae_guard:
        _ae_req += 1
        manual = None if _ae_manual is None else dict(_ae_manual)
        if form.get("auto") == "1":
            manual = None
        elif form.get("light") in ("50", "60"):
            _ae_light = form["light"]
            freq = _AE_FREQ_60 if _ae_light == "60" else _AE_FREQ_50
            if manual:
                manual["lines"] = _ae_flicker_snap(manual["lines"])
        elif any(k in form for k in ("exposure_ms", "again", "dgain", "gain", "iso")):
            if manual is None:
                manual = dict(_ae_auto)
            try:
                if "exposure_ms" in form:
                    lines = int(round(float(form["exposure_ms"]) / 1000.0 / _ae_line_s))
                    manual["lines"] = _ae_flicker_snap(lines)
                if "again" in form:
                    manual["again"] = max(1.0, min(_AE_AGAIN_MAX, float(form["again"])))
                if "dgain" in form:
                    manual["dgain"] = max(1.0, min(_AE_DGAIN_MAX, float(form["dgain"])))
                if "gain" in form:
                    manual["again"], manual["dgain"] = _ae_total_split(float(form["gain"]))
                if "iso" in form:
                    manual["again"], manual["dgain"] = _ae_total_split(float(form["iso"]) / _AE_ISO_PER_X)
            except ValueError:
                pass
        _ae_manual = manual
        try:
            _ae_light_save()
        except OSError:
            pass
        want = dict(manual) if manual else dict(_ae_auto)
    _ae_apply(want, force=True)
    if freq:
        light = "60" if freq == _AE_FREQ_60 else "50"
        CFG["light"] = light
        try:
            _cfg_save()
        except OSError:
            pass
        _iq_update(light=light)
    _ae_publish()
    return False


CFG_PATH = "/userdata/camevision/viewer.json"
AR_CAMERA = None
CFG = {
    "fps": 30,
    "res": "1920x1200",
    "rotate": 180,
    "swap": False,
    "imu_hz": 480,
    "view": "cameras",
    "lang": "en",
    "hdr": False,
    "depth_fps": 20,
    "depth_color": "jet",
    "depth_acc": "fast",
    "depth_res": "1920x1200",
    "depth_warn": True,
    "depth_rtsp": False,
    "wifi_ssid": "",
    "wifi_psk": "",
    "ble_on": False,
    "ble_name": "CameVision",
}


_HDR_MAX = 256.0


def _hdr_sync(restart: bool) -> None:
    on = bool(CFG.get("hdr"))
    mode = "ae_expRatio_fix_mode" if on else "ae_expRatio_auto_mode"
    m2s = [ _HDR_MAX ] * 6 if on else [4.0] * 6
    l2m = [ _HDR_MAX ] * 6 if on else [4.0] * 6
    l2m_off = [32.0, 32.0, 30.0, 28.0, 26.0, 24.0]
    m2s_max = [ _HDR_MAX ] * 6 if on else [64.0] * 6
    l2m_max = [ _HDR_MAX ] * 6 if on else l2m_off
    changed = False
    for path in _AE_IQ_PATHS:
        if not os.path.isfile(path):
            continue
        try:
            data = json.load(open(path, encoding="utf-8"))
        except (OSError, ValueError):
            continue
        file_changed = False
        hdr = data.setdefault("sensor_calib", {}).setdefault("CISHdrSet", {})
        want = 1 if on else 0
        if int(hdr.get("hdr_en") or 0) != want:
            hdr["hdr_en"] = want
            file_changed = True
        try:
            ctrl = data["main_scene"][0]["sub_scene"][0]["scene_isp35"]["ae_calib"]["hdrAeCtrl"]["expRatioCtrl"]
        except (KeyError, IndexError, TypeError):
            ctrl = None
        if isinstance(ctrl, dict):
            if ctrl.get("sw_aeT_expRatio_mode") != mode:
                ctrl["sw_aeT_expRatio_mode"] = mode
                file_changed = True
            exp = ctrl.setdefault("expRatio", {})

            def _dots(value) -> list:
                try:
                    return [float(item) for item in value]
                except (TypeError, ValueError):
                    return []

            if _dots(exp.get("sw_aeT_m2sRatioFix_dot")) != m2s or _dots(exp.get("sw_aeT_l2mRatioFix_dot")) != l2m or _dots(exp.get("sw_aeT_m2sRatioMax_dot")) != m2s_max or _dots(exp.get("sw_aeT_l2mRatioMax_dot")) != l2m_max:
                exp["sw_aeT_m2sRatioFix_dot"] = m2s
                exp["sw_aeT_l2mRatioFix_dot"] = l2m
                exp["sw_aeT_m2sRatioMax_dot"] = m2s_max
                exp["sw_aeT_l2mRatioMax_dot"] = l2m_max
                file_changed = True
        if file_changed:
            _ae_iq_write(path, json.dumps(data, ensure_ascii=False, separators=(",", ":")))
            changed = True
    if changed and restart:
        _ae_schedule_restart()


def _cfg_load() -> None:
    global _ae_light
    try:
        with open(CFG_PATH, encoding="utf-8") as handle:
            data = json.load(handle)
        if isinstance(data, dict):
            CFG.update(data)
    except (OSError, ValueError):
        pass
    fps = int(CFG.get("fps") or 30)
    if fps not in (15, 24, 30, 60):
        fps = 30
    imu = int(CFG.get("imu_hz") or 480)
    if imu not in (120, 240, 480):
        imu = 480
    CFG["fps"] = fps
    CFG["imu_hz"] = imu
    if str(CFG.get("res") or "") not in ("1920x1200", "1280x800", "960x600"):
        CFG["res"] = "1920x1200"
    rot = CFG.get("rotate")
    try:
        rot = int(rot)
    except (TypeError, ValueError):
        rot = 180
    if rot == 360:
        rot = 0
    if rot not in (0, 90, 180, 270):
        rot = 180
    CFG["rotate"] = rot
    shared["rotate"] = rot
    CFG["swap"] = bool(CFG.get("swap"))
    CFG["view"] = "depth" if CFG.get("view") == "depth" else "cameras"
    CFG["lang"] = "zh" if CFG.get("lang") == "zh" else "en"
    CFG["hdr"] = bool(CFG.get("hdr"))
    CFG.pop("hdr_db", None)
    depth_fps = int(CFG.get("depth_fps") or 20)
    if depth_fps not in (10, 15, 20):
        depth_fps = 20
    CFG["depth_fps"] = depth_fps
    if str(CFG.get("depth_color") or "") not in ("jet", "gray", "heat", "white"):
        CFG["depth_color"] = "jet"
    if str(CFG.get("depth_acc") or "") not in ("fast", "mid", "fine"):
        CFG["depth_acc"] = "fast"
    if str(CFG.get("depth_res") or "") not in (
        "1920x1200", "1280x800", "960x600", "1296x972", "864x648", "648x486",
    ):
        CFG["depth_res"] = "1920x1200"
    CFG["depth_warn"] = bool(CFG.get("depth_warn", True))
    shared["view"] = CFG["view"]
    shared["depth_cap"] = depth_fps
    shared["depth_color"] = CFG["depth_color"]
    shared["depth_acc"] = CFG["depth_acc"]
    shared["depth_res"] = CFG["depth_res"]
    shared["cap_fps"] = fps
    shared["res"] = CFG["res"]
    _cfg_save()
    if AR_CAMERA is not None:
        return
    _hdr_sync(restart=False)
    light = "60" if _ae_light == "60" else "50"
    if CFG.get("light") in ("50", "60"):
        light = str(CFG["light"])
        _ae_light = light
    _iq_update(fps=fps, light=light)
    _cfg_apply_device(wifi=bool(CFG.get("wifi_ssid")), imu=False, ble=True)
    if CAM_SYNC is not None:
        try:
            CAM_SYNC.set_fps(float(fps))
        except Exception:
            pass


def _cfg_save() -> None:
    try:
        os.makedirs("/userdata/camevision", exist_ok=True)
        tmp = CFG_PATH + ".tmp"
        with open(tmp, "w", encoding="utf-8") as handle:
            json.dump(CFG, handle)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp, CFG_PATH)
    except OSError as exc:
        print("cfg save", exc, flush=True)


def _wifi_ip() -> str:
    try:
        out = subprocess.check_output(
            ["ip", "-4", "-o", "addr", "show", "dev", "wlan0"],
            timeout=1,
            stderr=subprocess.DEVNULL,
        )
    except (OSError, subprocess.SubprocessError):
        return ""
    for bit in out.decode("utf-8", "replace").split():
        if bit.count(".") == 3 and bit[0].isdigit():
            return bit.split("/", 1)[0]
    return ""


_rtsp_stop = threading.Event()
_rtsp_thread = None


def _rtsp_sync() -> None:
    global _rtsp_thread, _rtsp_stop
    if CFG.get("depth_rtsp"):
        shared["depth_rtsp"] = True
        if _rtsp_thread is not None and _rtsp_thread.is_alive() and not _rtsp_stop.is_set():
            return
        _rtsp_stop = threading.Event()
        import ego_depth_rtsp
        _rtsp_thread = threading.Thread(
            target=ego_depth_rtsp.serve,
            args=(shared, latest, lock, _rtsp_stop),
            daemon=True,
        )
        _rtsp_thread.start()
        return
    _rtsp_stop.set()
    shared["depth_rtsp"] = False


def _cfg_public() -> dict:
    if AR_CAMERA is not None:
        sensor = {"sensor": "AR0235", "hdr_mode": "bracket-still", "record_supported": REC is not None}
    else:
        sensor = {}
    return {
        **sensor,
        "fps": CFG.get("fps"),
        "res": CFG.get("res"),
        "rotate": CFG.get("rotate"),
        "swap": bool(CFG.get("swap")),
        "imu_hz": CFG.get("imu_hz"),
        "view": CFG.get("view"),
        "lang": CFG.get("lang") or "en",
        "hdr": bool(CFG.get("hdr")),
        "depth_fps": CFG.get("depth_fps") or 20,
        "depth_color": CFG.get("depth_color") or "jet",
        "depth_acc": CFG.get("depth_acc") or "fast",
        "depth_res": CFG.get("depth_res") or "1920x1200",
        "depth_warn": bool(CFG.get("depth_warn", True)),
        "depth_rtsp": bool(CFG.get("depth_rtsp")),
        "wifi_ip": _wifi_ip(),
        "wifi_ssid": CFG.get("wifi_ssid") or "",
        "ble_on": bool(CFG.get("ble_on")),
        "ble_name": CFG.get("ble_name") or "CameVision",
        "light": AR_CAMERA.light if AR_CAMERA is not None else (CFG.get("light") or "50"),
    }


def _cfg_form(body: bytes) -> dict:
    form = {}
    for bit in body.split(b"&"):
        if b"=" not in bit:
            continue
        key, val = bit.split(b"=", 1)
        form[unquote_plus(key.decode("ascii", "replace"))] = unquote_plus(
            val.decode("utf-8", "replace")
        )
    return form


def _sensor_pose() -> None:
    """Keep the sensor turned the way this camera is mounted. A stream restart
    puts the flips back to the chip default and the picture stands on its head."""
    for sub in ("/dev/v4l-subdev10", "/dev/v4l-subdev5"):
        if not os.path.exists(sub):
            continue
        subprocess.call(
            ["v4l2-ctl", "-d", sub, "--set-ctrl", "horizontal_flip=1,vertical_flip=1"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )


def _sensor_rate(fps: int) -> None:
    link = 1 if int(fps) >= 50 else 0
    vts = int(round(216_000_000 / (2250.0 * float(fps))))
    vblank = 400 if int(fps) >= 50 else max(2000, vts - CAM_H)
    for sub in ("/dev/v4l-subdev10", "/dev/v4l-subdev5"):
        for args in (
            ["v4l2-ctl", "-d", sub, "--set-ctrl", "link_frequency=%d" % link],
            ["v4l2-ctl", "-d", sub, "--set-subdev-fps", "pad=0,fps=%d" % int(fps)],
            ["v4l2-ctl", "-d", sub, "--set-ctrl", "vertical_blanking=%d" % vblank],
            ["v4l2-ctl", "-d", sub, "--set-ctrl", "horizontal_flip=1,vertical_flip=1"],
        ):
            try:
                subprocess.run(args, timeout=3, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except (OSError, subprocess.TimeoutExpired):
                pass
    if CAM_SYNC is not None:
        try:
            CAM_SYNC.set_fps(float(fps))
        except Exception:
            pass


def _apply_fps(fps: int) -> None:
    """Stop both cameras, then let the next open apply this rate and nothing else."""
    global _rate_ready, _rate_fps
    shared["cap_fps"] = int(fps)
    shared["fps_setup"] = True
    try:
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            if shared.get("grab_down_cam0") and shared.get("grab_down_cam1"):
                break
            time.sleep(0.05)
        with _rate_lock:
            _rate_ready = False
            _rate_fps = None
    finally:
        shared["fps_setup"] = False


def _cfg_apply(form: dict) -> None:
    if AR_CAMERA is not None:
        allowed = {"rotate", "swap", "lang", "res", "fps", "imu_hz", "wifi_ssid", "wifi_psk", "ble_name", "ble_on",
                   "view", "depth_fps", "depth_color", "depth_acc", "depth_res", "depth_warn", "depth_rtsp"}
        if shared.get("rec_on") or shared.get("rec_saving"):
            allowed -= {"rotate", "swap", "res", "fps", "imu_hz"}
        form = {key: value for key, value in form.items() if key in allowed}
        if form.get("res") not in ("1920x1200", "1280x800", "960x600"):
            form.pop("res", None)
        if form.get("depth_res") not in ("1920x1200", "1280x800", "960x600"):
            form.pop("depth_res", None)
        if "fps" in form:
            fps = int(form.get("fps") or 30)
            if fps in (15, 24, 30, 60):
                AR_CAMERA.set_fps(fps)
                CFG["fps"] = fps
                shared["cap_fps"] = fps
                sync = shared.get("cam_sync")
                if sync is not None:
                    sync.set_fps(fps)
                    if hasattr(sync, "rearm"):
                        sync.rearm()
            form.pop("fps", None)
    wifi = False
    imu = False
    ble = False
    if _ox_board() and "hdr" in form:
        CFG["hdr"] = str(form.get("hdr")) == "1"
        _ox_hdr(CFG["hdr"])
    if "fps" in form:
        fps = int(form["fps"] or 30)
        if _ox_board() and fps in (10, 20, 30):
            CFG["fps"] = fps
            shared["cap_fps"] = fps
            fps, res, scale = _ox_rate_size(fps=fps)
            CFG["fps"] = fps
            shared["cap_fps"] = fps
            CFG["res"] = res
            shared["res"] = res
            try:
                open("/tmp/ox-fps", "w").write("%d\n" % fps)
                open("/tmp/ox-scale", "w").write("%d\n" % scale)
            except OSError:
                pass
        elif fps in (15, 24, 30, 60) and int(fps) != int(shared.get("cap_fps") or 0):
            CFG["fps"] = fps
            shared["cap_fps"] = fps
            threading.Thread(target=_apply_fps, args=(fps,), daemon=True).start()
        elif fps in (15, 24, 30, 60):
            CFG["fps"] = fps
            shared["cap_fps"] = fps
            if CAM_SYNC is not None:
                try:
                    CAM_SYNC.set_fps(float(fps))
                except Exception:
                    pass
            _iq_update(fps=fps)
    if "res" in form and form["res"] in ("1920x1200", "1280x800", "960x600", "2592x1944", "1296x972", "640x480"):
        CFG["res"] = form["res"]
        shared["res"] = form["res"]
        if _ox_board() and form["res"] in ("2592x1944", "1296x972", "640x480"):
            fps, res, scale = _ox_rate_size(res=form["res"])
            CFG["fps"] = fps
            CFG["res"] = res
            shared["cap_fps"] = fps
            shared["res"] = res
            try:
                open("/tmp/ox-fps", "w").write("%d\n" % fps)
                open("/tmp/ox-scale", "w").write("%d\n" % scale)
            except OSError:
                pass
    if "rotate" in form:
        try:
            rot = int(form["rotate"])
        except (TypeError, ValueError):
            rot = 180
        if rot == 360:
            rot = 0
        if rot in (0, 90, 180, 270):
            CFG["rotate"] = rot
            shared["rotate"] = rot
    if "swap" in form:
        CFG["swap"] = form.get("swap") == "1"
    if "imu_hz" in form:
        imu_hz = int(form["imu_hz"] or 480)
        if imu_hz in (120, 240, 480) and imu_hz != int(CFG.get("imu_hz") or 480):
            CFG["imu_hz"] = imu_hz
            imu = True
    if form.get("view") in ("cameras", "depth"):
        CFG["view"] = form["view"]
        shared["view"] = CFG["view"]
        if CFG["view"] != "depth":
            shared["bm_kind"] = ""
            shared["depth_fps"] = 0.0
            shared["heat_fps"] = 0.0
    if "depth_fps" in form:
        try:
            depth_fps = int(form.get("depth_fps") or 20)
        except ValueError:
            depth_fps = 20
        if _ox_board():
            depth_fps = 10
        if depth_fps in (10, 15, 20):
            CFG["depth_fps"] = depth_fps
            shared["depth_cap"] = depth_fps
            shared["_depth_next"] = 0.0
    if form.get("depth_color") in ("jet", "gray", "heat", "white"):
        CFG["depth_color"] = form["depth_color"]
        shared["depth_color"] = form["depth_color"]
    if form.get("depth_acc") in ("fast", "mid", "fine"):
        CFG["depth_acc"] = form["depth_acc"]
        shared["depth_acc"] = form["depth_acc"]
        shared["depth_order"] = None
        shared["_depth_align"] = None
        shared["_ox_align_until"] = 0.0
    if form.get("depth_res") in ("1920x1200", "1280x800", "960x600", "1296x972", "864x648", "648x486"):
        CFG["depth_res"] = form["depth_res"]
        shared["depth_res"] = form["depth_res"]
    if "depth_warn" in form:
        CFG["depth_warn"] = form.get("depth_warn") == "1"
    if "depth_rtsp" in form:
        CFG["depth_rtsp"] = form.get("depth_rtsp") == "1"
        _rtsp_sync()
    if form.get("lang") in ("en", "zh"):
        CFG["lang"] = form["lang"]
    hdr_changed = False
    if "hdr" in form:
        CFG["hdr"] = form.get("hdr") == "1"
        hdr_changed = True
    if "wifi_ssid" in form:
        CFG["wifi_ssid"] = form.get("wifi_ssid") or ""
        if "wifi_psk" in form:
            CFG["wifi_psk"] = form.get("wifi_psk") or ""
        wifi = True
    if "ble_name" in form:
        CFG["ble_name"] = form.get("ble_name") or "CameVision"
        ble = True
    if "ble_on" in form:
        CFG["ble_on"] = form.get("ble_on") == "1"
        ble = True
    _cfg_save()
    _cfg_apply_device(wifi=wifi, imu=imu, ble=ble)
    if hdr_changed:
        _hdr_sync(restart=False)


def _kill_named(script: str) -> None:
    try:
        out = subprocess.check_output(["ps"], timeout=2)
    except Exception:
        return
    text = out.decode("utf-8", "ignore") if isinstance(out, bytes) else str(out)
    for line in text.splitlines():
        if script not in line or "grep" in line:
            continue
        pid = line.split()[0] if line.split() else ""
        if pid.isdigit():
            subprocess.call(["kill", pid], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def _cfg_apply_device(wifi: bool = False, imu: bool = False, ble: bool = False) -> None:
    if wifi:
        ssid = str(CFG.get("wifi_ssid") or "")
        if ssid:
            psk = str(CFG.get("wifi_psk") or "").replace("\\", "\\\\").replace('"', '\\"')
            safe = ssid.replace("\\", "\\\\").replace('"', '\\"')
            text = (
                "ctrl_interface=/var/run/wpa_supplicant\nupdate_config=0\nap_scan=1\n\n"
                "network={\n\tssid=\"%s\"\n\tpsk=\"%s\"\n\tkey_mgmt=WPA-PSK\n\tproto=RSN\n\tpairwise=CCMP\n\tgroup=CCMP\n\tpriority=10\n\tscan_ssid=1\n}\n"
                % (safe, psk)
            )
        else:
            text = "ctrl_interface=/var/run/wpa_supplicant\nupdate_config=0\nap_scan=1\n"
        with open("/userdata/wpa_camevision.conf", "w", encoding="utf-8") as handle:
            handle.write(text)
        _kill_named("camevision-wifi.sh")
        _kill_named("wpa_supplicant")
        if ssid:
            subprocess.Popen(
                ["sh", "/userdata/camevision-wifi.sh"],
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
    if ble and os.path.isfile("/usr/bin/bluetoothctl"):
        name = str(CFG.get("ble_name") or "CameVision")
        if CFG.get("ble_on"):
            subprocess.call(["/usr/bin/bluetoothctl", "power", "on"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            subprocess.call(["/usr/bin/bluetoothctl", "system-alias", name], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        else:
            subprocess.call(["/usr/bin/bluetoothctl", "power", "off"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def _iw_text(text: str) -> str:
    raw = bytearray()
    i = 0
    while i < len(text):
        if text[i] == "\\" and i + 1 < len(text):
            if text[i + 1] == "x" and i + 3 < len(text):
                try:
                    raw.append(int(text[i + 2:i + 4], 16))
                    i += 4
                    continue
                except ValueError:
                    pass
            if text[i + 1] == "\\":
                raw.append(ord("\\"))
                i += 2
                continue
        ch = text[i]
        if ord(ch) < 256:
            raw.append(ord(ch))
        else:
            raw.extend(ch.encode("utf-8"))
        i += 1
    try:
        return raw.decode("utf-8")
    except UnicodeError:
        return raw.decode("latin-1")


def _wifi_scan_once() -> list:
    try:
        out = subprocess.check_output(
            ["/usr/sbin/iw", "dev", "wlan0", "scan"],
            stderr=subprocess.STDOUT,
            timeout=15,
        )
    except (OSError, subprocess.SubprocessError):
        return []
    best = {}
    ssid = ""
    signal = None

    def keep() -> None:
        if not ssid:
            return
        prev = best.get(ssid)
        if prev is None or (signal is not None and (prev is None or signal > prev)):
            best[ssid] = signal

    for raw in out.decode("utf-8", "replace").splitlines():
        line = raw.strip()
        if line.startswith("BSS "):
            keep()
            ssid = ""
            signal = None
        elif line.startswith("signal:"):
            try:
                signal = float(line.split()[1])
            except (IndexError, ValueError):
                signal = None
        elif line.startswith("SSID:"):
            ssid = _iw_text(line.split(":", 1)[1].strip())
    keep()
    rows = [
        {"ssid": name, "signal": None if sig is None else int(round(sig))}
        for name, sig in best.items()
    ]
    rows.sort(key=lambda row: row["signal"] if row["signal"] is not None else -999, reverse=True)
    return rows


def _wifi_scan() -> list:
    rows = _wifi_scan_once()
    if rows:
        return rows
    subprocess.call(
        ["/sbin/ip", "link", "set", "wlan0", "up"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    time.sleep(0.4)
    return _wifi_scan_once()


def handle(conn: socket.socket) -> None:
    try:
        try:
            os.sched_setaffinity(0, {0})
        except OSError:
            pass
        try:
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass
        method, path, query, body = _read_http(conn)
        if AR_CAMERA is not None:
            if path in (b"/ar0235/settings", b"/ar0235/hdr"):
                result = {"ok": True}
                if method == b"POST":
                    try:
                        if path == b"/ar0235/settings":
                            AR_CAMERA.update(_cfg_form(body))
                        else:
                            if shared.get("rec_on") or shared.get("rec_saving") or cal.get("running"):
                                raise RuntimeError("Stop recording or calibration before capturing an HDR still")
                            AR_CAMERA.request_hdr(int(CFG["rotate"]))
                    except (OSError, RuntimeError, TypeError, ValueError) as exc:
                        result.update(ok=False, err=str(exc))
                _send(conn, b"application/json", json.dumps({**AR_CAMERA.public(), **result}).encode())
                return
            if path in (b"/ar0235/hdr/0.jpg", b"/ar0235/hdr/1.jpg"):
                images = AR_CAMERA.hdr_images
                if images:
                    _send(conn, b"image/jpeg", images[int(path[-5:-4])])
                else:
                    conn.sendall(b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\n\r\n")
                return
            if path == b"/ae":
                result = {"ok": True}
                if method == b"POST":
                    try:
                        AR_CAMERA.update(_cfg_form(body))
                    except (OSError, RuntimeError, TypeError, ValueError, OverflowError) as exc:
                        result.update(ok=False, err=str(exc))
                _send(conn, b"application/json", json.dumps({**AR_CAMERA.ae_status(), **result}).encode())
                return
            if path in (b"/record/start", b"/record/local/start", b"/record/sd/start", b"/record/toggle", b"/cal/start", b"/focus/start") and (
                AR_CAMERA.hdr_state == "running" or (path in (b"/cal/start", b"/focus/start") and shared.get("rec_on"))
                or (path.startswith(b"/record/") and cal.get("running"))
            ):
                _send(conn, b"application/json", b'{"ok":0,"on":0,"err":"Stop the active HDR, calibration, or recording job first"}')
                return
        if path == b"/record/feed":
            rec = _OXREC if _ox_board() else shared.get("recorder")
            if rec is not None and rec.take_feed(conn):
                conn = None
                return
            _send(conn, b"application/json", b'{"ok":0}')
            return
        if path == b"/wifi":
            _send(conn, b"application/json", json.dumps(_wifi_scan(), ensure_ascii=False).encode())
            return
        if path == b"/cfg":
            if method == b"POST":
                _cfg_apply(_cfg_form(body))
            _send(conn, b"application/json", json.dumps(_cfg_public()).encode())
            return
        if path in (b"/record/phone/start", b"/record/phone/start-sd", b"/record/phone/stop"):
            if AR_CAMERA is not None or _ox_board():
                _send(conn, b"application/json", b'{"on":0,"err":"phone recording is not enabled on this sensor"}')
                return
            rec = shared.get("recorder")
            if rec is None:
                _send(conn, b"application/json", b'{"on":0,"err":"no recorder"}')
                return
            if path == b"/record/phone/stop":
                result = rec.stop()
            elif path == b"/record/phone/start-sd":
                result = rec.start(phone=True, phone_root="/mnt/sdcard/My Recordings")
            else:
                result = rec.start(phone=True, phone_root="")
            _send(conn, b"application/json", json.dumps(result).encode())
            return
        if path in (b"/record", b"/record/stat"):
            rec = _OXREC if _ox_board() else shared.get("recorder")
            body = rec.status() if rec is not None else {"on": 0, "err": "no recorder"}
            _send(conn, b"application/json", json.dumps(body).encode())
            return
        if path in (b"/record/toggle", b"/record/start", b"/record/stop",
                    b"/record/local/start", b"/record/local/stop",
                    b"/record/sd/start"):
            if _ox_board():
                if path == b"/record/sd/start":
                    if os.path.ismount("/mnt/sdcard"):
                        result = {"on": 0, "err": "microSD record is not on this sensor", "storage": "sd", "session_id": ""}
                    else:
                        result = {"on": 0, "err": "microSD is not mounted", "storage": "sd", "session_id": ""}
                elif path in (b"/record/start", b"/record/local/start") or (
                    path == b"/record/toggle" and not _OXREC.active
                ):
                    result = _OXREC.start()
                else:
                    result = _OXREC.stop()
                _send(conn, b"application/json", json.dumps(result).encode())
                return
            rec = shared.get("recorder")
            if rec is None:
                _send(conn, b"application/json", b'{"on":0,"err":"no recorder"}')
                return
            if path == b"/record/sd/start":
                if not os.path.ismount("/mnt/sdcard"):
                    result = {"on": 0, "err": "microSD is not mounted", "storage": "sd", "session_id": ""}
                else:
                    result = rec.start(local=True, phone_root="/mnt/sdcard/recordings")
            elif path == b"/record/local/start":
                result = rec.start(local=True)
            elif path == b"/record/start" or (path == b"/record/toggle" and not rec.active):
                result = rec.start()
            else:
                result = rec.stop()
            _send(conn, b"application/json", json.dumps(result).encode())
            return
        if path in (b"/phone/left.jpg", b"/phone/right.jpg", b"/phone/depth.jpg"):
            which = {b"/phone/left.jpg": "left", b"/phone/right.jpg": "right"}.get(path, "depth")
            try:
                jpg = phone_jpeg(which)
            except Exception:
                jpg = b""
            if not jpg:
                conn.sendall(b"HTTP/1.1 204 No Content\r\nContent-Length: 0\r\n\r\n")
            else:
                _send(conn, b"image/jpeg", jpg)
            return
        if path in (b"/", b"/index.html"):
            _send(conn, b"text/html; charset=utf-8", PAGE.encode("utf-8"))
            return
        if path in (b"/brand.png", b"/logo.png"):
            _send(conn, b"image/png", LOGO)
            return
        if path == b"/iso12233.png":
            if ISO_CHART:
                _send(conn, b"image/png", ISO_CHART)
            else:
                conn.sendall(b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\n\r\n")
            return
        if path == b"/focus/stat":
            shared["want_raw"] = time.monotonic()
            _send(conn, b"application/json", json.dumps(focus_meter().status()).encode())
            return
        if path == b"/focus/start":
            shared["want_raw"] = time.monotonic()
            _send(conn, b"application/json", json.dumps(focus_meter().start()).encode())
            return
        if path == b"/focus/stop":
            _send(conn, b"application/json", json.dumps(focus_meter().stop()).encode())
            return
        if path in (b"/cal", b"/cal/", b"/calib"):
            shared["want_raw"] = time.monotonic()
            _send(conn, b"text/html; charset=utf-8", CAL_PAGE)
            return
        if path == b"/health/usb":
            blob = getattr(handle, "usb_blob", None)
            if blob is None:
                blob = b"\x5a" * (2 * 1024 * 1024)
                handle.usb_blob = blob
            _send(conn, b"application/octet-stream", blob)
            return
        if path == b"/health":
            import ego_health
            part = b""
            for bit in query.split(b"&"):
                if bit.startswith(b"part="):
                    part = bit.split(b"=", 1)[1]
            if part == b"ledgo":
                ego_health.led_go()
                _send(conn, b"application/json", b'{"ok":true}')
                return
            if part:
                body = json.dumps(ego_health.run_part(part.decode("ascii", "replace"), shared, latest, lock)).encode()
            else:
                body = json.dumps(ego_health.run(shared, latest, lock)).encode()
            _send(conn, b"application/json", body)
            return
        if path == b"/ae":
            if _ox_board():
                if method == b"POST":
                    _ox_ae_from_body(body)
                _ox_ae_publish()
                with lock:
                    raw = latest.get("ae") or b'{"left":{},"right":{},"manual":0}'
                _send(conn, b"application/json", raw)
                return
            restart = _ae_from_body(body) if method == b"POST" else False
            with lock:
                raw = latest.get("ae") or b'{"left":{},"right":{},"manual":0}'
            if restart:
                try:
                    payload = json.loads(raw.decode())
                    payload["restart"] = 1
                    raw = json.dumps(payload).encode()
                except (ValueError, UnicodeError):
                    pass
            _send(conn, b"application/json", raw)
            return
        if path == b"/stat":
            with lock:
                stat = latest["stat"]
            _send(conn, b"application/json", stat)
            return
        if path == b"/imu":
            body = b"{}"
            try:
                s = socket.create_connection(("127.0.0.1", 8083), 0.2)
                s.sendall(b"GET / HTTP/1.0\r\nHost: x\r\n\r\n")
                buf = b""
                while True:
                    chunk = s.recv(4096)
                    if not chunk:
                        break
                    buf += chunk
                    if len(buf) > 65536:
                        break
                s.close()
                i = buf.find(b"\r\n\r\n")
                if i >= 0:
                    body = buf[i + 4 :]
            except Exception:
                body = b"{}"
            _send(conn, b"application/json", body)
            return
        if path == b"/trig":
            body = {"trig_on": bool(shared.get("trig_on")), "pins": {}}
            if CAM_SYNC is not None:
                body.update(CAM_SYNC.status())
            _send(conn, b"application/json", json.dumps(body).encode())
            return
        if path == b"/align":
            shared["align"] = None
            shared["align_res"] = None
            shared["align_pts"] = []
            shared["align_t"] = 0.0
            shared["align_msg"] = "refitting"
            shared["swap"] = None
            _send(conn, b"application/json", b'{"ok":1}')
            return
        if path == b"/cal/stat":
            shared["want_raw"] = time.monotonic()
            _send(conn, b"application/json", _cal_json())
            return
        if path == b"/cal/start":
            payload = {}
            try:
                payload = json.loads(body.decode() or "{}")
            except Exception:
                payload = {}
            cal["cols"] = int(payload.get("cols") or 11)
            cal["rows"] = int(payload.get("rows") or 8)
            cal["square_mm"] = float(payload.get("square_mm") or 25)
            cal["distance_mm"] = float(payload.get("distance_mm") or DISTANCE_MM)
            cal["samples"] = []
            cal["zones"] = {}
            cal["good"] = 0
            cal["next_zone"] = "C"
            cal["last_ok"] = False
            cal["last_l"] = []
            cal["last_r"] = []
            cal["last_t"] = 0.0
            cal["msg"] = "recording — move the device, keep 1.00 m"
            cal["hint"] = ZONE_HINT["C"]
            cal["running"] = True
            shared["want_raw"] = time.monotonic()
            _send(conn, b"application/json", _cal_json())
            return
        if path == b"/cal/sample":
            payload = {}
            try:
                payload = json.loads(body.decode() or "{}")
            except Exception:
                payload = {}
            cl = list(zip(payload.get("xl") or [], payload.get("yl") or []))
            cr = list(zip(payload.get("xr") or [], payload.get("yr") or []))
            _send(conn, b"application/json", json.dumps(accept_sample(cl, cr)).encode())
            return
        if path == b"/cal/stop":
            cal["running"] = False
            try:
                if len(cal["samples"]) >= 3:
                    compute_calib()
                else:
                    cal["msg"] = "stopped — need 3 good frames, have %d" % len(cal["samples"])
            except Exception as exc:
                cal["msg"] = "stop failed: %s" % exc
            _send(conn, b"application/json", _cal_json())
            return
        if path == b"/cal/reset":
            cal["running"] = False
            cal["samples"] = []
            cal["zones"] = {}
            cal["good"] = 0
            cal["next_zone"] = "C"
            cal["last_ok"] = False
            cal["last_l"] = []
            cal["last_r"] = []
            cal["last_t"] = 0.0
            cal["result"] = None
            cal["hint"] = "Cleared. Live preview stays on. Press Start when the 11×8 board is at 1.00 m."
            cal["msg"] = "cleared"
            try:
                os.remove(CALIB_PATH)
            except OSError:
                pass
            _send(conn, b"application/json", _cal_json())
            return
        if path == b"/age":
            now_m = time.monotonic()
            with lock:
                t0 = float(shared.get("live_t_ov0") or 0.0)
                t1 = float(shared.get("live_t_ov1") or 0.0)
                body = json.dumps({
                    "age0_ms": round((now_m - t0) * 1000.0, 1) if t0 else None,
                    "age1_ms": round((now_m - t1) * 1000.0, 1) if t1 else None,
                    "s0": int(shared.get("live_seq_ov0") or 0),
                    "s1": int(shared.get("live_seq_ov1") or 0),
                }).encode()
            _send(conn, b"application/json", body)
            return
        snap = {
            b"/snap0": "ov0",
            b"/snap1": "ov1",
            b"/snapx": "xyz",
            b"/snapr0": "raw0",
            b"/snapr1": "raw1",
        }.get(path)
        if snap:
            if snap in ("ov0", "ov1", "raw0", "raw1"):
                shared["want_raw"] = time.monotonic()
            with lock:
                jpg = latest[snap]
            if not jpg:
                conn.sendall(b"HTTP/1.1 204 No Content\r\nContent-Length: 0\r\n\r\n")
            else:
                _send(conn, b"image/jpeg", jpg)
            return
        key = {
            b"/ov0": "ov0",
            b"/ov1": "ov1",
            b"/xyz": "xyz",
            b"/depth": "xyz",
            b"/raw0": "raw0",
            b"/raw1": "raw1",
        }.get(path)
        if key:
            if key in ("raw0", "raw1"):
                shared["want_raw"] = time.monotonic()
            send_mjpeg(conn, key)
            return
        conn.sendall(b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\n\r\n")
    except Exception:
        pass
    finally:
        if conn is None:
            return
        try:
            conn.close()
        except Exception:
            pass


def serve() -> None:
    """Keep listening. A bad connection must not take the page down."""
    try:
        import faulthandler
        faulthandler.enable(all_threads=True)
    except Exception:
        pass
    while True:
        sock = socket.socket()
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(("0.0.0.0", PORT))
            sock.listen(8)
        except OSError as exc:
            print("serve bind", exc, flush=True)
            try:
                sock.close()
            except OSError:
                pass
            time.sleep(0.5)
            continue
        print(
            f"stereo :{PORT} color {VIEW_W}x{VIEW_H} bm {BW}x{BH} native={NATIVE is not None}",
            flush=True,
        )
        try:
            while True:
                try:
                    conn, _ = sock.accept()
                except OSError as exc:
                    print("serve accept", exc, flush=True)
                    break
                try:
                    threading.Thread(target=handle, args=(conn,), daemon=True).start()
                except Exception as exc:
                    print("serve thread", exc, flush=True)
                    try:
                        conn.close()
                    except OSError:
                        pass
        finally:
            try:
                sock.close()
            except OSError:
                pass
        time.sleep(0.2)


def _ox_board() -> bool:
    """This camera is the OX05B1S pair, not the SC233HGS kit."""
    for node in ("3-0036", "6-0036"):
        try:
            name = open("/sys/bus/i2c/devices/%s/name" % node, encoding="ascii").read().lower()
        except OSError:
            continue
        if "ox05" in name:
            return True
    return False


def _ox_page() -> None:
    """Sensor line, size, and rate match the OX05B1S ISP picture."""
    global PAGE
    PAGE = PAGE.replace("SC233HGS", "OX05B1S")
    PAGE = PAGE.replace("1920&times;1200", "2592&times;1944")
    PAGE = PAGE.replace("1920×1200", "2592×1944")
    PAGE = PAGE.replace("1920x1200", "2592x1944")
    PAGE = PAGE.replace(
        '<select id="res"><option selected>2592x1944</option><option>1280x800</option><option>960x600</option></select>',
        '<select id="res"><option selected>2592x1944</option><option>1296x972</option><option>640x480</option></select>',
    )
    PAGE = PAGE.replace(
        '<select id="fps"><option>15</option><option>24</option><option selected>30</option><option>60</option></select>',
        '<select id="fps"><option selected>10</option><option>20</option></select>',
    )
    PAGE = PAGE.replace(
        "function fpsLimits(){\n var fast=parseInt(fps.value,10)>=60;\n ex.max=fast?\"16\":\"33\";",
        "function fpsLimits(){\n var f=parseInt(fps.value,10)||10;\n ex.max=String(f>=30?28:(f>=20?40:80));",
    )
    PAGE = PAGE.replace(
        'qfps:"Frames per second for the live view and the next recording. 60 is the highest."',
        'qfps:"Live rate for both eyes. 10 is 2592x1944. 20 is 1296x972. 30 was measured short of 30 and is not offered."',
    )
    PAGE = PAGE.replace(
        'qfps:"实时画面和下一次录像的每秒帧数。最高是 60。"',
        'qfps:"两路实时画面的帧率。10 是 2592x1944，20 是 1296x972。30 测下来到不了 30，所以不提供。"',
    )
    PAGE = PAGE.replace(
        'qdfps:"How many depth pictures per second. The choices are 10, 15, and 20."',
        'qdfps:"Depth pictures per second. This sensor holds 10."',
    )
    PAGE = PAGE.replace(
        'qdfps:"深度画面每秒更新次数。可选 10、15、20。"',
        'qdfps:"深度画面每秒更新次数。这个传感器稳定在 10。"',
    )
    PAGE = PAGE.replace(
        'qsize:"Pixel size of the live picture and the recording. 2592×1944 is the full frame from the sensor."',
        'qsize:"2592×1944 runs at 10 fps. 1296×972 and 640×480 run at 20."',
    )
    PAGE = PAGE.replace(
        'qsize:"实时画面和录像的像素尺寸。2592×1944 是传感器的整幅画面。"',
        'qsize:"2592×1944 对应 10 帧。1296×972 和 640×480 对应 20 帧。"',
    )
    PAGE = PAGE.replace('||"30"', '||"10"')
    PAGE = PAGE.replace(
        "if(c.fps) fps.value=String(c.fps);",
        "if(c.fps && [].some.call(fps.options,function(o){return o.value===String(c.fps);})) fps.value=String(c.fps);",
    )
    PAGE = PAGE.replace(
        "if(c.res) res.value=c.res;",
        "if(c.res && [].some.call(res.options,function(o){return o.value===c.res;})) res.value=c.res;",
    )
    PAGE = PAGE.replace(
        '<select id="dres"><option selected>2592x1944</option><option>1280x800</option><option>960x600</option></select>',
        '<select id="dres"><option selected>1296x972</option><option>864x648</option><option>648x486</option></select>',
    )
    PAGE = PAGE.replace(
        "if(c.depth_res) dres.value=c.depth_res;",
        "if(c.depth_res && [].some.call(dres.options,function(o){return o.value===c.depth_res;})) dres.value=c.depth_res;",
    )
    PAGE = PAGE.replace(
        '<select id="dfps"><option>10</option><option>15</option><option selected>20</option></select>',
        '<select id="dfps"><option selected>10</option></select>',
    )
    PAGE = PAGE.replace(
        "paintClock(d&&d.t_iso);",
        "paintClock(d&&d.t_iso);"
        "if(!recPhase&&!sdPhase&&!sdHold&&s&&rec.className.indexOf('on')<0){"
        "var m=((+s.c0||0)+(+s.c1||0))/((s.c0&&s.c1)?2:1);"
        "if(m>0) recmsg.textContent=((s.w&&s.h)?(s.w+'x'+s.h):(res.value||'2592x1944'))+' at '+m.toFixed(1)+' fps';}",
    )


def _ox_engine_running() -> bool:
    for pid in os.listdir("/proc"):
        if not pid.isdigit():
            continue
        try:
            cmd = open("/proc/%s/cmdline" % pid, "rb").read().replace(b"\x00", b" ")
        except OSError:
            continue
        if b"ox_isp" in cmd or b"isp_live" in cmd:
            return True
    return False


def _ox_watch() -> None:
    """Bring the ISP back when a rate change asks it to reopen at a new size."""
    while True:
        time.sleep(0.4)
        if not _ox_engine_running():
            time.sleep(0.3)
            if not _ox_engine_running():
                _ox_engine()


def _ox_load_driver() -> None:
    """The sensor driver is a module. After a reboot the nodes exist and open fails until it is loaded."""
    if os.path.islink("/sys/bus/i2c/devices/3-0036/driver"):
        return
    ko = "/userdata/ox05b1s.ko"
    if not os.path.isfile(ko):
        print("OX sensor module missing", flush=True)
        return
    rc = subprocess.call(
        ["insmod", ko],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.STDOUT,
    )
    print("OX sensor module %s" % ("loaded" if rc == 0 else "insmod %s" % rc), flush=True)


def _ox_engine() -> None:
    """Start the ISP reader if this page did not already inherit one."""
    if _ox_engine_running():
        print("OX ISP engine already running", flush=True)
        return
    binary = "/userdata/ox_isp"
    if not os.path.isfile(binary):
        binary = "/tmp/isp_live"
    if not os.path.isfile(binary):
        print("OX ISP engine missing", flush=True)
        return
    log = open("/tmp/ox_isp.log", "ab", buffering=0)
    subprocess.Popen(
        [binary],
        stdout=log,
        stderr=subprocess.STDOUT,
        stdin=subprocess.DEVNULL,
        start_new_session=True,
    )


_OX_GRAY_W, _OX_GRAY_H = 648, 486


def _ox_depth_grid():
    """Match grid for the 4:3 OX pair. Fine looks harder and runs slower."""
    acc = str(shared.get("depth_acc") or "fast")
    if acc == "fine":
        return 432, 324, 64, 5, "fine"
    if acc == "mid":
        return 324, 243, 48, 5, "mid"
    return 216, 162, 32, 5, "fast"


def _ox_load_gray(name: str):
    try:
        data = open("/tmp/ox-gray-%s" % name, "rb").read()
    except OSError:
        return None
    if len(data) != _OX_GRAY_W * _OX_GRAY_H:
        return None
    return data


def _ox_depth_match(left_gray: bytes, right_gray: bytes) -> bytearray:
    """One depth map from the left eye (CAM1) and the right eye (CAM0)."""
    import cv2
    import numpy as np

    mw, mh, nd, bs, kind = _ox_depth_grid()
    left = np.frombuffer(left_gray, dtype=np.uint8).reshape(_OX_GRAY_H, _OX_GRAY_W)
    right = np.frombuffer(right_gray, dtype=np.uint8).reshape(_OX_GRAY_H, _OX_GRAY_W)
    left = cv2.resize(left, (mw, mh), interpolation=cv2.INTER_AREA)
    right = cv2.resize(right, (mw, mh), interpolation=cv2.INTER_AREA)
    clahe = shared.get("_clahe")
    if clahe is None:
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        shared["_clahe"] = clahe
    left = clahe.apply(np.ascontiguousarray(left))
    right = clahe.apply(np.ascontiguousarray(right))
    now = time.monotonic()
    if now < float(shared.get("_ox_align_until") or 0):
        shift = shared.get("_depth_align")
        if shift and shift[0] == left.shape:
            import cv2
            right = cv2.remap(right, shift[2], shift[3], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    else:
        aligned = _depth_align(left, right)
        shared["_ox_align_until"] = now + 4.0
        right = aligned
    matcher = _depth_matcher(nd, bs)
    order = shared.get("depth_order")
    if order not in (0, 1):
        forward = _depth_compute(matcher, left, right, nd)
        backward = _depth_compute(matcher, right, left, nd)
        left_score = _depth_score(forward, nd)
        right_score = _depth_score(backward, nd)
        order = 1 if right_score > left_score else 0
        shared["depth_order"] = order
        raw = backward if order else forward
    elif order:
        raw = _depth_compute(matcher, right, left, nd)
    else:
        raw = _depth_compute(matcher, left, right, nd)
    disp = np.clip(raw >> 4, 0, nd - 1).astype(np.uint8)
    disp[raw < 16] = 0
    disp = cv2.medianBlur(disp, 3)
    valid = disp >= 1
    if 0.12 < float(valid.mean()) < 0.9:
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        closed = cv2.morphologyEx(valid.astype(np.uint8), cv2.MORPH_CLOSE, kernel)
        holes = (closed > 0) & (~valid)
        if int(holes.sum()) > 8:
            painted = cv2.inpaint(disp, (holes.astype(np.uint8) * 255), 3, cv2.INPAINT_TELEA)
            disp = disp.copy()
            disp[holes] = painted[holes]
    shared["disp_wh"] = (mw, mh)
    shared["hit"] = int(np.count_nonzero(disp))
    shared["bm_kind"] = kind
    return bytearray(np.ascontiguousarray(disp).tobytes())


def _ox_depth_jpeg(nv12, w: int, h: int) -> bytes:
    enc = _rtsp_encoder(int(w), int(h))
    if isinstance(enc, (TurboEnc, MppEnc)):
        jpg = enc.encode(nv12)
        if jpg and jpg[:2] == b"\xff\xd8" and jpg.rfind(b"\xff\xd9") >= 0:
            return jpg
    import cv2
    import numpy as np

    y = np.frombuffer(nv12, dtype=np.uint8, count=w * h).reshape(h, w)
    uv = np.frombuffer(nv12, dtype=np.uint8, count=w * h // 2, offset=w * h).reshape(h // 2, w // 2, 2)
    picture = cv2.cvtColor(cv2.merge((
        y,
        cv2.resize(uv[:, :, 0], (w, h), interpolation=cv2.INTER_LINEAR),
        cv2.resize(uv[:, :, 1], (w, h), interpolation=cv2.INTER_LINEAR),
    )), cv2.COLOR_YUV2BGR)
    ok, buf = cv2.imencode(".jpg", picture, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
    return bytes(buf) if ok else b""


def _ox_set_stat() -> None:
    def _hz(name):
        try:
            return float(open("/tmp/ox-hz-%s" % name).read())
        except (OSError, ValueError):
            return 0.0

    c0, c1 = _hz("cam0"), _hz("cam1")
    try:
        ow, oh = open("/tmp/ox-wh").read().strip().split("x")
        ow, oh = int(ow), int(oh)
    except (OSError, ValueError):
        ow, oh = 2592, 1944
    fields = {
        "color_fps": (c0 + c1) / 2.0,
        "c0": c0,
        "c1": c1,
        "w": ow,
        "h": oh,
        "trig": 1,
        "rec_on": 1 if shared.get("rec_on") else 0,
        "rec_storage": str(shared.get("rec_storage") or ""),
        "rec_saving": 1 if shared.get("rec_saving") else 0,
        "rec_saving_kind": str(shared.get("rec_saving_kind") or ""),
        "sd_on": 1 if os.path.ismount("/mnt/sdcard") else 0,
    }
    if shared.get("view") == "depth":
        dw, dh = shared.get("depth_frame") or _depth_size()
        rate = float(shared.get("depth_fps") or 0.0)
        fields.update({
            "depth_fps": rate,
            "heat_fps": rate,
            "dw": int(dw),
            "dh": int(dh),
            "kind": str(shared.get("bm_kind") or ""),
        })
    set_stat(**fields)


def _ox_coarse_loop() -> None:
    """Full right-eye picture for the NPU depth model, not a corner of it."""
    import numpy as np

    try:
        import cv2
    except Exception as exc:
        print("ox coarse", type(exc).__name__, exc, flush=True)
        return
    last = None
    while True:
        try:
            data = open("/tmp/ox-gray-cam0", "rb").read()
        except OSError:
            time.sleep(0.05)
            continue
        if len(data) != _OX_GRAY_W * _OX_GRAY_H or data == last:
            time.sleep(0.03)
            continue
        last = data
        img = np.frombuffer(data, dtype=np.uint8).reshape(_OX_GRAY_H, _OX_GRAY_W)
        mask = img > 18
        ys, xs = np.where(mask)
        if ys.size > 400:
            y0, y1 = int(ys.min()), int(ys.max()) + 1
            x0, x1 = int(xs.min()), int(xs.max()) + 1
            if y1 - y0 > 40 and x1 - x0 > 40:
                img = img[y0:y1, x0:x1]
        small = cv2.resize(img, (160, 100), interpolation=cv2.INTER_AREA)
        shared["cam0_coarse"] = np.ascontiguousarray(small)


def _ox_depth_loop() -> None:
    """Stereo depth from both OX eyes. The map is slower than the color view."""
    try:
        os.nice(8)
    except Exception:
        pass
    try:
        import cv2
        cv2.setNumThreads(2)
    except Exception as exc:
        print("ox depth import", type(exc).__name__, exc, flush=True)
        return
    seen = (None, None)
    n = 0
    t0 = time.monotonic()
    while True:
        if shared.get("view") != "depth":
            time.sleep(0.1)
            continue
        started = time.monotonic()
        try:
            right = _ox_load_gray("cam0")
            left = _ox_load_gray("cam1")
            if not left or not right or (left == seen[0] and right == seen[1]):
                time.sleep(0.03)
                continue
            seen = (left, right)
            disp = _ox_depth_match(left, right)
            raw = render_xyz(disp)
            dw, dh = shared.get("depth_frame") or _depth_size()
            frame, ew, eh = _turned_depth(raw, int(dw), int(dh))
            jpg = _ox_depth_jpeg(frame, int(ew), int(eh))
            if jpg:
                _show_jpg("xyz", jpg)
        except Exception as exc:
            if shared.get("_bm_err") != type(exc).__name__:
                shared["_bm_err"] = type(exc).__name__
                print("ox depth", type(exc).__name__, exc, flush=True)
            time.sleep(0.2)
            continue
        n += 1
        now = time.monotonic()
        if now - t0 >= 1.0:
            shared["depth_fps"] = n / (now - t0)
            shared["heat_fps"] = shared["depth_fps"]
            n = 0
            t0 = now
            _ox_set_stat()
        cap = int(shared.get("depth_cap") or 10)
        leftover = (1.0 / float(max(1, min(20, cap)))) - (time.monotonic() - started)
        if leftover > 0:
            time.sleep(leftover)


def _ox_feed() -> None:
    """Publish the ISP JPEGs on the demo streams. Right is CAM0, left is CAM1."""
    eyes = (("ov0", "/tmp/eye0.jpg"), ("ov1", "/tmp/eye1.jpg"))
    told = 0
    while True:
        changed = False
        try:
            for key, path in eyes:
                try:
                    jpg = open(path, "rb").read()
                except OSError:
                    continue
                end = jpg.rfind(b"\xff\xd9")
                if len(jpg) < 100 or not jpg.startswith(b"\xff\xd8") or end < 0:
                    continue
                jpg = jpg[: end + 2]
                with lock:
                    if jpg == latest.get(key):
                        continue
                    latest[key] = jpg
                    shared["live_seq_" + key] = int(shared.get("live_seq_" + key) or 0) + 1
                    shared["live_t_" + key] = time.monotonic()
                changed = True
            if changed:
                _live_wake.set()
                _ox_set_stat()
                if told < 4:
                    told += 1
                    print("ox frame", told, flush=True)
        except Exception as exc:
            print("ox feed", exc, flush=True)
        time.sleep(0.05)


def _ox_rate_size(fps: int = 0, res: str = "") -> tuple:
    """Rates the ISP held on two one-second reads. 30 did not, so it is not offered."""
    if res == "640x480":
        return 20, "640x480", 4
    if res == "2592x1944" or int(fps) == 10:
        return 10, "2592x1944", 1
    return 20, "1296x972", 2


def _ox_chip_serial() -> str:
    for path in ("/proc/device-tree/serial-number", "/sys/firmware/devicetree/base/serial-number"):
        try:
            text = open(path, "rb").read().strip(b"\x00").decode("ascii", "replace").strip()
        except OSError:
            continue
        if text:
            return text
    return "ego"


class _OxRec:
    """PC recording from the JPEGs the OX ISP already writes. Does not open the ISP nodes."""

    def __init__(self) -> None:
        self.active = False
        self.err = ""
        self.session_id = ""
        self.n_left = 0
        self.n_right = 0
        self.storage = "host"
        self._feed = None
        self._wait = False
        self._lock = threading.Lock()
        self._send_lock = threading.Lock()
        self._th = None

    def status(self) -> dict:
        return {
            "on": 1 if self.active else 0,
            "err": self.err,
            "session_id": self.session_id,
            "n_left": self.n_left,
            "n_right": self.n_right,
            "storage": self.storage,
            "bytes": 0,
            "saving": 1 if shared.get("rec_saving") else 0,
        }

    def take_feed(self, conn) -> bool:
        with self._lock:
            if not self._wait or self._feed is not None:
                return False
            self._feed = conn
            self._wait = False
        return True

    def start(self) -> dict:
        if self.active:
            return self.status()
        self.err = ""
        self.n_left = 0
        self.n_right = 0
        self.session_id = _ox_chip_serial() + "_" + str(int(time.time()))
        self.storage = "host"
        with self._lock:
            self._feed = None
            self._wait = True
        self.active = True
        shared["rec_on"] = True
        shared["rec_storage"] = "host"
        shared["rec_saving"] = False
        self._th = threading.Thread(target=self._run, daemon=True)
        self._th.start()
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            with self._lock:
                got = self._feed is not None
            if got or self.err:
                break
            time.sleep(0.05)
        if self._feed is None and not self.err:
            self.err = "computer recorder did not connect"
            self.active = False
            shared["rec_on"] = False
            shared["rec_storage"] = ""
            with self._lock:
                self._wait = False
        return self.status()

    def stop(self) -> dict:
        self.active = False
        shared["rec_on"] = False
        shared["rec_storage"] = ""
        th = self._th
        if th is not None and th is not threading.current_thread():
            th.join(timeout=4.0)
        if self.n_left and self.n_right:
            shared["rec_saving"] = True

            def _clear() -> None:
                time.sleep(3.0)
                shared["rec_saving"] = False

            threading.Thread(target=_clear, daemon=True).start()
        return self.status()

    def _send(self, sock, kind: int, payload: bytes) -> None:
        packet = b"EGOR" + struct.pack(">BBHI", 1, kind, 0, len(payload)) + payload
        with self._send_lock:
            sock.sendall(packet)

    def _imu_run(self, sock) -> None:
        seq = 0
        while self.active:
            try:
                seq = self._imu(sock, seq)
            except Exception:
                return
            time.sleep(0.02)

    def _imu(self, sock, seq: int) -> int:
        req = ("GET /pull?imu=both&seq=%d HTTP/1.0\r\nHost: 127.0.0.1\r\n\r\n" % seq).encode()
        try:
            s = socket.create_connection(("127.0.0.1", 8083), 0.3)
            s.sendall(req)
            data = b""
            while True:
                chunk = s.recv(65536)
                if not chunk:
                    break
                data += chunk
                if len(data) > 2_000_000:
                    break
            s.close()
        except OSError:
            return seq
        body = data.split(b"\r\n\r\n", 1)[-1]
        try:
            parsed = json.loads(body)
        except (ValueError, UnicodeError):
            return seq
        seq = int(parsed.get("seq") or seq)
        left = parsed.get("imu0") or []
        right = parsed.get("imu1") or []
        lines_l = []
        lines_r = []
        for i in range(min(len(left), len(right))):
            a, b = left[i], right[i]
            if int(a.get("timestamp_or_counter") or 0) != int(b.get("timestamp_or_counter") or 0):
                continue
            lines_l.append(json.dumps(a, separators=(",", ":")))
            lines_r.append(json.dumps(b, separators=(",", ":")))
        if lines_l:
            self._send(sock, 7, ("\n".join(lines_l) + "\n").encode())
            self._send(sock, 8, ("\n".join(lines_r) + "\n").encode())
        return seq

    def _jpeg(self, path: str):
        try:
            st = os.stat(path)
            jpg = open(path, "rb").read()
        except OSError:
            return None
        end = jpg.rfind(b"\xff\xd9")
        if len(jpg) < 100 or not jpg.startswith(b"\xff\xd8") or end < 10:
            return None
        return jpg[: end + 2], (st.st_mtime_ns, st.st_size)

    def _run(self) -> None:
        deadline = time.monotonic() + 8.0
        sock = None
        while self.active and time.monotonic() < deadline:
            with self._lock:
                sock = self._feed
            if sock is not None:
                break
            time.sleep(0.02)
        if sock is None:
            return
        try:
            wh = open("/tmp/ox-wh", encoding="utf-8").read().strip().split("x")
            width, height = int(wh[0]), int(wh[1])
        except (OSError, ValueError, IndexError):
            width, height = 1296, 972
        try:
            fps = int(CFG.get("fps") or 20)
        except (TypeError, ValueError):
            fps = 20
        try:
            turn = int(CFG.get("rotate") or 0)
        except (TypeError, ValueError):
            turn = 0
        manifest = {
            "session_id": self.session_id,
            "product": "CameVision Ego",
            "video": {
                "codec": "mjpeg",
                "width": width,
                "height": height,
                "fps_target": fps,
            "rotate_deg": turn,
            "turn_baked": 0,
            },
            "storage": "host",
        }
        try:
            self._send(sock, 11, self.session_id.encode())
            self._send(sock, 1, json.dumps(manifest).encode())
            self._send(sock, 2, b"{}")
            seen = {"left": None, "right": None}
            imu = threading.Thread(target=self._imu_run, args=(sock,), daemon=True)
            imu.start()
            while self.active:
                sent = False
                for path, kind, ts_kind, side, attr in (
                    ("/tmp/eye0.jpg", 3, 5, "left", "n_left"),
                    ("/tmp/eye1.jpg", 4, 6, "right", "n_right"),
                ):
                    got = self._jpeg(path)
                    if got is None or got[1] == seen[side]:
                        continue
                    jpg, mark = got
                    t_ns = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
                    n = getattr(self, attr)
                    line = json.dumps({
                        "frame_index": n,
                        "frame_id": n,
                        "timestamp_or_counter": t_ns,
                        "pts": 0,
                        "trigger_index": n,
                        "exposure_us": int(float(_ox_ae.get("lines") or 0) * 7.0),
                        "again": float(_ox_ae.get("again") or 1.0),
                        "dgain": float(_ox_ae.get("dgain") or 1.0),
                        "awb_r_gain": 1.0,
                        "awb_b_gain": 1.0,
                        "flags": 0,
                    }) + "\n"
                    self._send(sock, kind, jpg)
                    self._send(sock, ts_kind, line.encode())
                    setattr(self, attr, n + 1)
                    seen[side] = mark
                    sent = True
                if not sent:
                    time.sleep(0.002)
            self._send(sock, 9, json.dumps({
                "ok": 1,
                "frames": {"left": self.n_left, "right": self.n_right},
            }).encode())
        except Exception as exc:
            self.err = type(exc).__name__
        finally:
            self.active = False
            shared["rec_on"] = False
            shared["rec_storage"] = ""
            try:
                sock.close()
            except Exception:
                pass


_OXREC = _OxRec()


def _ox_cfg_boot() -> None:
    """Remembered page state. The SC233 loader rejects 10 and 20 fps, so this path does not use it."""
    try:
        with open(CFG_PATH, encoding="utf-8") as handle:
            data = json.load(handle)
        if isinstance(data, dict):
            CFG.update(data)
    except (OSError, ValueError):
        pass
    res = str(CFG.get("res") or "")
    fps = int(CFG.get("fps") or 20)
    if res in ("2592x1944", "1296x972", "640x480"):
        fps, res, scale = _ox_rate_size(res=res)
    else:
        fps, res, scale = _ox_rate_size(fps=fps)
    CFG["fps"] = fps
    CFG["res"] = res
    shared["cap_fps"] = fps
    shared["res"] = res
    rot = CFG.get("rotate")
    try:
        rot = int(rot)
    except (TypeError, ValueError):
        rot = 180
    if rot == 360:
        rot = 0
    if rot not in (0, 90, 180, 270):
        rot = 180
    CFG["rotate"] = rot
    shared["rotate"] = rot
    CFG["swap"] = bool(CFG.get("swap"))
    CFG["view"] = "depth" if CFG.get("view") == "depth" else "cameras"
    shared["view"] = CFG["view"]
    CFG["lang"] = "zh" if CFG.get("lang") == "zh" else "en"
    CFG["hdr"] = bool(CFG.get("hdr"))
    imu = int(CFG.get("imu_hz") or 480)
    if imu not in (120, 240, 480):
        imu = 480
    CFG["imu_hz"] = imu
    depth_fps = 10
    CFG["depth_fps"] = depth_fps
    shared["depth_cap"] = depth_fps
    if str(CFG.get("depth_color") or "") not in ("jet", "gray", "heat", "white"):
        CFG["depth_color"] = "jet"
    if str(CFG.get("depth_acc") or "") not in ("fast", "mid", "fine"):
        CFG["depth_acc"] = "fast"
    if str(CFG.get("depth_res") or "") not in ("1296x972", "864x648", "648x486"):
        CFG["depth_res"] = "1296x972"
    shared["depth_color"] = CFG["depth_color"]
    shared["depth_acc"] = CFG["depth_acc"]
    shared["depth_res"] = CFG["depth_res"]
    CFG["depth_warn"] = bool(CFG.get("depth_warn", True))
    try:
        open("/tmp/ox-fps", "w").write("%d\n" % fps)
        open("/tmp/ox-scale", "w").write("%d\n" % scale)
    except OSError:
        pass
    _cfg_save()


def _ar_page() -> None:
    global PAGE
    PAGE = PAGE.replace("SC233HGS", "AR0235")
    PAGE = PAGE.replace(
        'function fpsLimits(){\n var fast=parseInt(fps.value,10)>=60;\n ex.max=fast?"16":"33";',
        'function fpsLimits(){\n var f=parseInt(fps.value,10)||30;\n ex.max=f>=60?"16.66":(f<=15?"66.66":"33.33");',
    )
    PAGE = (PAGE
        .replace('min="0.1" max="33" step="0.1" value="10"', 'min="0.007" max="33.33" step="0.007" value="5.48"')
        .replace('min="0" max="5.754" step="0.01" value="0"', 'min="2" max="31" step="1" value="2"')
        .replace('ag.value=lg2(e.again)', 'ag.value=e.gain_code')
        .replace('ag.max=String(lg2(AG_MAX))', 'ag.max=String(j.gain_code_max||31)')
        .replace('aeBoth(a,b,"again",fx)', 'aeBoth(a,b,"gain_code",String)')
        .replace('var v=Math.min(AG_MAX,Math.pow(2,+ag.value));\n agv.textContent=fx(v);\n aePost("again="+v.toFixed(3));',
                 'agv.textContent=ag.value;\n aePost("gain_code="+ag.value);')
        .replace('dwarn:"Calibrate the cameras before trusting this depth."',
                 'dwarn:"Estimated depth from the camera image. Calibrate before using distances."')
        .replace('dwarn:"使用深度前请先标定相机。"', 'dwarn:"深度是从相机图像估算的。使用距离前请先标定。"'))
    PAGE = PAGE.replace('qimu:"Motion samples', 'blc:"BLC", qblc:"", qimu:"Motion samples', 1)
    PAGE = PAGE.replace('qimu:"每秒运动采样次数。', 'blc:"BLC", qblc:"", qimu:"每秒运动采样次数。', 1)
    for key, en, zh in (
        ("qag", "Adjusts both sensors’ analog gain codes. These are register steps, not calibrated gain multiples.",
         "调整两个传感器的模拟增益码。数值为寄存器步进，并非经标定的增益倍数。"),
        ("qdg", "Applies 1–4× digital gain in the ISP before the output tone curve.",
         "在输出色调曲线之前应用 1–4 倍 ISP 数字增益。"),
        ("qiso", "AR0235 ISO is not calibrated; the viewer does not estimate it from raw gain codes.",
         "AR0235 未测定 ISO；界面不会根据增益码估算 ISO。"),
        ("qlight", "In auto exposure, uses exposure steps compatible with the selected 50 or 60 Hz lighting.",
         "自动曝光时，按选择的 50 或 60 Hz 灯光调整长曝光步进。"),
        ("qhdr", "HDR captures one still from four exposures and pauses the live picture. Off returns to the live picture.",
         "HDR 用四档曝光拍摄一张静态照片，并暂停实时画面。关闭后回到实时画面。"),
        ("qblc", "Manual backlight compensation. On lifts the darker parts of the picture. Off leaves the normal tone.",
         "手动逆光补偿。打开后提亮画面中较暗的部分。关闭后保持原来的影调。"),
    ):
        PAGE = re.sub(rf'{key}:"[^"]*"', f'{key}:"{en}"', PAGE, count=1)
        first = PAGE.index(f'{key}:"{en}"') + len(key) + len(en) + 3
        PAGE = PAGE[:first] + re.sub(rf'{key}:"[^"]*"', f'{key}:"{zh}"', PAGE[first:], count=1)
    PAGE = PAGE.replace(
        '<label>HDR<button type="button" class="q" data-q="qhdr">?</button> <select id="hdr"><option value="0">Off</option><option value="1">HDR</option></select></label>',
        '<label>HDR<button type="button" class="q" data-q="qhdr">?</button> <select id="hdr"><option value="0">Off</option><option value="1">HDR</option></select></label>'
        '<label><span data-k="blc">BLC</span><button type="button" class="q" data-q="qblc">?</button> <select id="blc"><option value="0">Off</option><option value="1">On</option></select></label>',
        1,
    )
    extra = """
<style>
.ar-hdr-result { margin:8px; }
.ar-hdr-result img { width:48%; height:auto; vertical-align:top; margin-right:1%; }
.ar-hdr-result[hidden] { display:none; }
</style>
<div hidden class="ar-hdr-result" id="ar-hdr-result"><img id="ar-hdr-left" alt="Left HDR"><img id="ar-hdr-right" alt="Right HDR"></div>
<script>
(() => {
 const $=id=>document.getElementById(id);
 const bl=$("blc"), hdr=$("hdr");
 const req=(url,body)=>fetch(url,body===undefined?{cache:"no-store"}:{
    method:"POST",headers:{"Content-Type":"application/x-www-form-urlencoded"},body
 }).then(r=>r.json());
 let waiting=false, hdrWasReady=false;
 function show(data){
    if(document.activeElement!==bl) bl.value=data.backlight?"1":"0";
    bl.options[0].textContent=L("off");
    bl.options[1].textContent=LANG==="zh"?"开":"On";
    const busy=data.hdr==="running";
    bl.disabled=hdr.disabled=busy||waiting;
    for(const id of ["ex","ag","dg","aeauto","lightsel"]) $(id).disabled=busy;
    if(data.hdr==="ready"&&!hdrWasReady){
       const swap=!!window._swapEyes, t="?t="+Date.now();
       $("ar-hdr-left").src="/ar0235/hdr/"+(swap?0:1)+".jpg"+t;
       $("ar-hdr-right").src="/ar0235/hdr/"+(swap?1:0)+".jpg"+t;
       $("ar-hdr-result").hidden=false;
       hdr.value="1";
    }
    if(data.hdr!=="ready"&&data.hdr!=="running") $("ar-hdr-result").hidden=true;
    hdrWasReady=data.hdr==="ready";
 }
 function refresh(){ if(!waiting) req("/ar0235/settings").then(show).catch(()=>{}); }
 function post(url,body){
    waiting=true;bl.disabled=hdr.disabled=true;
    req(url,body).then(data=>{
       waiting=false;show(data);
    },()=>{waiting=false;refresh();});
 }
 bl.onchange=()=>post("/ar0235/settings",new URLSearchParams({backlight:bl.value}));
 hdr.onchange=()=>{
    if(hdr.value==="1") post("/ar0235/hdr","");
    else $("ar-hdr-result").hidden=true;
 };
 refresh();setInterval(refresh,1000);
})();
</script>
"""
    PAGE = PAGE.replace("</body></html>", extra + "</body></html>", 1)


def _ar_main(camera_type) -> int:
    global AR_CAMERA, CAL_PAGE, LOGO, CFG_PATH, CALIB_PATH, PORT, ISO_CHART
    import numpy as np

    _ar_page()
    CAL_PAGE, LOGO = load_cal_page(), load_logo()
    ISO_CHART = load_iso_chart()
    PORT = int(os.environ.get("CAMEVISION_AR0235_PORT", "8081"))
    CFG_PATH = "/userdata/camevision/ar0235-viewer.json"
    CALIB_PATH = "/userdata/camevision/ar0235-calib.json"
    shared.update(sensor="AR0235", trig_on=True, cap_fps=30)
    shared.pop("npu_cal", None)
    if REC is not None:
        shared.update(record_preview_jpeg=True, record_viewer_cfg=CFG_PATH)
    load_calib()
    def make_ar_jpeg(w, h):
        try:
            return MppEnc(w, h, 55)
        except Exception:
            return TurboEnc(w, h, 55)

    encoders = []
    for eye in (0, 1):
        encoders.append({(w, h): make_ar_jpeg(w, h) for w, h in ((1920, 1200), (1280, 800), (960, 600))})
    jpg_count = [0, 0]
    jpg_start = [time.monotonic(), time.monotonic()]

    def frame(eye, timestamp, raw, dma_fd, size):
        key = f"cam{eye}"
        _grab_note(key, timestamp / 1e9)
        if eye == 0 and not shared.get("rec_on") and (
            shared.get("view") == "depth" or shared.get("depth_rtsp") or cal.get("running")
            or float(shared.get("depth_probe") or 0) > time.monotonic()
        ):
            luma = np.frombuffer(raw, dtype=np.uint8, count=CAM_W * CAM_H).reshape(CAM_H, CAM_W)
            shared["cam0_coarse"] = np.ascontiguousarray(luma[::12, ::12])
        if cal.get("running"):
            # The ISP buffer is reused after this callback. Keep a Y copy.
            shared["cal_" + key] = (timestamp, bytes(raw[:CAM_W * CAM_H]))
        meter = FOCUS
        if (meter is not None and meter.running) or (
            time.monotonic() - float(shared.get("want_raw") or 0.0) < 5.0
        ):
            if len(raw) >= CAM_FRAME:
                shared[key] = bytes(raw[:CAM_FRAME])
        w, h = _live_wh()
        src = raw
        if (w, h) != (CAM_W, CAM_H):
            fit = _scale_live(key, dma_fd, size, w, h)
            src = fit if fit is not None else _preview_fit(raw, w, h)
        turn = int(shared.get("rotate") or 0) if shared.get("rec_on") else 0
        if turn:
            src, w, h = _orient_nv12(src, w, h, turn)
        if (w, h) not in encoders[eye]:
            encoders[eye][(w, h)] = make_ar_jpeg(w, h)
        encoder = encoders[eye][(w, h)]
        jpg = b""
        if not turn and (w, h) == (CAM_W, CAM_H):
            jpg = encoder.encode_fd(dma_fd, size) if isinstance(encoder, MppEnc) and dma_fd >= 0 else b""
        if not jpg:
            jpg = encoder.encode(src if turn or (w, h) != (CAM_W, CAM_H) else raw)
        jpg = _jpeg_eoi(jpg)
        if jpg:
            _show_jpg(f"ov{eye}", jpg)
            jpg_count[eye] += 1
            if REC is not None and shared.get("rec_on"):
                values = AR_CAMERA.ae_status()["right" if eye == 0 else "left"]
                REC.offer_jpeg(key, jpg, timestamp, {
                    "exposure_us": round(values["ms"] * 1000),
                    "gain_code": values["gain_code"], "dgain": values["dgain"],
                })
        now = time.monotonic()
        if now - jpg_start[eye] >= 1:
            shared[f"pv_ov{eye}"] = jpg_count[eye] / (now - jpg_start[eye])
            jpg_start[eye], jpg_count[eye] = now, 0

    def stats():
        while True:
            time.sleep(1)
            c0, c1 = (float(shared.get(f"cam{eye}_fps") or 0) for eye in (0, 1))
            pv0, pv1 = (float(shared.get(f"pv_ov{eye}") or 0) for eye in (0, 1))
            if AR_CAMERA.hdr_state == "running":
                c0 = c1 = pv0 = pv1 = 0.0
            w, h = _live_wh()
            dw, dh = _depth_size()
            show_depth = shared.get("view") == "depth" and not shared.get("rec_on") and AR_CAMERA.hdr_state != "running"
            with lock:
                latest["stat"] = json.dumps(dict(
                    color_fps=(c0+c1)/2, c0=c0, c1=c1, w=w, h=h, pv0=pv0, pv1=pv1,
                    dw=dw, dh=dh, sensor="AR0235", trig=1 if shared.get("trig_on") else 0,
                    depth_fps=float(shared.get("depth_fps") or 0) if show_depth else 0,
                    heat_fps=float(shared.get("heat_fps") or 0) if show_depth else 0,
                    kind=shared.get("bm_kind") or "", bm_err=shared.get("_depth_err") or "",
                    rec_on=int(bool(shared.get("rec_on"))),
                    rec_storage=getattr(REC, "_storage", "") if REC else "",
                    rec_saving=int(bool(shared.get("rec_saving"))),
                    rec_saving_kind=shared.get("rec_saving_kind") or "",
                    rec_saved_kind=shared.get("rec_saved_kind") or "",
                    rec_path=shared.get("rec_saved_path") or "",
                    sd_on=int(os.path.ismount("/mnt/sdcard")),
                ), separators=(",", ":")).encode()

    def quit_ar(signum, _):
        raise SystemExit(128 + signum)

    AR_CAMERA = camera_type(frame)
    shared["record_picture"] = lambda: {
        **AR_CAMERA.ae_status()["right"],
        "light": AR_CAMERA.light, "exposure_ms": AR_CAMERA.ae_status()["right"]["ms"],
    }
    _cfg_load()
    fps = int(CFG.get("fps") or 30)
    if fps not in (15, 24, 30, 60):
        fps = 30
    CFG.update(fps=fps, hdr=False)
    if CFG["depth_res"] not in ("1920x1200", "1280x800", "960x600"):
        CFG["depth_res"] = shared["depth_res"] = "1920x1200"
    shared["cap_fps"] = fps
    AR_CAMERA.set_fps(fps)
    _cfg_save()
    signal.signal(signal.SIGINT, quit_ar)
    signal.signal(signal.SIGTERM, quit_ar)
    AR_CAMERA.start()
    time.sleep(0.4)
    try:
        from ar0235_trigger import Trigger
        trigger = Trigger()
        trigger.set_fps(float(shared.get("cap_fps") or 30))
        trigger.arm()
        shared["cam_sync"] = trigger
        print("AR0235 trigger armed fps=%.2f" % trigger.fps, flush=True)
    except Exception as exc:
        shared["trig_on"] = False
        shared.pop("cam_sync", None)
        print("AR0235 trigger", type(exc).__name__, exc, flush=True)
    threading.Thread(target=npu_depth_loop, daemon=True).start()
    threading.Thread(target=cal_loop, daemon=True).start()
    threading.Thread(target=focus_loop, daemon=True).start()
    threading.Thread(target=stats, daemon=True).start()
    _rtsp_sync()
    print("AR0235 stereo: hardware ISP readback", flush=True)
    try:
        serve()
    finally:
        sync = shared.get("cam_sync")
        if sync is not None and hasattr(sync, "close"):
            sync.close()
        AR_CAMERA.close()
    return 0


def main() -> int:
    global CAL_PAGE, LOGO, BW, BH, ND, TH, SCALE, LUT_Y, LUT_U, LUT_V
    try:
        with open("/proc/device-tree/model", "rb") as model:
            expects_ar0235 = b"ar0235" in model.read().lower()
    except OSError:
        expects_ar0235 = False
    try:
        from ar0235_viewer import Cameras, detected
    except ImportError as exc:
        if expects_ar0235:
            raise SystemExit(f"AR0235 viewer files are missing: {exc}") from exc
    else:
        if detected():
            return _ar_main(Cameras)
        if expects_ar0235:
            raise SystemExit("AR0235 image requires two bound AR0235 sensors")
    if _ox_board():
        _ox_page()
        CAL_PAGE = load_cal_page()
        LOGO = load_logo()
        _ox_cfg_boot()
        _ox_ae["hdr"] = bool(CFG.get("hdr"))
        try:
            open("/tmp/ox-hdr", "w").write("1\n" if _ox_ae["hdr"] else "0\n")
        except OSError:
            pass
        try:
            _ox_ae["light"] = "60" if open("/userdata/ego-light.conf", encoding="utf-8").read().find("light=60") >= 0 else "50"
        except OSError:
            pass
        with _ox_ae_lock:
            _ox_apply_locked()
        _ox_ae_publish()
        threading.Thread(target=_ox_ae_loop, daemon=True).start()
        if str(shared.get("depth_res")) not in ("1296x972", "864x648", "648x486"):
            CFG["depth_res"] = "1296x972"
            shared["depth_res"] = "1296x972"
        if int(shared.get("depth_cap") or 0) not in (10, 15, 20):
            shared["depth_cap"] = 10
        threading.Thread(target=_ox_coarse_loop, daemon=True).start()
        threading.Thread(target=npu_depth_loop, daemon=True).start()
        threading.Thread(target=_ox_watch, daemon=True).start()
        _ox_load_driver()
        _ox_engine()
        threading.Thread(target=_ox_feed, daemon=True).start()
        print("OX05B1S ISP demo", flush=True)
        serve()
        return 0
    _np_ok()
    _cv_ok()
    CAL_PAGE = load_cal_page()
    LOGO = load_logo()
    if _cv_ok():
        BW, BH, ND, TH = 640, 400, 96, 40
    else:
        BW, BH, ND, TH = 320, 200, 32, 420
    SCALE = max(1, 255 // ND)
    LUT_Y = (c_ubyte * ND)(*[LUT[min(255, d * SCALE)][0] for d in range(ND)])
    LUT_U = (c_ubyte * ND)(*[LUT[min(255, d * SCALE)][1] for d in range(ND)])
    LUT_V = (c_ubyte * ND)(*[LUT[min(255, d * SCALE)][2] for d in range(ND)])
    shared["disp"] = bytearray(BW * BH)
    _ae_light_boot()
    _cfg_load()
    ensure_companions()
    def _live_encs():
        built = {}
        for w, h, q in ((1920, 1200, 55), (1280, 800, 58), (960, 600, 64)):
            try:
                built[(w, h)] = MppEnc(w, h, q)
            except Exception as exc:
                print("mpp live %dx%d %s" % (w, h, exc), flush=True)
                built[(w, h)] = make_enc(w, h, q)
        return built

    e0, e1 = _live_encs(), _live_encs()
    ed = _live_encs()
    ex = ed[(1920, 1200)]
    shared["enc_depth"] = ed
    shared["enc_cam0"] = e0.get((1920, 1200))
    shared["enc_cam1"] = e1.get((1920, 1200))
    shared["encs_cam0"] = e0
    shared["encs_cam1"] = e1
    er0, er1 = make_enc(CAM_W, CAM_H, 55), make_enc(CAM_W, CAM_H, 55)
    threading.Thread(target=companion_loop, daemon=True).start()
    if start_cam_sync is not None:
        trig_fps = float(shared.get("cap_fps") or 30)
        start_cam_sync(shared, "trig_on", trig_fps)
        print("cam sync armed continuous-trigger fps=%.2f" % trig_fps, flush=True)
    threading.Thread(target=grab, args=(CAM0, "cam0"), daemon=True).start()
    threading.Thread(target=grab, args=(CAM1, "cam1"), daemon=True).start()
    threading.Thread(target=npu_depth_loop, daemon=True).start()
    threading.Thread(target=bm_loop, args=(ex,), daemon=True).start()
    threading.Thread(target=heat_loop, args=(ex,), daemon=True).start()
    threading.Thread(target=color_loop, args=(e0, e1, er0, er1), daemon=True).start()
    threading.Thread(target=cal_loop, daemon=True).start()
    threading.Thread(target=focus_loop, daemon=True).start()
    threading.Thread(target=_ae_loop, daemon=True).start()
    if not isinstance(e0, (TurboEnc, MppEnc, dict)):
        threading.Thread(target=pump_ff, args=(e0, "ov0"), daemon=True).start()
        threading.Thread(target=pump_ff, args=(e1, "ov1"), daemon=True).start()
        threading.Thread(target=pump_ff, args=(ex, "xyz"), daemon=True).start()
        threading.Thread(target=pump_ff, args=(er0, "raw0"), daemon=True).start()
        threading.Thread(target=pump_ff, args=(er1, "raw1"), daemon=True).start()
    _rtsp_sync()
    serve()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
