# Start here

CameVision EGO is a Camemake camera on a Rockchip RV1126B. This repository is the public source for stereo release 1.3.6 and One SC233HGS release 1.3.7. Use it to control the camera, compile the camera libraries, and write a backend, a frontend, a phone app, or a program that runs on the board.

中文：这是 CameVision EGO 的公开源码。先按本页连上相机，再按任务打开同目录里的说明。可以控制相机，编译程序，并编写后端、前端或手机应用。

## What you can build

- A program on a PC that reads pictures, IMU samples, and status, and that starts or stops a recording.
- A web page or desktop viewer that shows the live pictures.
- A service that stores recordings and serves them to other programs.
- A phone app. The published app is [CameVision-App](https://github.com/Camemake/CameVision-App).
- A program that runs on the camera, in `/userdata`.
- A rebuilt camera library: `libego_stereo.so`, `libego_scale.so`, `libego_trig.so`, `libego_wb.so`.

Cobot control for Two SC233HGS, Two AR0235, Two OX05B1S, and One SC233HGS is in [`camera/COBOT.md`](../camera/COBOT.md). The calibration procedure is on the [Calibration](https://camemake.github.io/CameVision-EGO-Camera/calibration.html) page. One SC233HGS uses that page for manual calibration, the fisheye focus test, and cobot calibration on CAM0. Depth on that image is calculated from CAM0 and IMU0.

The live control surface is HTTP on the camera. After USB is connected, the same routes are on the PC at `http://127.0.0.1:8081/`. The route list is [API.md](API.md).

## Two trees

This git tree holds the editable source and the documentation.

| Git folder | What it is |
| --- | --- |
| `camera/` | Stereo board programs and PC programs |
| `camera-single/` | One SC233HGS board programs |
| `sdk/` | C sources and the Windows build scripts |
| `drivers/` | Sensor drivers |
| `device-tree/` | Board device trees |
| `flash-tool/` | Flash tool source and the image catalog |
| `docs/` | Product pages |
| `agent/` | These guides |

The [V1.3.6 offline package](https://github.com/Camemake/CameVision-EGO-Camera/releases/tag/V1.3.6) is what you flash. It already contains the disk images, the Arm compiler under `sdk/gcc`, host Python, ADB, and the vendor libraries. In that package the programs sit in `tools/`. On the camera they sit in `/userdata/`.

Host scripts look for `tools/ego_stereo.py`. Run those scripts from the offline package, or set `CAMEVISION_EGO_ROOT` to a tree that has that layout.

## Reach a camera that is already flashed

1. Connect USB-C. The computer connection is ADB, USB id `2207:0006`.
2. `adb devices` shows the chip serial.
3. Forward the live page and the IMU page:

```text
adb forward tcp:8081 tcp:8081
adb forward tcp:8083 tcp:8083
```

4. Open `http://127.0.0.1:8081/`. `GET /stat` returns JSON. `c0` is the CAM0 rate. On a stereo image, `c1` is the CAM1 rate.
5. `GET /snap0` is one JPEG from CAM0. A stereo image also has `GET /snap1`.

From the offline package:

```text
python tools/cv_ego_page.py
python tools/cv_ego_diag.py
```

`cv_ego_page.py` adds the forwards and opens the browser.

The camera also listens on Wi-Fi and Ethernet. `GET /cfg` includes `wifi_ip`. Port 8081 accepts connections on the camera address. Port 8083 does the same for the IMU JSON.

## Pick the guide

- Board identity and the eye map: [PRODUCT.md](PRODUCT.md)
- HTTP routes: [API.md](API.md)
- Compile: [BUILD.md](BUILD.md)
- A program on the camera: [BOARD.md](BOARD.md)
- A host service: [BACKEND.md](BACKEND.md)
- A viewer: [FRONTEND.md](FRONTEND.md)
- A phone app: [PHONE.md](PHONE.md)
- A finished take: [RECORD.md](RECORD.md)
- Flash: [FLASH.md](FLASH.md)
- NPU algorithms: [NPU.md](NPU.md)

## Rules that stay true

- Stereo: the right picture is CAM0, `/dev/video24`, file `cam_left`, IMU0, `spidev0.0`. The left picture is CAM1, `/dev/video32`, file `cam_right`, IMU1, `spidev1.0`.
- Single Sensor: one picture, CAM0, `/dev/video24`, `cam_left`, IMU0, `spidev0.0`.
- Keep the computer USB connection on ADB `2207:0006` unless the task is UVC or the phone.
- Put custom files in `/userdata`. The root filesystem is read-only until it is remounted.
- Leave `ego_led_status.py` running. It owns the lamp.
- Recordings go to the PC or to the microSD card. Do not format the card.
- Do not unbind the USB gadget while it is live.
- Measure a recording frame rate from the timestamp file: frame count divided by the timestamp span. Do not use a field named `fps_actual` as the measured rate.
- This release has no ROS driver. Use the HTTP routes and the recording files.
- PCB schematics are not in this repository. Vendor ISP, encoder, NPU, and RGA libraries are on the camera image and are not rebuilt from this git tree.
- Do not invent a calibration file. A finished calibration writes `/userdata/camevision/npu_depth.json`.
