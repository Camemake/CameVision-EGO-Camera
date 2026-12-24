# CameVision EGO

This repository is the public source for CameVision EGO release 1.3.6 and CameVision Ego Single Sensor release 1.3.7. Use it to control the camera and to write custom software: a board program, a compiled library, a backend, a frontend, or a phone app.

中文：这是 CameVision EGO 的公开源码。先读本文件，再打开 `agent/START.md`。可以控制相机，编译程序，并编写后端、前端或手机应用。

Before any camera work, read `agent/START.md`. Then open the guide for the job:

| Job | File |
| --- | --- |
| Board, image, eye map | `agent/PRODUCT.md` |
| HTTP control | `agent/API.md` |
| Compile | `agent/BUILD.md` |
| Program on the camera | `agent/BOARD.md` |
| Host service | `agent/BACKEND.md` |
| Viewer or web page | `agent/FRONTEND.md` |
| Phone app | `agent/PHONE.md` |
| Recording files | `agent/RECORD.md` |
| Flash and ADB | `agent/FLASH.md` |
| NPU algorithms | `agent/NPU.md` |

## Products

- CameVision EGO: two cameras, one IMU beside each camera. Images: Two SC233HGS, Two OX05B1S, Two AR0235.
- CameVision Ego Single Sensor: one SC233HGS and one IMU. Image: One SC233HGS.
- SoC: Rockchip RV1126B. Kernel `6.1.141-rt52`.
- Documentation: https://camemake.github.io/CameVision-EGO-Camera/
- Flash package: https://github.com/Camemake/CameVision-EGO-Camera/releases/tag/V1.3.6
- Single Sensor source release: https://github.com/Camemake/CameVision-EGO-Camera/releases/tag/V1.3.7
- Phone app: https://github.com/Camemake/CameVision-App

## Reach the camera

The computer USB connection is ADB `2207:0006`.

```text
adb forward tcp:8081 tcp:8081
adb forward tcp:8083 tcp:8083
```

The live page is `http://127.0.0.1:8081/`. The camera also serves port 8081 on its Wi-Fi or Ethernet address. `GET /cfg` includes `wifi_ip`.

From the offline package: `python tools/cv_ego_page.py`.

## Eye map

Stereo: the right picture is CAM0, `/dev/video24`, file `cam_left`, IMU0, `/dev/spidev0.0`. The left picture is CAM1, `/dev/video32`, file `cam_right`, IMU1, `/dev/spidev1.0`.

Single Sensor: CAM0, `/dev/video24`, `cam_left`, IMU0, `/dev/spidev0.0`.

## Control routes

| Path | Use |
| --- | --- |
| `GET /stat` | Rates. `c0` is CAM0. `c1` is CAM1. |
| `GET /snap0`, `GET /snap1` | One JPEG per eye |
| `GET /imu` | Latest IMU samples |
| `GET /cfg`, `POST /cfg` | Page settings |
| `GET /ae`, `POST /ae` | Exposure, gain, ISO, 50/60 Hz |
| `POST /record/start`, `POST /record/stop` | PC recording |
| `POST /record/sd/start` | microSD recording |
| `GET /health` | Board health |

POST `/cfg` and POST `/ae` use form fields. The full route list is `agent/API.md`.

Port 8081 does not send CORS headers. A browser page on another origin must go through a host proxy, or the page must be served from the camera.

## Source layout

| Place | Contents |
| --- | --- |
| `camera/` | Stereo programs and PC programs |
| `camera-single/` | Single Sensor programs |
| `sdk/` | C sources and Windows build scripts |
| Offline package `tools/` | The same programs, ready to run |
| Camera `/userdata/` | The programs that are running |

Python needs no build. Camera libraries build with `sdk\build_camera_libs.cmd` after the Arm GNU Toolchain 13.2.Rel1 is in `sdk/gcc`. Output is `sdk\out`.

## Rules

- Keep USB on ADB `2207:0006` unless the task selects UVC or the phone.
- Put custom files in `/userdata`. Leave `ego_led_status.py` running.
- Restart only the live page with `/userdata/camevision-stereo.sh` after stopping that one process.
- Recordings go to the PC or the microSD card. Do not format the card. Do not unbind the USB gadget.
- Measure frame rate from the timestamp file: frame count divided by the timestamp span.
- This release has no ROS driver. Use the HTTP routes and the recording files.
- PCB schematics are not in this repository. Vendor ISP, encoder, NPU, and RGA libraries are not rebuilt here.
- Do not invent a calibration file. A finished calibration writes `/userdata/camevision/npu_depth.json`.
- One dual-camera board is the master clock. Bluetooth LE keeps dual and single boards within 1 ms. Recordings use the master time.
