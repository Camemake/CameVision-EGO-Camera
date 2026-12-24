# CameVision EGO

This repository is the public source for CameVision EGO release 1.3.6 and CameVision Ego Single Sensor release 1.3.7. Use it to control the camera and to write custom software: a board program, a compiled library, a backend, a frontend, or a phone app.

Before any camera work, read `AGENTS.md` and `agent/START.md`. Then open the guide for the job in `agent/`.

The computer USB connection is ADB `2207:0006`. Forward `tcp:8081` and `tcp:8083`. The live page is `http://127.0.0.1:8081/`.

Stereo: the right picture is CAM0, `/dev/video24`, file `cam_left`, IMU0. The left picture is CAM1, `/dev/video32`, file `cam_right`, IMU1. Single Sensor uses CAM0 only.

Control routes: `GET /stat`, `GET /snap0`, `GET /snap1`, `GET /imu`, `GET /cfg`, `POST /cfg`, `GET /ae`, `POST /ae`, `POST /record/start`, `POST /record/stop`, `POST /record/sd/start`, `GET /health`. The full list is `agent/API.md`.

Python needs no build. Camera libraries build with `sdk\build_camera_libs.cmd`. Custom files go in `/userdata`. Leave `ego_led_status.py` running. Keep USB on ADB unless the task selects UVC or the phone. This release has no ROS driver.
