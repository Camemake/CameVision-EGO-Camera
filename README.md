# CameVision EGO 1.3.6 · Single Sensor 1.3.7

CameVision EGO (CV-EGO01-OS) is a Camemake ODM stereo camera for egocentric and robotic capture. One board carries two global-shutter modules, one IMU next to each module, a Rockchip RV1126B with dual ISP and NPU, Wi-Fi, Bluetooth, microSD and USB.

CameVision Ego Single Sensor (CV-EGO01-SS-SC) is the one-camera board. It carries one SC233HGS and one IMU. The flash tool writes either board. Stereo images are release 1.3.6. One SC233HGS is release 1.3.7.

Documentation: [camemake.github.io/CameVision-EGO-Camera](https://camemake.github.io/CameVision-EGO-Camera/) ([`docs/`](docs/)).  
Coding-tool guides: [`agent/START.md`](agent/START.md).  
Offline package (images, Windows host tools, Python, compiler): [V1.3.6 release](https://github.com/Camemake/CameVision-EGO-Camera/releases/tag/V1.3.6).  
Shop: [CameVision EGO](https://www.camemake.eu/shop/cv-ego01-os-camevision-ego-dual-global-shutter-ai-stereo-camera-2414) and [CameVision Ego Single Sensor](https://www.camemake.eu/shop/camevision-ego-single-sensor-4547).

## Develop with a coding tool

Open this repository in the coding tool. Every instruction folder is inside [`agent/`](agent/). Start with [`agent/START.md`](agent/START.md). The guides cover camera control, compile, a board program, a backend, a frontend, a phone app, recording, and flash. The file each tool reads is listed in [`agent/TOOLS.md`](agent/TOOLS.md).

## System

| | |
| --- | --- |
| SoC | Rockchip RV1126B · dual ISP · NPU · Mali GPU · MPP |
| Sensors (released) | CV-EGO01-OS-SC · SmartSens SC233HGS ×2 · 1920×1200<br>CV-EGO01-OS-OX · OmniVision OX05B1S ×2 · 2592×1944<br>CV-EGO01-OS-AR · onsemi AR0235 ×2 · 1920×1200<br>CV-EGO01-SS-SC · SmartSens SC233HGS ×1 · 1920×1200 |
| Other kit options | SC132GS · AR0234 · Kaimou GS2.3 · AMS220 (MIRA220) — same PCB and 2G4P module |
| Interface | 4-lane MIPI CSI-2 per eye |
| Sync | RV1126B GPIO FSYNC + EFSYNC, continuous trigger, both eyes on one edge. Multi-camera time sync over Bluetooth LE. One dual board is the master clock. Dual and single boards stay within 1 ms. |
| Frame rates | SC233HGS stereo and single: 15 / 24 / 30 / 60 fps live and PC record at 1920×1200; also 1280×800 and 960×600. OX05B1S: 10 fps at 2592×1944; 20 fps at 1296×972 and 640×480. AR0235: 30 fps at 1920×1200 |
| IMU | Stereo: ST LSM6DSV ×2 · SPI · 16-bit · up to 480 Hz · one IMU stays with each eye. Single Sensor: one LSM6DSV on SPI0 |
| Time | CLOCK_MONOTONIC_ns on frames and IMU · RV-3028 RTC |
| Storage | eMMC · microSD (recordings go to PC or card, not eMMC user data) |
| Link | USB 2 HS ADB gadget (`2207:0006`) · 1000 Mbit Ethernet · Wi-Fi · BLE |
| Security | Optional ATECC608C |
| Depth | Stereo map, or one-camera depth from the picture and the IMU (Jet / Gray / Heat / White) · Fast / Balanced / Fine |
| Host page | Live view, exposure / gain / ISO, IMU rate, HDR, record, calibrate, health |

On the SC233HGS, OX05B1S, and AR0235 stereo images the right picture is CAM0 (`/dev/video24`, `cam_left`, IMU0, `spidev0.0`) and the left picture is CAM1 (`/dev/video32`, `cam_right`, IMU1, `spidev1.0`). On the One SC233HGS image the picture is CAM0 (`/dev/video24`, `cam_left`, IMU0, `spidev0.0`).

## Layout

| Folder | Contents |
| --- | --- |
| `camera/` | Board programs (`ego_stereo.py`, `ego_stereo_ox.py`, `ego_stereo_ar0235.py`, `ox_isp.c`, AR0235 viewer programs, `ego_record.py`, `ego_cam_sync.py`, health, IMU, Wi-Fi, USB), cobot programs (`ego_hitbot.py`, `ego_cobot_cal.py`, `COBOT.md`) and PC programs (`cv_ego_*.py`) |
| `camera-single/` | One SC233HGS board programs, including `cv_ego_pose.py` and the pose RKNN models |
| `sdk/` | Arm GNU Toolchain build scripts and C sources for `libego_stereo`, `libego_scale`, `libego_trig`, `libego_wb`, plus the flash tool source |
| `flash-tool/` | `CameVisionFlash` source, release notes, image catalog |
| `drivers/` | Linux sensor drivers (GPL-2.0) |
| `device-tree/` | Board trees for SC233HGS, AR0235, OX05B1S, and the single SC233HGS board |
| `docs/` | Product, start, flash, hardware, mechanical, optics, software, calibration, NPU algorithms and datasheet (EN / 中文) |

## Release 1.3.7

- One SC233HGS is the 1.3.7 image. The firmware name is `1.3.7`.
- The calibration page shows CAM0 and IMU0, with the same Start, Focus test, and Cobot menu. Manual calibration writes `/userdata/camevision/npu_depth.json` after the 11×8 board is measured at the entered distance. The cobot path calibrates CAM0 only and writes `/userdata/camevision/charuco_calib.json` after a finished solve. The same page runs the fisheye focus test on CAM0.
- Pose detection runs on the NPU. Top is the view from above the hand and marks the arm from the elbow to the fingertips. Wrist is the camera hanging under the wrist and follows the fingers.
- The same Pose, Top, and Wrist controls run on Two SC233HGS. Selecting Pose shows one picture, CAM0, with the dual-camera overlay. The stereo module is [`camera/cv_ego_pose.py`](camera/cv_ego_pose.py).
- The live page leaves stereo millimetre measuring off. The example modules are [`camera/cv_ego_stereo_depth.py`](camera/cv_ego_stereo_depth.py) and [`camera/cv_ego_distance.py`](camera/cv_ego_distance.py). A custom program uses this board's finished `/userdata/camevision/charuco_calib.json`.
- The pose code is on the [NPU algorithms](https://camemake.github.io/CameVision-EGO-Camera/npu.html) page. One SC233HGS uses [`camera-single/cv_ego_pose.py`](camera-single/cv_ego_pose.py). Two SC233HGS firmware name stays `1.3.6`. The flash package remains [V1.3.6](https://github.com/Camemake/CameVision-EGO-Camera/releases/tag/V1.3.6).

## Release 1.3.6

- Two SC233HGS is the new image. The firmware name is `1.3.6`.
- The calibration page has a Cobot path. The cobot holds the camera, faces a 15×11 ChArUco sheet at 40 cm, walks 50 poses, and writes `/userdata/camevision/charuco_calib.json` after both eyes cover the four corner cells.
- The same page has a fisheye focus test. It reads the enhanced ISO 12233 chart at 50 cm: 15 slanted squares, the line wedges, and the two rising scales.
- Cobot control is in [`camera/COBOT.md`](camera/COBOT.md). Manual calibration still writes `/userdata/camevision/npu_depth.json`. The procedure and the screenshots are on the [Calibration](https://camemake.github.io/CameVision-EGO-Camera/calibration.html) page.
- Two AR0235 carries the same calibration page, the 50-pose cobot path, and the fisheye focus test. The AR0235 starting focal length is 639 px.
- Two OX05B1S carries the same calibration page, the 50-pose cobot path, and the fisheye focus test. The OX05B1S starting focal length is 814 px.

## Release 1.3.5

- Four full images: Two SC233HGS, Two OX05B1S, Two AR0235, and One SC233HGS.
- One SC233HGS is CameVision Ego Single Sensor, 1920×1200, one camera and one IMU.
- Single-sensor firmware name `1.3.5`.

## Release 1.3.4

- Three full images: SC233HGS, OX05B1S, and AR0235.
- OX05B1S: 2592×1944 at 10 fps; 1296×972 and 640×480 at 20 fps.
- AR0235: 1920×1200 at 30 fps. This is the image on the AR0235 board.
- Firmware name `1.3.4`.

## Release 1.3.3

- Two full images: SC233HGS and OX05B1S. AR0235 stays a boot image.
- OX05B1S: 2592×1944 at 10 fps; 1296×972 and 640×480 at 20 fps.
- Firmware name `1.3.3`.

## Release 1.3.2

- Exposure, analog gain and digital gain on the live page. ISO = analog × digital × 50. Auto exposure holds a middle brightness.
- Recordings are not written to the eMMC. The PC checks each movie has every frame; the camera frees its copy after transfer.
- The image carries no saved Wi-Fi network. The flash tool writes the network you enter.
- Firmware name `1.3.2`. Camera libraries built with Arm GNU Toolchain 13.2.Rel1 (`sdk/build_camera_libs.cmd`).

## Build

The offline package already has the compiler in `sdk/gcc`. From this repository:

1. Unpack [Arm GNU Toolchain 13.2.Rel1](https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads) (`arm-gnu-toolchain-13.2.rel1-mingw-w64-i686-aarch64-none-linux-gnu.zip`) into `sdk/gcc`. Camera glibc is 2.41.
2. `adb pull /oem/usr/lib/librga.so sdk/lib/librga.so`
3. `sdk\build_camera_libs.cmd` → libraries in `sdk\out`
4. `sdk\build_flash_tool.cmd` (needs `csc.exe` from .NET Framework 4 and the WebView2 DLLs from the offline package next to `flash-tool/CameVisionFlash.cs`)

Python programs need no build step.

## Package vs this git tree

The [V1.3.6 offline package](https://github.com/Camemake/CameVision-EGO-Camera/releases/tag/V1.3.6) is what you flash and rebuild with. It already includes:

- Maskrom disk images (`camevision_boot_*.img`, `oem_noko.img`, `rootfs_bootstable.img`, `userdata.img`, SPL loader)
- Wi-Fi firmware and modules (SWT6621), other `.ko` overlays, IQ files
- NPU depth models (`.rknn`)
- Vendor libraries used on the board (including `librga.so`) and the Arm GNU Toolchain under `sdk/gcc`
- Flash tool, host Python, and the editable camera / PC programs

This GitHub tree keeps the editable sources and docs (Python, C, device trees, drivers, flash-tool source, wiki). It does not duplicate those large vendor binaries in git. Edit and compile against the offline package; use this repository as the source view and documentation.

## License

MIT, see [LICENSE](LICENSE). Drivers under `drivers/` are GPL-2.0 as marked in each file.

Camemake [camemake.eu](https://www.camemake.eu) · sales@camemake.com
