# CameVision EGO 1.3.2

CameVision EGO is a Camemake ODM camera for egocentric and robotic data capture: two hardware-synchronised SC233HGS global-shutter sensors at 1920×1200, one IMU per sensor, and a Rockchip RV1126B on the board. This repository holds the demo software, the firmware scripts, the flash tool source and the published documentation for release 1.3.2.

Documentation: [camemake.github.io/CameVision-EGO-Camera](https://camemake.github.io/CameVision-EGO-Camera/) (also in [`docs/`](docs/)).

The ready-to-use offline package, with the images, the Windows host tools, Python and the compiler, is attached to the [V1.3.2 release](https://github.com/Camemake/CameVision-EGO-Camera/releases/tag/V1.3.2).

## Layout

| Folder | Contents |
| --- | --- |
| `camera/` | Programs that run on the camera (`ego_stereo.py` live page, `ego_record.py`, `ego_cam_sync.py`, health, IMU, Wi-Fi and USB scripts) and the PC programs (`cv_ego_*.py`: flash, install, recording transfer). |
| `sdk/` | Build scripts and C sources for the four camera libraries and the flash tool. |
| `flash-tool/` | Source of `CameVisionFlash.exe`, its release notes and the image catalog. |
| `drivers/` | Linux sensor drivers (GPL-2.0). |
| `device-tree/` | Board device trees for SC233HGS, AR0235 and OX05B1S, written out from the 1.3.2 boot images. |
| `docs/` | Product, start, flash, hardware, mechanical, optics, software and datasheet pages, in English and Chinese. |

## Release 1.3.2

- Picture has Exposure, Analog gain and Digital gain. ISO is analog gain × digital gain × 50. Auto exposure holds a middle brightness.
- No recording is written to the eMMC. The PC checks that each movie has every frame, and the camera frees its copy after the transfer.
- The image carries no saved Wi-Fi network. The flash tool writes the network you enter.
- The firmware name is 1.3.2.
- All four camera libraries are built with the Arm GNU Toolchain 13.2.Rel1 by `sdk/build_camera_libs.cmd`.

## Build

The offline package includes the compiler in `sdk/gcc`. To build from this repository instead:

1. Unpack [Arm GNU Toolchain 13.2.Rel1](https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads), `arm-gnu-toolchain-13.2.rel1-mingw-w64-i686-aarch64-none-linux-gnu.zip`, into `sdk/gcc`. The camera runs glibc 2.41.
2. Copy `librga.so` from the camera: `adb pull /oem/usr/lib/librga.so sdk/lib/librga.so`.
3. Run `sdk\build_camera_libs.cmd`. The libraries land in `sdk\out`.
4. Run `sdk\build_flash_tool.cmd`. It uses `csc.exe` from .NET Framework 4, which ships with Windows. Put `Microsoft.Web.WebView2.Core.dll` and `Microsoft.Web.WebView2.WinForms.dll` from the offline package next to `flash-tool/CameVisionFlash.cs`.

The Python programs need no build step.

## Not in this repository

- PCB schematics. They stay private.
- Recordings and calibration data.
- Disk images, Wi-Fi firmware, kernel modules, NPU models and the vendor libraries on the camera image (Rockchip ISP, encoder, NPU and RGA). These are binaries from their vendors. They are not open source and this repository does not rebuild them. The images are in the offline package.

## License

MIT, see [LICENSE](LICENSE). The drivers in `drivers/` are GPL-2.0, as marked in each file.

Camemake (MOTOSHOT Technology Co., Ltd), Shenzhen. [camemake.eu](https://www.camemake.eu) · sales@camemake.com
