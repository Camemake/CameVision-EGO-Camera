CameVision EGO 1.3.6 sdk

Coding-tool guides: https://github.com/Camemake/CameVision-EGO-Camera/blob/main/agent/START.md

This folder rebuilds the camera libraries and the flash tool on a Windows PC. It needs no internet connection.

Contents

  gcc
      Arm GNU Toolchain 13.2.Rel1 (arm-gnu-toolchain-13.2.Rel1-mingw-w64-i686-aarch64-none-linux-gnu), Windows host,
      64-bit Arm Linux target. The camera runs glibc 2.41, so the libraries it builds load on the camera.
      The linker cannot open paths longer than 260 characters. If a build reports a missing file, move the package
      folder closer to the drive root, for example C:\CameVision.
  src\camera
      stereo_native.c   libego_stereo.so   frame pump, 180 degree turn, stereo block match, depth paint
      ego_scale.c       libego_scale.so    NV12 scaling through the camera's RGA
      ego_trig.c        libego_trig.so     shared trigger for both sensors
      ego_wb.c          libego_wb.so       right eye chroma follows the left eye
  src\flash-tool\CameVisionFlash.cs
      Source of CameVisionFlash.exe.
  lib\librga.so
      Copied from the camera (/oem/usr/lib/librga.so). Only used to link libego_scale.so.

Build the camera libraries

  build_camera_libs.cmd
      Builds the four libraries into sdk\out.
  build_camera_libs.cmd install
      Builds them, then copies them into the sensor folders under build\Camevision_EGO_V1.1\sensors.
      Then open CameVisionFlash.exe and choose Install (or Flash) to put them on the camera.

  The libraries shipped in 1.3.4 were built by this script. libego_scale.so, libego_trig.so and libego_wb.so rebuild byte for byte.

Build the flash tool

  build_flash_tool.cmd
      Builds sdk\out\CameVisionFlash.exe with csc.exe from .NET Framework 4, which is part of Windows.
  build_flash_tool.cmd install
      Builds it and replaces CameVisionFlash.exe in the package folder. Close the flash tool first.

Python programs

  The camera programs (ego_stereo.py, ego_record.py and the rest) and the PC programs (cv_ego_*.py) are plain Python in
  build\Camevision_EGO_V1.1\sensors\sc233hgs-stereo\tools. Edit them there. Install or Flash copies them to the camera.
  The PC side runs on the Python that host\ sets up.

Not included

  Vendor binaries on the camera image (Rockchip ISP, encoder, NPU and RGA libraries) are not open source and are not rebuilt here.
