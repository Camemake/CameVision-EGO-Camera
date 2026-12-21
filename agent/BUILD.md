# Build

Python programs need no compile step. Edit the `.py` files and copy them to the camera.

The camera libraries are C. Build them with Arm GNU Toolchain 13.2.Rel1. The camera glibc is 2.41.

## Compiler

The offline package already has the compiler in `sdk/gcc`.

From a git clone on Windows:

1. Unpack [Arm GNU Toolchain 13.2.Rel1](https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads) (`arm-gnu-toolchain-13.2.rel1-mingw-w64-i686-aarch64-none-linux-gnu.zip`) into `sdk/gcc`.
2. With a camera connected: `adb pull /oem/usr/lib/librga.so sdk/lib/librga.so`
3. `sdk\build_camera_libs.cmd`

The libraries land in `sdk\out`:

| Source | Library | Role |
| --- | --- | --- |
| `sdk/src/camera/stereo_native.c` | `libego_stereo.so` | Frame pump, turn, stereo match, depth paint |
| `sdk/src/camera/ego_scale.c` | `libego_scale.so` | NV12 scale through RGA. Needs `librga.so` at link time. |
| `sdk/src/camera/ego_trig.c` | `libego_trig.so` | Shared trigger |
| `sdk/src/camera/ego_wb.c` | `libego_wb.so` | Right-eye chroma follows the left eye |

`sdk\build_camera_libs.cmd install` builds, then copies the libraries into the offline package sensor folders. Flash or Install from the flash tool puts them on the camera.

The linker cannot open a path longer than 260 characters. Keep the package path short, for example `C:\CameVision`.

On Linux, use the same compiler flags with `aarch64-none-linux-gnu-gcc`:

```text
aarch64-none-linux-gnu-gcc -O3 -shared -fPIC -s -pthread -o libego_stereo.so sdk/src/camera/stereo_native.c
aarch64-none-linux-gnu-gcc -O2 -shared -fPIC -o libego_scale.so sdk/src/camera/ego_scale.c -L sdk/lib -lrga -pthread
aarch64-none-linux-gnu-gcc -O2 -shared -fPIC -pthread -o libego_trig.so sdk/src/camera/ego_trig.c
aarch64-none-linux-gnu-gcc -O2 -shared -fPIC -o libego_wb.so sdk/src/camera/ego_wb.c
```

Copy a rebuilt library to `/userdata` and restart only the live page. See [BOARD.md](BOARD.md).

## Flash tool

`sdk\build_flash_tool.cmd` builds `CameVisionFlash.exe` with `csc.exe` from .NET Framework 4. The WebView2 DLLs from the offline package must sit next to `flash-tool/CameVisionFlash.cs`.

## What this tree does not rebuild

Rockchip ISP, encoder, NPU, and RGA libraries stay on the camera image. Depth models are the `.rknn` files in the offline package. Kernel and device-tree sources are in `drivers/` and `device-tree/`. A full boot image is produced with the board SDK that ships the kernel, outside this git tree.

## Check a build

- The four `.so` files exist in `sdk/out`.
- `libego_scale.so` links only when `sdk/lib/librga.so` is present.
- After the library is on the camera, `/stat` still moves and `/snap0` is still a JPEG of the selected size.
