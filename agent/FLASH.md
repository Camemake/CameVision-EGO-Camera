# Flash and ADB

Flash from the [V1.3.6 offline package](https://github.com/Camemake/CameVision-EGO-Camera/releases/tag/V1.3.6). The git tree has the flash tool source and the catalog. The disk images are in the package.

## Maskrom

1. Connect USB-C and power the board.
2. Install the USB driver. Windows: `host/DriverAssitant_v5.14`. Linux: `host/linux/99-camevision-rockusb.rules`.
3. Hold BOOT, tap RESET, keep BOOT held.
4. The port is Maskrom `2207:110c` or Loader. After reset it becomes ADB `2207:0006`.

## Write

CameVision Flash writes Two SC233HGS, Two OX05B1S, Two AR0235, or One SC233HGS.

```text
python tools/cv_ego_flash.py --prebuilt --package camevision-ego
```

Package ids:

| Image | Package |
| --- | --- |
| Two SC233HGS | `camevision-ego` |
| Two OX05B1S | `camevision-ego-ox05b1s` |
| Two AR0235 | `camevision-ego-ar0235` |
| One SC233HGS | `camevision-ego-single` |

The write covers loader, env, idblock, U-Boot, boot, userdata, oem, rootfs, and the overlay. Release BOOT when the board starts.

Partition map: [docs/flash.html](../docs/flash.html).

The computer USB connection stays ADB `2207:0006` unless the flash step explicitly selects UVC or the phone.

## After the write

```text
python tools/cv_ego_page.py
python tools/cv_ego_diag.py
```

Read back the product, the configuration, and the chip serial. The serial is the chip serial. A later write does not replace it.

## Overlay only

`camera/cv_ego_overlay_deploy.py` copies the stereo programs over ADB. It does not flash partitions. USB stays ADB. On Two AR0235 it copies the AR0235 live page, `ego_calib.html`, `ego_mtf.py`, and `iso12233.png`. On Two OX05B1S it copies the OX05B1S live page, `ego_calib.html`, `ego_mtf.py`, and `iso12233.png`.

## Stop

Stop when the page does not come back, a JPEG size disagrees with the selection, or a recording is missing a file. Do not flash a second board to hide a failure on the board under test.
