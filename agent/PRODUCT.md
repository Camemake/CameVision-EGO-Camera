# Product

## Boards

| Product | Code | Image name | Cameras |
| --- | --- | --- | --- |
| CameVision EGO | CV-EGO01-OS-SC | Two SC233HGS | 2 × SC233HGS, 1920×1200 |
| CameVision EGO | CV-EGO01-OS-OX | Two OX05B1S | 2 × OX05B1S, 2592×1944 |
| CameVision EGO | CV-EGO01-OS-AR | Two AR0235 | 2 × AR0235, 1920×1200 |
| CameVision Ego Single Sensor | CV-EGO01-SS-SC | One SC233HGS | 1 × SC233HGS, 1920×1200 |

The same flash tool writes each image. The catalog is `flash-tool/catalog/products.json`.

The kit also names SC132GS, AR0234, Kaimou GS2.3, and AMS220. The released images are the four rows above.

## Rates

| Image | Live size and rate |
| --- | --- |
| Two SC233HGS and One SC233HGS | 1920×1200 at 15, 24, 30, or 60 fps. Also 1280×800 and 960×600. |
| Two OX05B1S | 2592×1944 at 10 fps. 1296×972 and 640×480 at 20 fps. |
| Two AR0235 | 1920×1200 at 30 fps. Also 1280×800 and 960×600. |

120 fps is not a live-page setting.

## Eye map

On every stereo image:

| Picture on the page | Role | Device | Recording file | IMU | SPI |
| --- | --- | --- | --- | --- | --- |
| Right | CAM0 | `/dev/video24` | `cam_left.mp4` | IMU0 | `/dev/spidev0.0` |
| Left | CAM1 | `/dev/video32` | `cam_right.mp4` | IMU1 | `/dev/spidev1.0` |

The file names `cam_left` and `cam_right` follow the camera role. The right pane is CAM0. Swap on the live page exchanges the pictures and keeps each IMU with its picture.

On One SC233HGS the picture is CAM0, `/dev/video24`, `cam_left`, IMU0, `/dev/spidev0.0`.

Baseline on the stereo board is 75.0 mm.

## Silicon

| Part | Where |
| --- | --- |
| RV1126B | Dual ISP, NPU, Mali GPU, MPP encoder, 1 GB DDR4, 16 GB eMMC |
| Kernel | `6.1.141-rt52` |
| SC233HGS control | I2C 0x30. CAM0 is I2C3. CAM1 is bit-banged. |
| OX05B1S and AR0235 control | I2C 0x36 |
| IMU | LSM6DSVQTR, SPI, up to 480 Hz. 240 Hz keeps every second sample. 120 Hz keeps every fourth. |
| RTC | RV-3028-C7, I2C2 0x52 |
| Wi-Fi and Bluetooth | VS6621S80. Wi-Fi on SDIO, Bluetooth HCI on UART2, `hci0` |
| Ethernet | 1000 Mbit |
| Storage | eMMC and microSD. Recordings go to the PC or the card. |
| USB | ADB gadget `2207:0006` on the computer connection |

Frame times and IMU times use `CLOCK_MONOTONIC_ns`. The RV-3028 sets the system clock.

Both eyes share one trigger edge. FSYNC is GPIO4_A1 and GPIO4_A0. EFSYNC is GPIO6_C2 and GPIO6_C3.

Each board can be the master clock or a slave. One dual-camera board is the master. Bluetooth LE carries the master time to every dual and single board. At boot the master gives the current master time. A slave sends a short ping every 30 seconds. The cameras stay within 1 ms. Recordings use the master time.

## Software already on the camera

| Program | Role |
| --- | --- |
| `ego_stereo.py` | Live page and HTTP control on port 8081. OX05B1S uses `ego_stereo_ox.py`, which serves `/cal` and `/focus`. Two AR0235 uses the AR0235 live page, which serves `/cal` and `/focus`. |
| `ego_imu_hud.py` | IMU samples on port 8083 |
| `ego_record.py` | Recording |
| `ego_led_status.py` | Lamp |
| `ego_health.py` | Health checks, also `GET /health` |
| `ego_depth_rtsp.py` | Depth RTSP on port 8554, when Depth webcam is on |
| `ego_phone_link.py` | Phone USB link |
| `camevision-stereo.sh` | Starts the live page |

PC programs are the `cv_ego_*.py` files.

## Lamp

`ego_led_status.py` owns the lamp.

| Colour | Meaning |
| --- | --- |
| White | Booting. USB is not up. |
| Blue | USB is up. Waiting for pictures. |
| Red | The page is up and there are no pictures. |
| Yellow | Pictures are moving, and a camera or an IMU is missing. |
| Cyan | Cameras and IMUs are up. Wi-Fi is not associated. |
| Green | Cameras, IMUs, and Wi-Fi are up. |
| Magenta | Recording. |

On Single Sensor the same program reports the one camera and the one IMU.
