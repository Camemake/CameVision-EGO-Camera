# HTTP control

The live page is `ego_stereo.py` on port 8081, bound on all addresses. A program on the camera calls `http://127.0.0.1:8081`. A program on the PC calls the same paths after:

```text
adb forward tcp:8081 tcp:8081
adb forward tcp:8083 tcp:8083
```

On Wi-Fi or Ethernet, replace the host with the camera address from `GET /cfg` field `wifi_ip`.

Port 8081 does not send `Access-Control-Allow-Origin`. A browser page on another origin cannot call it directly. Serve the page from the camera, or call the camera from a host program. Port 8083 sends `Access-Control-Allow-Origin: *`.

POST bodies are `application/x-www-form-urlencoded`, except the calibration routes, which take JSON.

## Pictures and status

| Method | Path | Result |
| --- | --- | --- |
| GET | `/` | Live page HTML |
| GET | `/stat` | JSON status. `c0` and `c1` are the camera rates. `pv0` and `pv1` are the preview rates. |
| GET | `/pose` | Elbow, wrist, hand, and finger landmarks on One SC233HGS and Two SC233HGS. `mode` is `top` or `wrist`. `on` is false while the Pose switch is off. |
| GET | `/snap0` | One JPEG from CAM0. Starts with FFD8 and ends with FFD9. |
| GET | `/snap1` | One JPEG from CAM1 on a stereo image |
| GET | `/snapx` or `/depth` | Depth JPEG |
| GET | `/ov0`, `/ov1` | MJPEG of each eye |
| GET | `/xyz` | MJPEG depth |
| GET | `/age` | Age of the latest pictures, in milliseconds |
| GET | `/imu` | Latest IMU JSON, read from port 8083 |
| GET | `/trig` | Shared trigger state |
| GET | `/health` | Health JSON. `?part=` runs one check. |
| GET | `/wifi` | Wi-Fi scan JSON |
| GET | `/cfg` | Current settings |
| POST | `/cfg` | Change settings, then return the new JSON |
| GET | `/ae` | Exposure JSON |
| POST | `/ae` | Change exposure |
| GET | `/phone/left.jpg`, `/phone/right.jpg`, `/phone/depth.jpg` | Phone preview JPEGs |

A JPEG that is not ready returns 204.

`/stat` on SC233HGS includes the selected size and the recording flags. Read the JSON. Do not assume a field that is absent on another image.

## Settings

`GET /cfg` returns:

`fps`, `res`, `rotate`, `swap`, `imu_hz`, `view`, `lang`, `hdr`, `depth_fps`, `depth_color`, `depth_acc`, `depth_res`, `depth_warn`, `depth_rtsp`, `pose`, `pose_mode`, `wifi_ip`, `wifi_ssid`, `ble_on`, `ble_name`, `light`.

`POST /cfg` accepts those names. `wifi_psk` is accepted on POST and is not returned. `lang` is `en` or `zh`. `rotate` is 0, 90, 180, or 270. `imu_hz` is 480, 240, or 120. `view` is `cameras` or `depth`. `depth_color` is `jet`, `gray`, `heat`, or `white`. `depth_acc` is `fast`, `balanced`, or `fine`. `depth_fps` is 10, 15, or 20.

The camera stores the page settings in `/userdata/camevision/viewer.json`. AR0235 uses `/userdata/camevision/ar0235-viewer.json`.

Example:

```text
curl -X POST http://127.0.0.1:8081/cfg -d "fps=30&res=1920x1200"
curl http://127.0.0.1:8081/stat
curl -o cam0.jpg http://127.0.0.1:8081/snap0
```

## Exposure

`POST /ae` fields:

| Field | Meaning |
| --- | --- |
| `auto=1` | Return to the camera exposure |
| `light=50` or `light=60` | Anti-flicker. Saved in `/userdata/ego-light.conf`. |
| `exposure_ms` | Exposure only |
| `again` | Analog gain only |
| `dgain` | Digital gain only |

ISO is analog gain × digital gain × 50. Change one of exposure, gain, or ISO at a time, then read `/ae` back.

## Recording

| Method | Path | Result |
| --- | --- | --- |
| POST | `/record/start` | Start a PC recording |
| POST | `/record/stop` | Stop |
| POST | `/record/sd/start` | Start a microSD recording |
| GET | `/record/stat` | Recording JSON |

PC Record writes `My Recordings` on the computer. The host recorder is `cv_ego_record_host.py`. The camera record port is 8091. The PC reaches it as `127.0.0.1:8092` after `adb forward tcp:8092 tcp:8091`.

SD Record writes `/mnt/sdcard/recordings`. The button stays on Writing until both movies are on the card.

Phone recording routes are `/record/phone/start`, `/record/phone/start-sd`, and `/record/phone/stop`. They are enabled on the SC233HGS stereo program.

## Calibration

| Method | Path | Result |
| --- | --- | --- |
| GET | `/cal` | Calibration page |
| GET | `/cal/stat` | Calibration JSON |
| POST | `/cal/start` | Start. JSON body may set `cols`, `rows`, `square_mm`, `distance_mm`. |
| POST | `/cal/sample` | One sample |
| POST | `/cal/stop` | Finish. Writes `/userdata/camevision/npu_depth.json` when there are enough samples. |
| POST | `/cal/reset` | Clear the calibration file |

Manual stop writes `/userdata/ego_calib.json` and `/userdata/camevision/npu_depth.json`. On Two AR0235, manual stop writes `/userdata/camevision/ar0235-calib.json` and `/userdata/camevision/npu_depth.json`. Reset on Two AR0235 deletes `/userdata/camevision/ar0235-calib.json`. On Two OX05B1S, manual stop writes `/userdata/camevision/ox05b1s-calib.json` and `/userdata/camevision/npu_depth.json`. Reset on Two OX05B1S deletes `/userdata/camevision/ox05b1s-calib.json`.

Cobot calibration runs on the PC at `127.0.0.1:8082`. The procedure and the host routes are on the Calibration page and in `camera/COBOT.md`. A finished cobot solve writes `/userdata/charuco_calib.json` and `/userdata/camevision/charuco_calib.json`.

The focus test is on the same calibration page for Two SC233HGS, Two AR0235, Two OX05B1S, and One SC233HGS. `POST /focus/start` starts it, `GET /focus/stat` reads the fisheye field, and `POST /focus/stop` stops it. The chart is `/iso12233.png`. Two AR0235 `GET /stat` includes `"sensor":"AR0235"`. Two OX05B1S `GET /stat` includes `"sensor":"OX05B1S"`. One SC233HGS `GET /stat` includes `"single": 1`. On that image, manual calibration measures CAM0 square spacing at the entered distance and writes `/userdata/ego_calib.json` and `/userdata/camevision/npu_depth.json`. Depth uses CAM0 and IMU0. The page calculates the second view from CAM0, levels it with IMU0 roll, and matches the pair. `GET /stat` reports `kind` `stereo-imu` while that map is running. After the cobot calibration file exists, Fine depth reports `kind` `npu-fine`, and depth `GET /stat` includes `depth_center_mm`. Depth `GET /stat` also includes `depth_points`, five fixed readings, and `depth_point_unit`. After that file, the unit is `mm`. The live depth picture does not draw those points. `camera-single/cv_ego_distance.py` reads them. On One SC233HGS, Pose starts off. `POST /cfg` with `pose=1` turns it on. `pose_mode=top` is the view from above the hand. `pose_mode=wrist` is the camera hanging under the wrist. `GET /pose` then returns the landmarks and the active `mode`. The pose code is in [NPU.md](NPU.md). The cobot host reads `/snap0` and IMU0 on that image and writes `/userdata/camevision/charuco_calib.json` only after a finished CAM0 solve. Depth in millimetres uses that file and IMU0.

## IMU port 8083

| Path | Result |
| --- | --- |
| `GET /` | Latest sample for each IMU |
| `GET /pull?seq=N&imu=both` | Samples after `seq`. Also `imu=0` or `imu=1`. |

Latest sample fields include `ax`, `ay`, `az`, `gx`, `gy`, `gz`, `read_hz`, `cam`, `bus`, `t_mono_ns`, `t_unix_ns`, `t_iso`. Gyro values on this JSON are degrees per second. Each IMU stays with its camera: IMU0 with CAM0, IMU1 with CAM1.

## Depth RTSP

Turn on Depth webcam, then open:

```text
rtsp://<camera-ip>:8554/depth/<fast|balanced|fine>/<jet|gray|heat|white>
```

## Files a program can read on the camera

| Path | Content |
| --- | --- |
| `/userdata/camevision/viewer.json` | Page settings |
| `/userdata/ego-light.conf` | Light, exposure, gain |
| `/userdata/firmware-name` | Firmware name |
| `/userdata/camevision/npu_depth.json` | Calibration, only after a finished calibration |
| `/mnt/sdcard/recordings` | Card recordings |
