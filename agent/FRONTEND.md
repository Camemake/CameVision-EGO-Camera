# Frontend

The shipped viewer is the HTML inside `camera/ego_stereo.py`, served at port 8081. A custom frontend can replace that page or sit beside it.

## Where the page runs

Port 8081 does not allow a browser on another origin to read the responses. Choose one of these:

- Serve the custom page from the camera, on the camera address, port 8081 or another port on the same host.
- Serve the custom page from a host program that proxies `/stat`, `/snap0`, `/cfg`, and the other routes.
- Use a desktop program. A desktop program can call `http://127.0.0.1:8081` directly after the ADB forward.

Port 8083, the IMU JSON, sends `Access-Control-Allow-Origin: *`.

## Live pictures

| Need | Route |
| --- | --- |
| One still from the right picture | `GET /snap0` |
| One still from the left picture | `GET /snap1` |
| Moving preview | `GET /ov0` and `GET /ov1` (MJPEG) |
| Depth picture | `GET /depth` or `GET /snapx` |
| Rates | `GET /stat` |

A JPEG starts with FFD8 and ends with FFD9. The SOF size is the size selected on the page. A 16:10 frame in a pane may show dark side bars. The JPEG size is still the selected size.

On a stereo page, show CAM0 as the right picture and CAM1 as the left picture. Swap exchanges the pictures. Each IMU stays with its picture.

Turn 0, 90, 180, and 270 rotates the pictures. The recording uses the same turn.

## Controls

Read `GET /cfg` when the page opens. Write changes with `POST /cfg`. Read exposure with `GET /ae`. Write one exposure field at a time with `POST /ae`.

The line under the title names the selected size, the selected frame rate, and the save folder.

English and 中文 are both on the shipped page. `lang` in `/cfg` is `en` or `zh`.

## IMU

Poll `GET /imu` on port 8081, or `GET /` on port 8083. For a sample stream, use `GET /pull?seq=N&imu=both` on port 8083 and keep the returned `seq`.

## Recording buttons

- PC Record: `POST /record/start`, then `POST /record/stop`.
- SD Record: `POST /record/sd/start`. Leave the control on Writing until `/record/stat` shows the write has finished.
- After a stop, `/stat` changes again between two reads and the live picture returns.

## Depth page

Depth is one map, not a mosaic. It uses the same turn as the colour picture. Colour, accuracy, rate, and size are fields on `/cfg`. The calibration page is `/cal`. `GET /stat` returns five fixed readings in `depth_points`. The live depth picture does not draw those points. `camera-single/cv_ego_distance.py` reads them. On One SC233HGS, Fine depth runs the CAM0 NPU models. A finished cobot calibration makes those readings millimetres. The top menu Pose switch starts off. Top is the view from above the hand and draws elbow-to-fingertip pose. Wrist is the camera hanging under the wrist and draws the fingers. `GET /pose` returns those landmarks and `mode`. `POST /cfg` with `pose=1` or `pose=0` sets the switch. `pose_mode=top` or `pose_mode=wrist` sets the mode. The pose code is in [NPU.md](NPU.md).

On Two SC233HGS the same Pose, Top, and Wrist controls sit on the stereo page. Selecting Pose shows one picture, CAM0, with the dual-camera overlay. Cameras returns the two eye pictures. The live page leaves stereo millimetre measuring off. The example is `camera/cv_ego_distance.py`.

## Check a frontend

- The page loads through the ADB forward at `http://127.0.0.1:8081/` or through the custom host.
- Both eyes update on a stereo image. Cover one lens and only that eye goes dark.
- Changing size or FPS changes the line that names the selection, and the JPEG SOF matches the selection.
- A recording started from the page produces the files in [RECORD.md](RECORD.md).
