# NPU algorithms

The RV1126B NPU runs the on-board models. Pose detection is the first algorithm in this guide. It runs on One SC233HGS and on Two SC233HGS. The product page is [NPU algorithms](https://camemake.github.io/CameVision-EGO-Camera/npu.html).

## Files

| File | Role |
| --- | --- |
| `camera-single/cv_ego_pose.py` | Loads the models and runs Top or Wrist inference on One SC233HGS |
| `camera/cv_ego_pose.py` | The same pose module on Two SC233HGS |
| `camera-single/ego_stereo.py` | One SC233HGS live page, `pose_loop`, `GET /pose`, overlay |
| `camera/ego_stereo.py` | Two SC233HGS live page, `pose_loop`, `GET /pose` |
| `camera/cv_ego_stereo_depth.py` | Example: rectifies CAM0 and CAM1 with this board's `charuco_calib.json` and returns millimetres |
| `camera-single/models/yolov8n-pose.rknn` | Body pose, 640×640 |
| `camera-single/models/palm_detection.rknn` | Palm detector, 192×192 |
| `camera-single/models/handpose.rknn` | 21 hand landmarks, 224×224 |
| `camera/models/` | The same three pose RKNN files for the stereo tree |

On the camera the models sit in `/userdata/models`. The runtime is `/oem/usr/lib/librknnrt.so`.

## Modes

Pose starts off. `POST /cfg` with `pose=1` turns it on.

- `pose_mode=top`: view from above the hand. Body pose finds each elbow and wrist. The hand model finds the fingers. Search crops the wrist and a short step along the forearm, and tries the last successful rotation, then 0° and 180°. Each unlocked arm gets a share of the frame hand-model budget. A hand is kept only when the fingers stay on that hand and the fingertips stay near the forearm line. After a hand locks, the next frames track that hand from its last position and the current wrist, and the forearm wrist follows the hand. The body model runs again while the picture is moving, and it is held for a few frames while the picture is still. While the picture is still and the lock is valid, the published pose stays fixed. When the picture moves, a missing hand is searched on that frame and a hand that is no longer found is dropped on that frame.
- `pose_mode=wrist`: camera hanging under the wrist, the bottom view of the fingers. The elbow is out of view. The hand model follows the fingers. If the hand is not found, the pose is cleared on that frame. While the picture is still, the published hand stays fixed.

`GET /pose` returns the landmarks, `on`, and `mode`. Pose decodes the live JPEG at half size, runs on the turned picture, and `turn_pose` maps the landmarks back to the raw CAM0 picture.

On Two SC233HGS the same Top and Wrist modes run on CAM0. Selecting Pose shows one picture: CAM0 with the dual-camera overlay. The live page leaves stereo millimetre measuring off. The example code is `camera/cv_ego_stereo_depth.py` and `camera/cv_ego_distance.py`. A custom program can start `stereo_measure_loop` or run that module with this board's finished `/userdata/camevision/charuco_calib.json`. Do not invent a calibration file.

## Develop

```text
from cv_ego_pose import PoseNpu

npu = PoseNpu()
pose = npu.infer(bgr, "top")
# bgr already has the page turn
```

Do not open `/dev/video24` from a second process while the live page is running. Read the live page, or stop only that one process, run the model, then start `/userdata/camevision-stereo.sh` again. Leave `ego_led_status.py` running.

A new NPU algorithm can load another RKNN file from `camera-single/models/` and publish its result on HTTP beside `GET /pose`.
