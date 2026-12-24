# NPU algorithms

The RV1126B NPU runs the on-board models. Pose detection is the first algorithm in this guide. It is release 1.3.7 on One SC233HGS. The product page is [NPU algorithms](https://camemake.github.io/CameVision-EGO-Camera/npu.html).

## Files

| File | Role |
| --- | --- |
| `camera-single/cv_ego_pose.py` | Loads the models and runs Top or Wrist inference |
| `camera-single/ego_stereo.py` | Live page, `pose_loop`, `GET /pose`, overlay |
| `camera-single/models/yolov8n-pose.rknn` | Body pose, 640×640 |
| `camera-single/models/palm_detection.rknn` | Palm detector, 192×192 |
| `camera-single/models/handpose.rknn` | 21 hand landmarks, 224×224 |

On the camera the models sit in `/userdata/models`. The runtime is `/oem/usr/lib/librknnrt.so`.

## Modes

Pose starts off. `POST /cfg` with `pose=1` turns it on.

- `pose_mode=top`: view from above the hand. Body pose finds each elbow and wrist. The hand model finds the fingers.
- `pose_mode=wrist`: camera hanging under the wrist, the bottom view of the fingers. The elbow is out of view. The hand model follows the fingers. A grab can hide part of the hand.

`GET /pose` returns the landmarks, `on`, and `mode`. Pose runs on the turned picture. `turn_pose` maps the landmarks back to the raw CAM0 picture.

## Develop

```text
from cv_ego_pose import PoseNpu

npu = PoseNpu()
pose = npu.infer(bgr, "top")
# bgr already has the page turn
```

Do not open `/dev/video24` from a second process while the live page is running. Read the live page, or stop only that one process, run the model, then start `/userdata/camevision-stereo.sh` again. Leave `ego_led_status.py` running.

A new NPU algorithm can load another RKNN file from `camera-single/models/` and publish its result on HTTP beside `GET /pose`.
