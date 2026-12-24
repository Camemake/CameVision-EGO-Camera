# Cobot control

Release 1.3.6 adds cobot calibration on the Two SC233HGS image, the Two AR0235 image, and the Two OX05B1S image. Release 1.3.7 adds the same cobot path on One SC233HGS. The camera serves the pictures, the calibration page, and the IMU JSON. The cobot programs run on the PC. Two SC233HGS and One SC233HGS start the fisheye solve at 597 px. Two AR0235 starts it at 639 px. Two OX05B1S starts it at 814 px.

The host measures the slide and approach this board-center pose can make, then builds the path from that stroke. The camera slides in the camera frame on both sides, moves to the closest reachable approach so the sheet reaches the corner cells, then returns near 40 cm for the tilts. If an edge cell or a corner cell is still empty, the host steers the sheet from the live picture. The camera tip may turn in pitch, yaw, and roll to reach that cell, and joints 1 through 5 may unfold while the elbow stays on the taught side. A short slide is not treated as reaching that cell. After each move, joint 6 turns the picture horizontal. Mid-run leveling does not rewrite the saved board center. After the path, corner cells 0, 4, 20, and 24 must be covered. On a stereo image both eyes must cover those cells. On One SC233HGS, CAM0 must cover those cells, and the saved file is the CAM0 fisheye intrinsic. If a corner cell is still empty, the previous `charuco_calib.json` is kept. The focus test is on the same calibration page and is not part of the cobot solve. Depth in millimetres still uses the manual NPU file.

The calibration procedure is on the [Calibration](https://camemake.github.io/CameVision-EGO-Camera/calibration.html) page.

| File | Role |
| --- | --- |
| `camera/ego_hitbot.py` | Hitbot / Fairino XML-RPC client |
| `camera/ego_cobot_cal.py` | ChArUco cobot calibration host on `127.0.0.1:8082` |
| `camera/ego_calib.html` | Calibration page, including the Cobot panel |
| `camera/cv_ego_autostart.py` | Starts the cobot host when `tools/ego_cobot_cal.py` is present |
| `camera/ego_cobot_example.py` | Read joints, flange, fault, and soft limits. Does not move the arm |

In the offline package these files sit in `tools/`.

## Link

The controller is `192.168.58.2`, XML-RPC port `20003`. The PC Ethernet address must be on `192.168.58.0/24`. This bench uses `192.168.58.6`.

Use one XML-RPC client. A second client while the calibration host is polling can make port 20003 refuse or time out. Ping can still answer while 20003 is down. Do not scan the controller ports.

The calibration host finds ADB from `ADB`, `CAMEVISION_ADB`, `PATH`, or `host/adb.exe`. It uses the only camera in `adb devices`. If more than one camera is connected, set `CAMEVISION_SERIAL`.

The camera page needs the live forward. The IMU port is used for roll:

```text
adb forward tcp:8081 tcp:8081
adb forward tcp:8083 tcp:8083
```

```text
python tools/ego_cobot_example.py
python tools/ego_cobot_cal.py
```

The calibration page is `http://127.0.0.1:8081/cal` after the ADB forward. The Cobot panel talks to `http://127.0.0.1:8082`.

## Read the arm

`ego_cobot_example.py` connects, prints the current joints, flange, fault, and soft limits, and exits. Stop it before the calibration host connects.

```python
from ego_hitbot import Hitbot, fault_text

robot = Hitbot("192.168.58.2")
info = robot.connect()
print(info["joints"], info["flange"], info["fault"], fault_text(info["fault"]))
print(info["limits"])
```

## Move the arm

A programmed move needs the robot prepared. `prepare` stops the current motion, clears a resettable fault, leaves drag teach, sets automatic mode, and enables the robot.

```python
from ego_hitbot import Hitbot

robot = Hitbot("192.168.58.2")
robot.connect()
robot.prepare()
joints = robot.joints()
robot.move_joints(joints, speed=28.0)
```

`move_joints` keeps joint 6 on the short turn, pulls the target 0.5° inside the soft limits, computes the flange pose with `GetForwardKin`, and calls `MoveJ`. Speed 28 and acceleration 100 are the calibration values. Blend `-1` waits until the arm arrives.

`move_pose` solves inverse kinematics from a flange pose and a joint reference, then calls `move_joints`.

To hand-guide, call `release`. To lock the pose again, call `hold`.

```python
robot.release()
# hand-guide
robot.hold()
```

`stop` sets the abort flag and sends `StopMotion` on a separate XML-RPC link, so a blocked `MoveJ` cannot hide Stop. `halt` sends `StopMotion` on the main link and does not mark a calibration run stopped.

## Controller calls used by `Hitbot`

| Call | Use |
| --- | --- |
| `GetJointSoftLimitDeg` | Live soft limits. Argument `1` |
| `GetActualJointPosDegree` | Joint angles, degrees. Argument `1` |
| `GetActualToolFlangePose` | Flange pose, millimetres and degrees, ZYX Euler. Argument `1`. Tool 0 is the flange |
| `GetRobotErrorCode` | Fault. The client stores `[code, main, sub]` |
| `GetRobotMotionDone` | Motion finished |
| `GetSoftwareVersion` | Controller and firmware strings, read by the calibration host on connect |
| `GetSDKVersion` | SDK string, read by the calibration host on connect |
| `StopMotion` | Stop the current move |
| `ResetAllError` | Clear a resettable fault |
| `Mode(0)` | Automatic mode. Call `StopMotion` first if a move is still marked not done |
| `Mode(1)` | Manual mode, used before drag teach |
| `RobotEnable(1)` | Enable the arm |
| `DragTeachSwitch` | `1` release, `0` hold |
| `IsInDragTeach` | Drag state |
| `GetInverseKinRef` | Inverse kinematics. Flag `0`, flange pose, joint reference |
| `GetForwardKin` | Forward kinematics from a joint target |
| `MoveJ` | Joint move |

`MoveJ` arguments in this client are joint target, flange target, tool 0, user 0, speed, acceleration, 100, empty external axis `[0, 0, 0, 0]`, blend `-1`, 0, and a zero offset of six values.

The XML-RPC address is `http://<controller>:20003`. A result whose first value is not 0 is a failed call.

## Soft limits and faults

Factory soft limits, replaced by `GetJointSoftLimitDeg` after connect:

| Joint | Soft limit | Mechanical stop used by the client |
| --- | --- | --- |
| 1 | −175° to 175° | −179° to 179° |
| 2 | −265° to 85° | −269° to 89° |
| 3 | −150° to 150° | −152° to 152° |
| 4 | −265° to 85° | −269° to 89° |
| 5 | −175° to 175° | −179° to 179° |
| 6 | −360° to 360° | −360° to 360° |

Inverse-kinematics candidates are also checked with a 0.5° margin inside the soft limits.

`MoveJ` targets are kept inside the soft limits. A PTP joint command past the limit is fault `1-17`. A joint past its soft stop is fault `3-1` to `3-6`.

Fault `4-1` to `4-6` is a collision on that axis. Fault `4-7` is an end collision. Clear the cause, then `ResetAllError`. A collision does not retry the same move.

Joint 6 can read near `+180` or near `−180` for almost the same wrist angle. A raw move from one reading to the other is a full wrist turn. `nearest_wind` keeps each joint on the short turn that stays inside its soft limits. The client refuses a joint 6 command more than 170° from the current angle.

`MoveJ` return `14` is interface execution failed. Return `101` is robot not enabled; the client calls `prepare` and tries that move once more. Return `185` is a fault signal; motion stopped.

If a non-collision `MoveJ` fails, the client resets the fault and retries once at 0.6 of the speed, and not below speed 12.

## Motion rules in this client

- Calibration speed is 28. Approach and leveling speed is 35. Acceleration is 100.
- `prepare` sends `StopMotion`, clears a fault, leaves drag teach, sets `Mode(0)`, and enables the robot.
- `release` stops, clears a fault, sets `Mode(1)`, and turns drag teach on.
- `hold` turns drag teach off and calls `prepare`.
- A target closer than 0.5° on every joint is treated as already there.
- A move is finished when every joint is within 0.6° and motion is done, or when every joint is within 0.35°.
- If motion is done, the arm has started moving, and a joint is still 0.6° or more from the target, the client raises `move stopped before the target`.

## Calibration host routes

The host listens on `127.0.0.1:8082`. POST bodies are JSON.

| Route | Action |
| --- | --- |
| `GET /cobot/stat` | Status, joints, fault, detection, saved result |
| `POST /cobot/connect` | Connect. Body may set `host` |
| `POST /cobot/disconnect` | Drop the link. The arm stays where it is |
| `POST /cobot/release` | Drag teach |
| `POST /cobot/hold` | Leave drag teach and enable motion |
| `POST /cobot/save-rest` | Save the current pose as rest |
| `POST /cobot/save-center` | Save the current pose as board center |
| `POST /cobot/suggest-center` | Compute a facing pose at 40 cm. Send `{"move": true}` to move and save |
| `POST /cobot/goto-rest` | Move to rest |
| `POST /cobot/goto-center` | Level the camera, then move to board center |
| `POST /cobot/level` | Level the camera with joint 6 |
| `POST /cobot/board` | Change the chart fields. Distance stays 400 mm |
| `POST /cobot/start` | Run the pose list and solve |
| `POST /cobot/stop` | Stop and hold the current pose |

A finished solve writes `charuco_calib.json` on the PC and on the camera. The camera copies are `/userdata/charuco_calib.json` and `/userdata/camevision/charuco_calib.json`. The previous copy is `/userdata/camevision/charuco_calib.bak.json`. Taught poses for that cell are `cobot_cal_state.json`. Do not copy one cell’s taught joints into another cell as a default.
