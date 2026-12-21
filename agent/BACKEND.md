# Backend

A backend is any host program that talks to the camera and serves other programs. The camera already exposes HTTP. The backend does not need to replace `ego_stereo.py`.

## Smallest backend

1. Keep ADB connected, or use the camera Wi-Fi address.
2. Read `GET /stat`, `GET /snap0`, `GET /snap1`, `GET /imu`, and `GET /cfg`.
3. Change settings with `POST /cfg` and `POST /ae`.
4. Start and stop recordings with the record routes in [API.md](API.md).

Example in Python, standard library only:

```python
import json
import urllib.request

base = "http://127.0.0.1:8081"

def get(path):
    with urllib.request.urlopen(base + path, timeout=2) as resp:
        return resp.read()

stat = json.loads(get("/stat"))
jpeg = get("/snap0")
assert jpeg[:2] == b"\xff\xd8" and jpeg[-2:] == b"\xff\xd9"
```

Forward the ports first. See [START.md](START.md).

## What to store

A take is a folder. The file list is in [RECORD.md](RECORD.md). Store the folder as written. Pair each frame time with the IMU samples from the same eye.

The chip serial is the device serial. Read it from the recording `manifest.json` field `device_serial`, or from ADB.

## Recording path

PC Record is a stream from the camera to the host. `camera/cv_ego_record_host.py` listens on `127.0.0.1:8091`. The camera reaches that listener through `adb reverse`. A second path is `adb forward tcp:8092 tcp:8091`.

A custom backend can:

- Call `POST /record/start` and let the existing host recorder write the folder.
- Or receive the record stream itself. The packet magic is `EGOR`. `camera/ego_record.py` and `camera/cv_ego_record_host.py` are the reference.

SD Record stays on the card at `/mnt/sdcard/recordings`. Copy the folder off with ADB after the Writing state ends.

## Several cameras

Each camera has its own chip serial and its own ADB device. Forward each camera to its own host ports:

```text
adb -s <serial-a> forward tcp:8081 tcp:8081
adb -s <serial-b> forward tcp:18081 tcp:8081
```

One dual-camera board is the master clock. Other boards follow that master over Bluetooth LE, within 1 ms. Store the master time with each take.

## Health

`GET /health` returns the board checks. A backend can poll it and show the lamp meaning from [PRODUCT.md](PRODUCT.md). The lamp colours come from `ego_led_status.py`.

## Do not

- Do not treat the computer USB connection as a webcam unless UVC was selected before the flash.
- Do not write recordings onto the camera eMMC.
- Do not invent a ROS topic. This release has no ROS driver.
