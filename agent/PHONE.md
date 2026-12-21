# Phone

The published phone app is [CameVision-App](https://github.com/Camemake/CameVision-App) 1.2.11. English is the app language. 中文 can be selected on first start and in Setup.

A new phone app can use the same camera routes. The camera side of the USB phone link is in this repository:

| File | Role |
| --- | --- |
| `camera/ego_phone_gadget.sh` | Prepares USB configuration 2. Configuration 1 stays the computer connection. |
| `camera/ego_phone_link.py` | Phone USB function. Packet magic `EGOR`. |
| `camera/ego_stereo.py` | Preview JPEGs and phone record routes on port 8081 |

## USB

The computer connection stays configuration 1, ADB `2207:0006`. The phone selects configuration 2. Do not unbind a live gadget. `ego_phone_gadget.sh` prepares configuration 2 before the first bind.

Select Phone app before the flash when the phone is the host. Reboot once after that write. Plug the camera into the phone. After the phone is unplugged, the computer connection is still available.

On USB the phone can show the picture, change a setting, and record. SC233HGS records 1920×1200. The folder on the phone is `My Recordings/<session>/episode`, with `cam_left.mp4` and `cam_right.mp4`.

Preview routes used by the phone link:

- `GET /phone/left.jpg`
- `GET /phone/right.jpg`
- `GET /phone/depth.jpg`

Phone record routes on SC233HGS:

- `POST /record/phone/start`
- `POST /record/phone/start-sd`
- `POST /record/phone/stop`

OX05B1S and AR0235 return that phone recording is not enabled on that sensor. A phone app for those images uses the routes that image actually serves. Read `/cfg` and `/record/stat` on the board in front of you.

## Bluetooth

Bluetooth mode starts and stops a recording on the card, then copies or uploads it. The card layout for that path is `camevision/sessions/`. The BLE name and the on/off switch are `ble_name` and `ble_on` on `/cfg`.

## Settings

A setting changed on the phone is stored on the camera. The same fields are on `/cfg` and `/ae`. See [API.md](API.md).

## Check a phone app

- The phone shows a moving picture from the image that was written.
- One setting change is still there after the app reads `/cfg` again.
- A recording plays on the phone.
- After the phone is unplugged, `adb devices` still lists the camera as `2207:0006`.
