# Programs on the camera

User programs live in `/userdata`. That directory stays after power is removed. The root filesystem is read-only.

## Sign in

During flash, turn on SSH admin and set a user and a password. The user can sign in. Root receives the same password.

```text
ssh camevision@<camera>
mkdir -p /userdata/home/camevision/bin
```

`/userdata/camevision/admin.conf` stores the admin name. It does not store the password.

To change a system file:

```text
ssh root@<camera>
mount -o remount,rw /
# edit, then:
sync
```

From the SSH user, `/usr/bin/cv-admin` opens a root shell.

ADB is enough for most work:

```text
adb shell
adb push my_app.py /userdata/my_app.py
```

## Start a program

Python on the camera:

```text
PYTHONPATH=/userdata/pylib python3 /userdata/my_app.py
```

`/userdata/pylib` holds numpy and OpenCV used by the live page.

A program that should run at boot can be called from the end of `/userdata/camevision-stereo.sh`. That script starts `ego_stereo.py`. Leave `ego_led_status.py` running.

Restart only the live page:

```text
ps | grep ego_stereo.py
kill <that pid>
/userdata/camevision-stereo.sh
```

Do not stop every Python process. The lamp program, the IMU program, and the live page are separate.

## Use the cameras from your own program

The live page already owns the ISP path while it is running. A second program that opens `/dev/video24` or `/dev/video32` will fight that page.

For a custom capture program, stop the live page first, then open the V4L2 nodes. CAM0 is `/dev/video24`. CAM1 is `/dev/video32`. After a stream start, both mounted SC233HGS sensors read `horizontal_flip=1` and `vertical_flip=1`. `/proc/rkisp-vir0` shows `AWBGAIN ON`. A stereo image also shows it on `/proc/rkisp-vir2`. One SC233HGS uses the same SC233HGS IQ file as Two SC233HGS, and the 3A prepare finishes before CAM0 starts streaming. Depth on One SC233HGS calculates the second view from CAM0 and IMU0.

For a program that should leave the live page running, read pictures and IMU samples over HTTP. See [API.md](API.md). On One SC233HGS, pose detection is `camera-single/cv_ego_pose.py`. See [NPU.md](NPU.md).

Native libraries used by the live page:

- `/userdata/libego_stereo.so` or the copy the overlay installed
- `libego_scale.so`, `libego_trig.so`, `libego_wb.so`
- `/oem/usr/lib/librga.so`
- encoder: `/oem/usr/bin/mpi_enc_test`

`LD_LIBRARY_PATH` on the camera includes `/oem/usr/lib` and `/oem/lib`.

## Settings your program can share

Write the same files the page writes, then restart only the live page:

- `/userdata/camevision/viewer.json`
- `/userdata/ego-light.conf`

Or call `POST /cfg` and `POST /ae` and leave the files to the page.

## Wi-Fi

The camera joins the network in `/userdata/wpa_camevision.conf`. `camevision-wifi.sh` reads that file. `GET /wifi` scans. `POST /cfg` with `wifi_ssid` and `wifi_psk` applies a network.

## Bluetooth

`GET /cfg` returns `ble_name` and `ble_on`. `POST /cfg` with `ble_name` and `ble_on=1` or `ble_on=0` saves them. The HCI node is `hci0`.

Multi-camera time sync uses Bluetooth LE. One dual-camera board is the master clock. Dual and single boards stay within 1 ms. Recordings use the master time.
