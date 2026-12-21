# Recordings

## Folders

| Button | Where the take is written |
| --- | --- |
| PC Record | `My Recordings` on the computer |
| SD Record | `/mnt/sdcard/recordings` on the camera |
| Phone USB record | `My Recordings/<session>/episode` on the phone |

Each stereo take contains:

| File | Content |
| --- | --- |
| `cam_left.mp4` | CAM0 movie. Right picture. |
| `cam_right.mp4` | CAM1 movie. Left picture. |
| `cam_left.timestamps.jsonl` | One timestamp line per CAM0 frame |
| `cam_right.timestamps.jsonl` | One timestamp line per CAM1 frame |
| `imu_left.jsonl` | IMU samples that belong with `cam_left` |
| `imu_right.jsonl` | IMU samples that belong with `cam_right` |
| `manifest.json` | Session, serial, size, codec, and the camera map |

Single Sensor writes the one camera and the one IMU.

The time base in `manifest.json` is `CLOCK_MONOTONIC_ns`. Pair each frame time with the IMU samples from that eye. Swap keeps each IMU with its picture.

## Frame rate

Count the lines in the timestamp file. The frame rate is that count divided by the timestamp span. Check the span against the wall-clock length of the take. Do not use a stop JSON field named `fps_actual` as the measured rate.

Run a take long enough to hold at least two seconds of pictures. Stop cleanly. Both movies play. The turn matches the page.

## IMU files

During a recording the IMU files grow. After the stop, the IMU sample times overlap the frame times. At 480 Hz the chip stream is near 460 Hz. 240 Hz keeps every second sample. 120 Hz keeps every fourth.

## Card

Leave the card mounted. After SD Record the button stays on Writing until both movies are on the card. Do not format the card. The card size is the size the camera reports, not a remembered number.

## Delete

Delete only the takes the current job created.
