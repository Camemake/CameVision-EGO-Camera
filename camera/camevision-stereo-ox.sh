#!/bin/sh
# CameVision Ego Release 1 — start live stereo on boot.
# USB stays ADB unless /userdata/camevision-uvc.on was written by the flash tool.
export PATH=/oem/usr/bin:/usr/sbin:/sbin:/usr/bin:/bin
export LD_LIBRARY_PATH=/oem/usr/lib:/oem/lib:$LD_LIBRARY_PATH
export PYTHONPATH=/userdata/pylib
# Clock. China is UTC+8. The sign in the file is inverted: TZ=UTC-8.
# Change the zone in /userdata/ego-time.conf, then restart this script.
if [ -f /userdata/ego-time.conf ]; then
	. /userdata/ego-time.conf
fi
export TZ="${TZ:-UTC-8}"

# Crash dumps were filling the eMMC and disappearing on reboot. Do not write them.
ulimit -c 0
echo '|/bin/false' > /proc/sys/kernel/core_pattern 2>/dev/null || true
rm -f /userdata/core-* /userdata/core.* 2>/dev/null || true
if grep -q 'core-%p' /etc/profile.d/enable_coredump.sh 2>/dev/null; then
	mount -o remount,rw / 2>/dev/null || true
	printf '%s\n' '#!/bin/sh' 'return 0 2>/dev/null || exit 0' > /etc/profile.d/enable_coredump.sh
	mount -o remount,ro / 2>/dev/null || true
fi

# Health reads this file. The OX05B1S release is 1.0.0.
if ! grep -qx '1.0.0' /userdata/firmware-name 2>/dev/null; then
	printf '%s\n' '1.0.0' > /userdata/firmware-name
fi

# boot-start-once: S99ego-stereo and S99_auto_reboot both call this script.
LOCK=/tmp/camevision-stereo.starting
if ! mkdir "$LOCK" 2>/dev/null; then
	exit 0
fi
trap 'rmdir "$LOCK" 2>/dev/null' EXIT

# RV-3028 is rtc0. Load it so logs are not 1970.
[ -e /dev/rtc0 ] && hwclock -s -f /dev/rtc0 2>/dev/null || true

# microSD. The kernel enumerates the card. Mount it. Do not rebind the bus
# and do not format.
if [ -f /userdata/ego_sd.py ]; then
	j=0
	while [ $j -lt 10 ]; do
		[ -e /dev/mmcblk1 ] && break
		j=$((j + 1))
		sleep 1
	done
	PYTHONPATH=/userdata python3 -c 'import ego_sd; ego_sd.ensure(False, False)' \
		>>/userdata/sd-boot.log 2>&1 || true
fi

BC=/userdata/boot_count
n=0
[ -f "$BC" ] && n=$(cat "$BC" 2>/dev/null || echo 0)
n=$((n + 1))
echo "$n" > "$BC"

[ -e /dev/mpp_service ] || insmod /userdata/kmpp-rt52.ko 2>/dev/null || true

# VS6621 STA. Background so the live page does not wait on WPA.
# A copied script can lose its executable bit. Run it with sh anyway.
if [ -f /userdata/camevision-wifi.sh ]; then
	chmod 755 /userdata/camevision-wifi.sh 2>/dev/null || true
	if ! ip -4 addr show wlan0 2>/dev/null | grep -q 'inet '; then
		if ! ps | grep -q '[c]amevision-wifi'; then
			setsid /bin/sh /userdata/camevision-wifi.sh \
				</dev/null >/userdata/wifi-boot.log 2>&1 &
		fi
	fi
fi

if [ -x /userdata/camevision-aiq.sh ]; then
	/bin/sh /userdata/camevision-aiq.sh >>/userdata/aiq-boot.log 2>&1 || true
fi

if [ -f /userdata/ego_imu_hud.py ] && ! ps | grep -q '[e]go_imu_hud'; then
	setsid /usr/bin/python3 /userdata/ego_imu_hud.py \
		</dev/null >/tmp/ego-imu.log 2>&1 &
	echo $! >/tmp/ego-imu.pid
fi

if [ -f /userdata/ego_led_status.py ] && ! ps | grep -q '[e]go_led_status'; then
	setsid /usr/bin/python3 /userdata/ego_led_status.py \
		</dev/null >/tmp/ego-led.log 2>&1 &
	echo $! >/tmp/ego-led.pid
fi

# The OX05B1S driver is not built into this kernel. The video nodes
# still appear, and open returns "No such device" until the module is in.
if [ -f /userdata/ox05b1s.ko ] && ! grep -q '^ox05b1s ' /proc/modules 2>/dev/null; then
	echo "loading ox05b1s"
	insmod /userdata/ox05b1s.ko
	echo "ox05b1s insmod $?"
fi

i=0
while [ $i -lt 40 ]; do
	if [ -e /dev/video24 ] && [ -e /dev/video32 ]; then
		break
	fi
	i=$((i + 1))
	sleep 1
done

if [ ! -f /userdata/ego_stereo.py ]; then
	echo "missing /userdata/ego_stereo.py"
	exit 0
fi
if ! PYTHONPATH=/userdata/pylib python3 -c 'import numpy, cv2' >/dev/null 2>&1; then
	if [ -f /userdata/cv_ego_extract_pylib.py ]; then
		python3 /userdata/cv_ego_extract_pylib.py >>/userdata/pylib-boot.log 2>&1 || true
	fi
fi
if ! PYTHONPATH=/userdata/pylib python3 -c 'import numpy, cv2' >/dev/null 2>&1; then
	echo "pylib missing — depth matcher needs numpy/cv2" >&2
fi
if ps | grep -q '[e]go_stereo'; then
	exit 0
fi
killall v4l2-ctl 2>/dev/null || true
echo "starting ego_stereo $(date 2>/dev/null)"
ulimit -c 0
setsid /usr/bin/python3 /userdata/ego_stereo.py \
	</dev/null >/userdata/ego-stereo.log 2>&1 &
echo $! >/tmp/ego-stereo.pid
echo "pid=$(cat /tmp/ego-stereo.pid)"
if [ -f /userdata/ego-stereo-watch.sh ] && ! ps | grep -q '[e]go-stereo-watch'; then
	chmod 755 /userdata/ego-stereo-watch.sh 2>/dev/null
	setsid /bin/sh /userdata/ego-stereo-watch.sh \
		</dev/null >/tmp/ego-watch.log 2>&1 &
fi
if [ -f /userdata/camevision-uvc.on ] && [ -x /userdata/camevision-uvc-start.sh ]; then
	setsid /bin/sh /userdata/camevision-uvc-start.sh \
		</dev/null >/userdata/cv-uvc-boot.log 2>&1 &
fi
exit 0
