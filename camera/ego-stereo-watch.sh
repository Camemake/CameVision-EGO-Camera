#!/bin/sh
# Bring the live page back if it stops. Do not touch the USB gadget.
export PATH=/oem/usr/bin:/usr/sbin:/sbin:/usr/bin:/bin
export LD_LIBRARY_PATH=/oem/usr/lib:/oem/lib:${LD_LIBRARY_PATH:-}
ulimit -c 0
echo '|/bin/false' > /proc/sys/kernel/core_pattern 2>/dev/null || true
while true; do
	if [ -d /tmp/ego-light-restart.lock ] || [ -d /tmp/camevision-stereo.starting ]; then
		sleep 2
		continue
	fi
	if ! ps | grep -q '[e]go_stereo.py'; then
		sleep 2
		if [ -d /tmp/ego-light-restart.lock ] || [ -d /tmp/camevision-stereo.starting ]; then
			continue
		fi
		if ! ps | grep -q '[e]go_stereo.py'; then
			echo "restart $(date 2>/dev/null)" >>/tmp/ego-watch.log
			ulimit -c 0
			setsid /usr/bin/python3 -u /userdata/ego_stereo.py \
				</dev/null >>/tmp/ego-fg.log 2>&1 &
			sleep 8
		fi
	fi
	# Vendor boot scripts put crash dumps back on the eMMC. Keep them off.
	echo '|/bin/false' > /proc/sys/kernel/core_pattern 2>/dev/null || true
	sleep 3
done
