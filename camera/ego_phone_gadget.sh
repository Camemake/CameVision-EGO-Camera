#!/bin/sh
# Second USB configuration for the phone.
#
# Configuration 1 is left as the computer path:
#   Ego  — ADB, so the PC tool keeps working
#   Single — the working UVC webcam
# Configuration 2 is a vendor bulk function. The phone selects it.
# This script must run before the first UDC bind. It does not unbind a
# live gadget (that wedges dwc3 on this SoC).
#
#   ego_phone_gadget.sh prepare
#   ego_phone_gadget.sh install
#   ego_phone_gadget.sh status

G=/sys/kernel/config/usb_gadget/rockchip
READY=/tmp/ego-phone-ffs.ready
PIDFILE=/tmp/ego-phone-link.pid
LOG=/userdata/ego-phone-usb.log
LINK=/userdata/ego_phone_link.py

log() {
	echo "$(cat /proc/uptime 2>/dev/null) $*" >> "$LOG"
}

prepare() {
	[ -d "$G/configs/b.1" ] || {
		log "prepare: no config b.1"
		exit 0
	}
	cur=$(cat "$G/UDC" 2>/dev/null)
	if [ -n "$cur" ]; then
		log "prepare: UDC already bound ($cur) — not rebinding"
		exit 0
	fi
	[ -f "$LINK" ] || {
		log "prepare: $LINK missing"
		exit 0
	}
	mkdir -p "$G/functions/ffs.phone"
	mkdir -p "$G/configs/b.2/strings/0x409"
	echo "CameVision phone" > "$G/configs/b.2/strings/0x409/configuration"
	echo 500 > "$G/configs/b.2/MaxPower"
	echo 0x80 > "$G/configs/b.2/bmAttributes" 2>/dev/null || true
	mkdir -p /dev/usb-ffs/phone
	if ! mountpoint -q /dev/usb-ffs/phone 2>/dev/null; then
		mount -t functionfs phone /dev/usb-ffs/phone || {
			log "prepare: functionfs mount failed"
			exit 0
		}
	fi
	rm -f "$READY"
	if [ -f "$PIDFILE" ] && kill -0 "$(cat "$PIDFILE")" 2>/dev/null; then
		kill "$(cat "$PIDFILE")" 2>/dev/null || true
		sleep 0.2
	fi
	PY=python3
	command -v python3 >/dev/null 2>&1 || PY=python
	setsid "$PY" "$LINK" ffs >>"$LOG" 2>&1 &
	echo $! > "$PIDFILE"
	i=0
	while [ "$i" -lt 40 ]; do
		[ -f "$READY" ] && break
		sleep 0.1
		i=$((i + 1))
	done
	if [ ! -f "$READY" ]; then
		log "prepare: phone descriptors not ready — computer config only"
		exit 0
	fi
	ln -sfn "$G/functions/ffs.phone" "$G/configs/b.2/f1"
	# Leave bcdUSB alone. The computer gadget is USB 2 (0x0200). Raising it
	# before bind can stop Windows from enumerating the ADB device.
	log "prepare: config b.2 linked, bcdUSB unchanged"
	exit 0
}

install() {
	S50=/etc/init.d/S50usbdevice
	[ -f "$S50" ] || {
		echo "no $S50"
		exit 1
	}
	mount -o remount,rw / 2>/dev/null || true
	cp -n "$S50" /userdata/S50usbdevice.before-phone 2>/dev/null || cp "$S50" /userdata/S50usbdevice.before-phone
	if grep -q ego-phone-config "$S50"; then
		echo "phone hook already in S50"
	else
		awk '
			BEGIN { done = 0 }
			{
				if (!done && $0 ~ /UDC/ && $0 !~ /none/ && $0 ~ />/ && $0 !~ /dev\/null/) {
					print "# ego-phone-config"
					print "[ -x /userdata/ego_phone_gadget.sh ] && /userdata/ego_phone_gadget.sh prepare || true"
					done = 1
				}
				print
			}
		' "$S50" > /tmp/S50.phone && cat /tmp/S50.phone > "$S50"
		chmod 755 "$S50"
		echo "hook inserted"
	fi
	rm -f /userdata/ego-phone-usb3.on
	mount -o remount,ro / 2>/dev/null || true
	echo "installed — reboot once. The computer still uses configuration 1."
}

status() {
	echo -n "udc="; cat "$G/UDC" 2>/dev/null; echo
	echo -n "bcdUSB="; cat "$G/bcdUSB" 2>/dev/null; echo
	echo -n "speed="; cat /sys/class/udc/21500000.usb/current_speed 2>/dev/null; echo
	echo -n "b.1="; ls "$G/configs/b.1" 2>/dev/null; echo
	echo -n "b.2="; ls "$G/configs/b.2" 2>/dev/null; echo
	echo -n "ready="; [ -f "$READY" ] && echo yes || echo no
}

case "$1" in
prepare) prepare ;;
install) install ;;
status) status ;;
*)
	echo "usage: $0 prepare|install|status"
	exit 1
	;;
esac
