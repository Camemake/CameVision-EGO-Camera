#!/bin/sh
# Three UVC cameras for CameVision Ego: right, left, and depth.
# USB 2.0. The chip serial string is kept. ADB returns on the next boot
# unless /userdata/camevision-uvc.on is still present.
export PATH=/usr/sbin:/sbin:/usr/bin:/bin
G=/sys/kernel/config/usb_gadget/rockchip
F=$G/functions
C=$G/configs/b.1
LOG=/userdata/cv-rk-uvc.log
: > "$LOG"
log() { echo "$*" | tee -a "$LOG"; }

busybox telnetd -l /bin/sh -p 2323 2>/dev/null || true

exec 9>/tmp/cv-lock-uvc.lock
if command -v flock >/dev/null 2>&1; then
	flock 9 || { log LOCK_BUSY; exit 1; }
fi

_prep_configfs() {
	if ! grep -q ' /sys/kernel/config ' /proc/mounts; then
		mkdir -p /sys/kernel/config
		mount -t configfs none /sys/kernel/config \
			|| mount -t configfs configfs /sys/kernel/config || true
	fi
	modprobe libcomposite 2>/dev/null || true
	modprobe usb_f_uvc 2>/dev/null || true
	mkdir -p "$G" "$F" "$C"
}

_restore_s50() {
	mount -o remount,rw / 2>/dev/null || true
	if [ -f /userdata/cv-s50-bak/S50usbdevice.official ]; then
		rm -f /etc/init.d/S50usbdevice
		cat /userdata/cv-s50-bak/S50usbdevice.official > /etc/init.d/S50usbdevice
		chmod 755 /etc/init.d/S50usbdevice
		log S50_RESTORED
	fi
	if [ -f /userdata/cv-s50-bak/usbdevice.official ]; then
		rm -f /usr/bin/usbdevice
		cat /userdata/cv-s50-bak/usbdevice.official > /usr/bin/usbdevice
		chmod 755 /usr/bin/usbdevice
	fi
}

_destroy_uvc() {
	_u=$1
	[ -d "$_u" ] || return 0
	rm -f $_u/control/class/fs/h $_u/control/class/ss/h
	rm -f $_u/streaming/class/fs/h $_u/streaming/class/hs/h $_u/streaming/class/ss/h
	rm -f $_u/streaming/header/h/m
	for _d in $_u/streaming/mjpeg/m/*; do
		[ -d "$_d" ] || continue
		rmdir "$_d" 2>/dev/null || true
	done
	rmdir $_u/streaming/mjpeg/m 2>/dev/null || true
	rmdir $_u/streaming/header/h 2>/dev/null || true
	rmdir $_u/control/header/h 2>/dev/null || true
	rmdir $_u 2>/dev/null || true
}

_mj1() {
	W=$1; H=$2; IV=$3; FPS=$4; IDX=$5
	D=$F/$GS/streaming/mjpeg/m/f${IDX}_${W}_${H}_${FPS}
	mkdir -p $D
	echo $W > $D/wWidth
	echo $H > $D/wHeight
	echo $IV > $D/dwDefaultFrameInterval
	echo $((W*H*20)) > $D/dwMinBitRate
	echo $((W*H*60)) > $D/dwMaxBitRate
	echo $((W*H*2)) > $D/dwMaxVideoFrameBufferSize
	printf '%s\n' $IV > $D/dwFrameInterval
	GW=$(cat $D/wWidth)
	GH=$(cat $D/wHeight)
	GIV=$(tr -d '\n' < $D/dwFrameInterval)
	if [ "$GW" != "$W" ] || [ "$GH" != "$H" ] || [ "$GIV" != "$IV" ]; then
		log FRAME_BAD $GS $D want=${W}x${H}@$IV got=${GW}x${GH}@$GIV
		return 1
	fi
	return 0
}

_frames() {
	BAD=0
	_mj1 1920 1200 166666 60 01 || BAD=1
	_mj1 1920 1200 333333 30 02 || BAD=1
	_mj1 1920 1200 666666 15 03 || BAD=1
	_mj1 1280 800 166666 60 04 || BAD=1
	_mj1 1280 800 333333 30 05 || BAD=1
	_mj1 1280 800 666666 15 06 || BAD=1
	_mj1 960 600 166666 60 07 || BAD=1
	_mj1 960 600 333333 30 08 || BAD=1
	_mj1 960 600 666666 15 09 || BAD=1
	_mj1 640 400 166666 60 10 || BAD=1
	_mj1 640 400 333333 30 11 || BAD=1
	_mj1 640 400 666666 15 12 || BAD=1
	echo 1 > $F/$GS/streaming/mjpeg/m/bDefaultFrameIndex 2>/dev/null || true
	log FRAMES $GS BAD=$BAD
}

_one() {
	GS=$1
	LINK=$2
	NAME=$3
	_destroy_uvc $F/$GS
	mkdir -p $F/$GS
	echo "$NAME" > $F/$GS/device_name
	echo "$NAME" > $F/$GS/function_name
	echo 1024 > $F/$GS/streaming_maxpacket
	echo 4 > $F/$GS/uvc_num_request
	if [ -f $F/$GS/streaming_bulk ]; then
		echo 1 > $F/$GS/streaming_bulk
		log BULK $GS
	fi
	CAM_BM=$F/$GS/control/terminal/camera/default/bmControls
	PU_BM=$F/$GS/control/processing/default/bmControls
	n=0
	while [ $n -lt 20 ]; do
		[ -f "$CAM_BM" ] && [ -f "$PU_BM" ] && break
		n=$((n + 1))
		sleep 0.1
	done
	printf '255\n127\n6\n' > "$CAM_BM"
	printf '255\n255\n4\n' > "$PU_BM"
	log BM $GS CAM=$(tr '\n' ',' < "$CAM_BM") PU=$(tr '\n' ',' < "$PU_BM")
	mkdir -p $F/$GS/control/header/h
	ln -s $F/$GS/control/header/h $F/$GS/control/class/fs/h
	ln -s $F/$GS/control/header/h $F/$GS/control/class/ss/h
	mkdir -p $F/$GS/streaming/header/h
	mkdir -p $F/$GS/streaming/mjpeg/m
	_frames
	ln -s $F/$GS/streaming/mjpeg/m $F/$GS/streaming/header/h/m
	ln -s $F/$GS/streaming/header/h $F/$GS/streaming/class/fs/h
	ln -s $F/$GS/streaming/header/h $F/$GS/streaming/class/hs/h
	ln -s $F/$GS/streaming/header/h $F/$GS/streaming/class/ss/h
	ln -s $F/$GS $C/$LINK
	log LINKED $GS $NAME
}

_prep_configfs
mount -o remount,rw / 2>/dev/null || true
mkdir -p /userdata/cv-s50-bak
if [ -f /etc/init.d/S50usbdevice ] && ! grep -q 'CV_S50_STUB' /etc/init.d/S50usbdevice; then
	cp -a /etc/init.d/S50usbdevice /userdata/cv-s50-bak/S50usbdevice.official
	cp -a /etc/init.d/S50usbdevice /userdata/S50usbdevice
fi
if [ -f /usr/bin/usbdevice ] && ! grep -q 'CV_USBDEVICE_STUB' /usr/bin/usbdevice; then
	cp -a /usr/bin/usbdevice /userdata/cv-s50-bak/usbdevice.official
fi
printf '%s\n' '#!/bin/sh' '# CV_S50_STUB' \
	'busybox telnetd -l /bin/sh -p 2323 2>/dev/null || true' \
	'exit 0' > /etc/init.d/S50usbdevice
chmod 755 /etc/init.d/S50usbdevice
printf '%s\n' '#!/bin/sh' '# CV_USBDEVICE_STUB' 'exit 0' > /usr/bin/usbdevice
chmod 755 /usr/bin/usbdevice

kill $(ps | grep '[c]amevision-uvc-bridge.py' | awk '{print $1}') 2>/dev/null || true
killall adbd 2>/dev/null || true

echo none > $G/UDC 2>/dev/null || true
echo > $G/UDC 2>/dev/null || true
sleep 1
umount /dev/usb-ffs/adb 2>/dev/null || true
rm -f $C/f1 $C/f2 $C/f3 $C/f4 $C/ffs.adb $C/ffs.uvc $C/mass_storage.0
_destroy_uvc $F/uvc.gs0
_destroy_uvc $F/uvc.gs1
_destroy_uvc $F/uvc.gs2
_destroy_uvc $F/uvc.gs3
_destroy_uvc $F/uvc.gs4
_destroy_uvc $F/uvc.gs5
_destroy_uvc $F/uvc.gs6

mkdir -p $G/strings/0x409
mkdir -p $C/strings/0x409
echo 0x2207 > $G/idVendor
echo 0x0310 > $G/bcdDevice
echo 0x0200 > $G/bcdUSB
echo 0 > $G/bDeviceClass
echo 0 > $G/bDeviceSubClass
echo 0 > $G/bDeviceProtocol
echo 0x0018 > $G/idProduct
SER=$(tr -d '\000' < /proc/device-tree/serial-number 2>/dev/null || true)
[ -n "$SER" ] || SER=$(tr -d '\000' < /sys/firmware/devicetree/base/serial-number 2>/dev/null || true)
[ -n "$SER" ] || SER=CV-EGO01
printf '%s' "$SER" > $G/strings/0x409/serialnumber
echo Camemake > $G/strings/0x409/manufacturer
echo "CameVision Ego" > $G/strings/0x409/product
echo 500 > $C/MaxPower
echo "CameVision UVC" > $C/strings/0x409/configuration
echo high-speed > $G/max_speed
log SERIAL=$SER

touch /tmp/camevision-uvc-12frames
_one uvc.gs1 f1 "CameVision Right"
_one uvc.gs2 f2 "CameVision Left"
_one uvc.gs3 f3 "CameVision Depth"

echo 21500000.usb > $G/UDC || {
	log UDC_BUSY retry
	sleep 2
	echo none > $G/UDC 2>/dev/null || true
	sleep 1
	echo 21500000.usb > $G/UDC
}
log BIND_RC=$? UDC=$(cat $G/UDC) STATE=$(cat /sys/class/udc/21500000.usb/state)
log VIDEO=$(ls /sys/class/udc/21500000.usb/device/gadget.0/video4linux/ 2>/dev/null)
COUNT=$(ls /sys/class/udc/21500000.usb/device/gadget.0/video4linux/ 2>/dev/null | wc -w)
log UVC_COUNT=$COUNT

if [ "$COUNT" -lt 1 ]; then
	log UVC_FAIL
	_restore_s50
	exit 2
fi
log UVC_OK

rm -f /userdata/camevision-am.on
: > /userdata/cv-uvc-bridge.log
setsid /usr/bin/python3 /userdata/camevision-uvc-bridge.py </dev/null >>/userdata/cv-uvc-bridge.log 2>&1 9>&- &
log BRIDGE=$!
sleep 1
tail -12 /userdata/cv-uvc-bridge.log | tee -a "$LOG"
_restore_s50
rm -f /userdata/uvc-webcam.on
mount -o remount,ro / 2>/dev/null || true
log HOLD STATE=$(cat /sys/class/udc/21500000.usb/state) SPEED=$(cat /sys/class/udc/21500000.usb/current_speed)
exit 0
