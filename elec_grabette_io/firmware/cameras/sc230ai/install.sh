#!/bin/sh
# Build and install the SC230AI driver + overlay (D-Robotics RDK stereo module).
# Usage: sudo sh install.sh   then set the overlays in config.txt and reboot.
set -e
cd "$(dirname "$0")"
make
install -D -m 644 sc230ai.ko /lib/modules/$(uname -r)/updates/sc230ai.ko
depmod -a
dtc -@ -q -I dts -O dtb -o /boot/firmware/overlays/sc230ai.dtbo sc230ai-overlay.dts
install -m 755 cam-sync-pwm.sh /usr/local/bin/cam-sync-pwm.sh
install -m 644 cam-sync-pwm.service /etc/systemd/system/cam-sync-pwm.service
systemctl daemon-reload
echo "OK. In /boot/firmware/config.txt replace the imx708 lines with"
echo "(addresses follow the FPC cable, check with i2cdetect):"
echo "  free running:"
echo "    dtoverlay=sc230ai,addr=0x30"
echo "    dtoverlay=sc230ai,cam0,addr=0x32"
echo "  hardware sync (R101/R102 fitted, 25 Hz trigger on GPIO13):"
echo "    dtoverlay=sc230ai,addr=0x30,sync-slave"
echo "    dtoverlay=sc230ai,cam0,addr=0x32,sync-slave"
echo "    dtoverlay=pwm,pin=13,func=4"
echo "  then: sudo systemctl enable cam-sync-pwm"
