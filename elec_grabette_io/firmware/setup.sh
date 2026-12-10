#!/bin/sh
# Grabette IO - full setup on a fresh Raspberry Pi OS (Trixie) on the CM4.
# Run from this folder:  sudo sh setup.sh   then reboot.
set -e
cd "$(dirname "$0")"
F=/boot/firmware/config.txt
[ -f $F.orig ] || cp $F $F.orig
cp config.txt $F                                   # all overlays and boot GPIO states
apt-get install -y i2c-tools python3-smbus2 python3-libgpiod python3-serial \
                   device-tree-compiler alsa-utils ffmpeg
(cd grabette_power && sh install.sh)               # charger profile, SW1 power button, battery tool
(cd audio && sh install.sh)                        # codec overlay + PLL init service
U=${SUDO_USER:-$(id -un)}; H=$(getent passwd "$U" | cut -d: -f6)
sudo -u "$U" python3 -m venv "$H/dxl-venv"
sudo -u "$U" "$H/dxl-venv/bin/pip" install -q -r dynamixel/requirements.txt
echo
echo "Done. Reboot, then:"
echo "  sh audio/aic3104-mixer.sh && sudo alsactl store"
echo "  ~/dxl-venv/bin/python dynamixel/dxl_test.py scan --power"
