#!/bin/sh
# Grabette IO audio: TLV320AIC3104 codec + PAM8406 amp (speaker on J7 = RIGHT channel,
# MEMS mic on MIC2R = ALSA 'Mic3R'). Run with sudo from this folder, then reboot.
set -e
apt-get install -y device-tree-compiler alsa-utils
dtc -@ -I dts -O dtb -o /boot/firmware/overlays/tlv320aic3104.dtbo tlv320aic3104.dts
F=/boot/firmware/config.txt
sed -i 's/^dtparam=audio=on/dtparam=audio=off/' $F
grep -q "^dtparam=i2s=on" $F || printf '\n# Audio codec TLV320AIC3104 (I2S GPIO18-21, I2C1 0x18)\ndtparam=i2s=on\ndtoverlay=tlv320aic3104\n' >> $F
install -m 755 aic3104-init.sh /usr/local/bin/aic3104-init.sh
install -m 644 aic3104-init.service /etc/systemd/system/aic3104-init.service
systemctl daemon-reload
systemctl enable aic3104-init.service
echo "OK - reboot, then: sh aic3104-mixer.sh && sudo alsactl store"
