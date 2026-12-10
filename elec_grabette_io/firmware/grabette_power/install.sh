#!/bin/sh
# Install on the CM4 (run with sudo from this folder).
set -e
apt-get install -y i2c-tools python3-smbus2 python3-libgpiod
raspi-config nonint do_i2c 0
F=/boot/firmware/config.txt
grep -q "^gpio=12=op,dh" $F || printf '\n# BQ25792 /CE high = charge off until grabette-power has set the LiFePO4 profile\ngpio=12=op,dh\n' >> $F
grep -q "^gpio=27=ip,pn" $F || printf '\n# SW1 sense (QON via 220k): no CM4 pull-down\ngpio=27=ip,pn\n' >> $F
install -m 755 grabette_power.py /usr/local/bin/grabette_power.py
install -m 755 grabette_battery.py /usr/local/bin/grabette_battery.py
ln -sf /usr/local/bin/grabette_battery.py /usr/local/bin/grabette-battery
install -D -m 755 grabette-power-off.shutdown /usr/lib/systemd/system-shutdown/grabette-power-off
install -m 644 grabette-power.service /etc/systemd/system/grabette-power.service
systemctl daemon-reload
systemctl enable --now grabette-power.service
echo "OK. Status: grabette_power.py status"
