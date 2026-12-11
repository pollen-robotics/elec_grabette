#!/bin/sh
# Camera trigger for the SC230AI pair in sync-slave mode: PWM on GPIO13
# (PWM0_1) -> U21 (1.8 V) -> R103 -> CAM_SYNC -> R101/R102 -> FPC pin 18 (EFSYNC).
# Needs "dtoverlay=pwm,pin=13,func=4" in config.txt.
# Usage: cam-sync-pwm.sh [fps] [pulse_us]   (default 25 Hz, 100 us)
#        cam-sync-pwm.sh off
set -e
CHIP=/sys/class/pwm/pwmchip0
PWM=$CHIP/pwm1
[ -d $PWM ] || echo 1 > $CHIP/export
for i in 1 2 3 4 5; do [ -w $PWM/period ] && break; sleep 0.2; done
if [ "$1" = off ]; then echo 0 > $PWM/enable; exit 0; fi
FPS=${1:-25}
PULSE=${2:-100}
echo 0 > $PWM/duty_cycle
echo $((1000000000 / FPS)) > $PWM/period
echo $((PULSE * 1000)) > $PWM/duty_cycle
echo 1 > $PWM/enable
