#!/bin/sh
# Grabette IO mixer settings, validated 2026-12-10 (speaker on J7 = right channel).
# Run once, then `sudo alsactl store` to keep them across reboots.
C=aic3104
amixer -q -c $C sset PCM 127,127
amixer -q -c $C sset 'Line DAC' 82,82      # -18 dB: 0 dB + Line 3 clips the PAM8406 on a sine
amixer -q -c $C sset Line 0,0
# MEMS mic on MIC2R (ALSA 'Mic3R') -> right PGA only
amixer -q -c $C set 'Right PGA Mixer Mic3R' on
for m in 'Left PGA Mixer Mic3R' 'Left PGA Mixer Mic3L' 'Right PGA Mixer Mic3L' \
         'Right PGA Mixer Line1R' 'Right PGA Mixer Line1L' 'Left PGA Mixer Line1R' 'Left PGA Mixer Line1L'; do
    amixer -q -c $C set "$m" off
done
amixer -q -c $C set PGA 20
