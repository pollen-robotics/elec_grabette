#!/bin/sh
# One still from each camera. rpicam index 0 = CAM1 connector, 1 = CAM0 connector.
set -e
OUT=${1:-.}
rpicam-hello --list-cameras
for c in 0 1; do rpicam-still --camera $c -n -t 1500 --width 1536 --height 864 -o $OUT/csi$c.jpg; done
USB=$(ls /dev/v4l/by-id/*-video-index0 | head -1)
ffmpeg -hide_banner -loglevel error -y -f v4l2 -input_format mjpeg -video_size 1920x1080 -i "$USB" \
       -frames:v 15 -update 1 $OUT/usb.jpg     # 15 frames: let the auto-exposure settle
ls -la $OUT/csi0.jpg $OUT/csi1.jpg $OUT/usb.jpg
