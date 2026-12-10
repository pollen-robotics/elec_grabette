#!/bin/sh
# Record the 2 CSI cameras + the USB camera at the same time, 1080p30.
# MJPEG on purpose: the CM4 H.264 encoder only sustains ONE 1080p30 stream
# (two at once drop to ~24 fps). Alternative: 720p30 H.264 on both CSI.
# Usage: record_3cams.sh [seconds] [outdir] [--sync]
set -e
T=${1:-10}; OUT=${2:-.}; SYNC0=; SYNC1=
[ "$3" = "--sync" ] && SYNC0="--sync server" && SYNC1="--sync client"
USB=$(ls /dev/v4l/by-id/*-video-index0 | head -1)
cd "$OUT"
rpicam-vid --camera 0 -n -t ${T}000 --width 1920 --height 1080 --framerate 30 --codec mjpeg $SYNC0 -o csi0.mjpeg --save-pts csi0.pts &
rpicam-vid --camera 1 -n -t ${T}000 --width 1920 --height 1080 --framerate 30 --codec mjpeg $SYNC1 -o csi1.mjpeg --save-pts csi1.pts &
ffmpeg -hide_banner -loglevel error -y -f v4l2 -input_format mjpeg -video_size 1920x1080 -framerate 30 \
       -use_wallclock_as_timestamps 1 -i "$USB" -t $T -c copy usb.mkv &
wait
for f in csi0 csi1; do
    ffmpeg -hide_banner -loglevel error -y -f mjpeg -framerate 30 -i $f.mjpeg -c copy $f.mkv && rm $f.mjpeg
    python3 -c "
t=[float(l) for l in open('$f.pts') if l[0]!='#']; d=[b-a for a,b in zip(t,t[1:])]
print(f'$f: {len(t)} frames, {len(t)/((t[-1]-t[0])/1000):.1f} fps, max interval {max(d):.1f} ms')"
done
echo "usb: $(ffprobe -v error -count_packets -select_streams v -show_entries stream=nb_read_packets -of csv=p=0 usb.mkv) frames"
