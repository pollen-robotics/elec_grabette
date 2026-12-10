#!/usr/bin/env python3
"""Measure the frame offset between the 2 CSI cameras, with and without the
libcamera software sync (rpicam --sync server/client), from the sensor
timestamps. Measured on grabette_io: ~380 us unsynced (random, drifts),
~20 us synced. Hardware sync is NOT available with Camera Module 3 (the
imx708 driver has no trigger mode); J27/J28 + GPIO13 are for sensors that
accept an external trigger.
"""
import bisect, json, subprocess, sys, tempfile, os

def run(sync):
    d = tempfile.mkdtemp()
    cmd = lambda cam, s: ["rpicam-vid", "--camera", str(cam), "-n", "-t", "6000", "--width", "1280",
                          "--height", "720", "--framerate", "30", "--codec", "mjpeg", "-o", "/dev/null",
                          "--metadata", f"{d}/m{cam}.json", "--metadata-format", "json"] + (["--sync", s] if sync else [])
    p0 = subprocess.Popen(cmd(0, "server"), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    subprocess.run(cmd(1, "client"), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    p0.wait()
    ts = [sorted(x["SensorTimestamp"] for x in json.load(open(f"{d}/m{c}.json")) if "SensorTimestamp" in x)
          for c in (0, 1)]
    a, b = ts[0][len(ts[0]) // 2:], ts[1]          # second half: after convergence
    off = sorted(min((b[j] - t for j in (bisect.bisect_left(b, t) - 1, bisect.bisect_left(b, t))
                      if 0 <= j < len(b)), key=abs) / 1000 for t in a)
    print(f"{'sync' if sync else 'no sync':8}: median offset {off[len(off)//2]:+7.0f} us "
          f"(min {off[0]:+.0f}, max {off[-1]:+.0f}, {len(off)} pairs)")

for s in (False, True):
    run(s)
