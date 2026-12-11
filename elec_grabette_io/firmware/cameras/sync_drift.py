#!/usr/bin/env python3
"""Record both CSI cameras at the same time and follow the offset between
their sensor timestamps (SensorTimestamp = frame start seen by unicam).

  sync_drift.py [seconds] [--sw]      --sw: libcamera software sync (server/client)

Free-running sensors with separate oscillators: the offset drifts (slope in
us/s, wrapping every frame period). Hardware sync (FSYNC master/slave): the
offset stays constant and small.
"""
import bisect, json, subprocess, sys, tempfile

T = int(next((a for a in sys.argv[1:] if a.isdigit()), "20"))
SW = "--sw" in sys.argv
d = tempfile.mkdtemp()

def cmd(cam, role):
    return (["rpicam-vid", "--camera", str(cam), "-n", "-t", str(T * 1000),
             "--framerate", "25", "--codec", "mjpeg", "-o", "/dev/null",
             "--metadata", f"{d}/m{cam}.json", "--metadata-format", "json"]
            + (["--sync", role] if SW else []))

p0 = subprocess.Popen(cmd(0, "server"), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
p1 = subprocess.Popen(cmd(1, "client"), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
p0.wait(); p1.wait()

ts = [sorted(x["SensorTimestamp"] for x in json.load(open(f"{d}/m{c}.json"))
             if "SensorTimestamp" in x) for c in (0, 1)]
a, b = ts
period = (a[-1] - a[0]) / (len(a) - 1) / 1e6          # ms
pts = []                                   # (time s, signed offset us) to nearest frame
for t in a:
    j = bisect.bisect_left(b, t)
    cand = [b[k] - t for k in (j - 1, j) if 0 <= k < len(b)]
    if cand:
        pts.append(((t - a[0]) / 1e9, min(cand, key=abs) / 1000))
pts = pts[len(pts) // 10:]                 # skip start-up
n = len(pts)
q = lambda s: sorted(o for _, o in s)[len(s) // 2]
first, last = q(pts[: n // 4]), q(pts[-n // 4:])
dt = pts[-n // 8][0] - pts[n // 8][0]
ab = sorted(abs(o) for _, o in pts)
p50, p95 = ab[n // 2], ab[int(n * 0.95)]
print(f"{'sw sync' if SW else 'no sw sync'}: {len(a)}/{len(b)} frames, period {period:.3f} ms "
      f"({1000/period:.2f} fps)")
print(f"  offset start {first:+8.1f} us, end {last:+8.1f} us, drift {(last-first)/dt:+.2f} us/s, "
      f"|offset| p50 {p50:.1f} us, p95 {p95:.1f} us")
