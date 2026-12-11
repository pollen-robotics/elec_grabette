#!/usr/bin/env python3
"""Live depth from the RDK stereo module (2x SC230AI, hardware sync), recorded to a video.

  python3 stereo_video.py [seconds] [out.avi]      (default 15 s, depth_video.avi)

Needs depth/calib.json (stereo_depth.py calib), python3-opencv, python3-picamera2 and
the cameras in sync-slave mode with cam-sync-pwm running. Camera 0 = left.
Frames are paired on SensorTimestamp; depth is StereoSGBM at 480x270.
Output: left rectified image | depth (red = near, blue = far, 0-1.5 m), at the achieved rate.
"""
import json
import os
import sys
import time

import cv2
import numpy as np
from picamera2 import Picamera2

HERE = os.path.dirname(os.path.abspath(__file__))
CAP = (960, 540)          # ISP output (full 1920x1080 field of view, scaled by 0.5)
SCALE = 0.5               # SGBM at 480x270
ND, BS = 64, 5
ZMAX = 1.5
DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 15
OUT = sys.argv[2] if len(sys.argv) > 2 else "depth_video.avi"

cv2.setNumThreads(4)
c = json.load(open(os.path.join(HERE, "calib.json")))
s = CAP[0] / c["size"][0]
K1, K2 = np.array(c["left"]["K"]), np.array(c["right"]["K"])
K1[:2] *= s
K2[:2] *= s
D1, D2 = np.array(c["left"]["D"]), np.array(c["right"]["D"])
R, T = np.array(c["R"]), np.array(c["T"])
R1, R2, P1, P2, Q, _, _ = cv2.stereoRectify(K1, D1, K2, D2, CAP, R, T,
                                            flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
m1 = cv2.initUndistortRectifyMap(K1, D1, R1, P1, CAP, cv2.CV_16SC2)
m2 = cv2.initUndistortRectifyMap(K2, D2, R2, P2, CAP, cv2.CV_16SC2)
fB = P1[0, 0] * SCALE * abs(T[0])
sgbm = cv2.StereoSGBM_create(minDisparity=0, numDisparities=ND, blockSize=BS,
                             P1=8 * BS * BS, P2=32 * BS * BS, disp12MaxDiff=1,
                             uniquenessRatio=10, speckleWindowSize=100, speckleRange=2,
                             mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)

cams = []
for i in (0, 1):
    p = Picamera2(i)
    p.configure(p.create_video_configuration(main={"size": CAP, "format": "RGB888"},
                                             buffer_count=4,
                                             controls={"FrameDurationLimits": (40000, 40000)}))
    cams.append(p)
for p in cams:
    p.start()
time.sleep(1.5)


def grab(p):
    r = p.capture_request()
    img = r.make_array("main")
    ts = r.get_metadata()["SensorTimestamp"]
    r.release()
    return img, ts


frames = []
n, dts, t0 = 0, [], time.time()
tproc = 0.0
while time.time() - t0 < DUR:
    (a, ta), (b, tb) = grab(cams[0]), grab(cams[1])
    while abs(ta - tb) > 20e6:          # not the same trigger: drop the older frame
        if ta < tb:
            a, ta = grab(cams[0])
        else:
            b, tb = grab(cams[1])
    dts.append((tb - ta) / 1e3)
    t1 = time.time()
    L = cv2.remap(a, *m1, cv2.INTER_LINEAR)
    Rr = cv2.remap(b, *m2, cv2.INTER_LINEAR)
    gl = cv2.resize(cv2.cvtColor(L, cv2.COLOR_BGR2GRAY), None, fx=SCALE, fy=SCALE)
    gr = cv2.resize(cv2.cvtColor(Rr, cv2.COLOR_BGR2GRAY), None, fx=SCALE, fy=SCALE)
    disp = sgbm.compute(gl, gr).astype(np.float32) / 16.0
    valid = disp > 0
    zv = np.zeros(disp.shape, np.uint8)
    zv[valid] = np.clip(255 - (fB / disp[valid]) * 255 / ZMAX, 0, 255)
    dm = cv2.applyColorMap(zv, cv2.COLORMAP_TURBO) * valid[..., None]
    tproc += time.time() - t1
    frame = np.hstack([cv2.resize(L, (640, 360)), cv2.resize(dm, (640, 360), interpolation=cv2.INTER_NEAREST)])
    frames.append(frame)
    n += 1

el = time.time() - t0
for p in cams:
    p.stop()
fps = n / el
writer = cv2.VideoWriter(OUT, cv2.VideoWriter_fourcc(*"MJPG"), fps, (1280, 360))
for f in frames:
    writer.write(f)
writer.release()
d = np.abs(np.array(dts))
print(f"{n} paires en {el:.1f} s -> {fps:.1f} img/s (traitement {tproc / n * 1000:.0f} ms/paire)")
print(f"écart entre caméras : p50 {np.median(d):.0f} us, max {d.max():.0f} us")
print(f"vidéo : {OUT}")
