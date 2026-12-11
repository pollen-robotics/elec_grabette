#!/usr/bin/env python3
"""Depth map from the D-Robotics RDK stereo module (2x SC230AI) on grabette_io.

  python3 stereo_depth.py calib            # read the factory calibration from the EEPROM -> calib.json
  python3 stereo_depth.py capture [0]      # synced pair -> left.jpg (camera 0) / right.jpg (camera 1)
  python3 stereo_depth.py depth [l r]      # rectify + StereoSGBM -> rectified.jpg, disparity.png, depth.png

Needs python3-opencv. The cameras must run in sync-slave mode (cam-sync-pwm) for
moving scenes; a static scene works without sync.

EEPROM (0x50, on the FPC that carries it): "\\x01SC230AI" header then doubles from
0x22: left camera fx fy cx cy, 8 distortion coeffs, rms; right camera idem; R (3x3)
and T (m) of the left camera in the right camera frame; global rms. The distortion
order is OpenCV rational with p1 p2 last: k1 k2 k3 k4 k5 k6 p1 p2.
"""
import json
import os
import struct
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
CALIB = os.path.join(HERE, "calib.json")
W, H = 1920, 1080


def i2c_read(bus, addr, off, n):
    out = subprocess.run(
        ["sudo", "/usr/sbin/i2ctransfer", "-f", "-y", str(bus),
         f"w2@{addr:#x}", str(off >> 8), str(off & 0xFF), f"r{n}"],
        capture_output=True, text=True, check=True).stdout
    return bytes(int(x, 16) for x in out.split())


def read_calib():
    # The sensors (and EEPROMs) are only powered while streaming.
    procs = [subprocess.Popen(["rpicam-hello", "--camera", str(c), "-n", "-t", "8000"],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
             for c in (0, 1)]
    time.sleep(3)
    try:
        for bus in (0, 10):
            try:
                head = i2c_read(bus, 0x50, 0, 8)
            except subprocess.CalledProcessError:
                continue
            if head == b"\x01SC230AI":
                break
        else:
            sys.exit("no calibration EEPROM found (header \\x01SC230AI)")
        raw = b"".join(i2c_read(bus, 0x50, off, 32) for off in range(0, 0x160, 32))
    finally:
        for p in procs:
            p.wait()
    v = struct.unpack("<39d", raw[0x22:0x22 + 39 * 8])

    def cam(b):
        k1, k2, k3, k4, k5, k6, p1, p2 = v[b + 4:b + 12]
        return {"K": [[v[b], 0, v[b + 2]], [0, v[b + 1], v[b + 3]], [0, 0, 1]],
                "D": [k1, k2, p1, p2, k3, k4, k5, k6],  # OpenCV order
                "rms": v[b + 12]}
    c = {"eeprom_bus": bus, "size": [W, H], "left": cam(0), "right": cam(13),
         "R": [list(v[26:29]), list(v[29:32]), list(v[32:35])],
         "T": list(v[35:38]), "rms": v[38]}
    json.dump(c, open(CALIB, "w"), indent=1)
    print(f"calibration from i2c-{bus} 0x50 -> {CALIB}")
    print(f"  baseline {abs(c['T'][0]) * 1000:.1f} mm, fx {v[0]:.1f}/{v[13]:.1f} px, rms {v[38]:.3f}")


def capture(left_cam, right_cam):
    procs = [subprocess.Popen(["rpicam-still", "--camera", str(c), "-n", "-t", "1500",
                               "--width", str(W), "--height", str(H), "-q", "95", "-o", f],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
             for c, f in ((left_cam, "left.jpg"), (right_cam, "right.jpg"))]
    for p in procs:
        p.wait()
    print("left.jpg (camera %d), right.jpg (camera %d)" % (left_cam, right_cam))


def depth(lf="left.jpg", rf="right.jpg", scale=0.5):
    import cv2
    import numpy as np
    c = json.load(open(CALIB))
    K1, D1 = np.array(c["left"]["K"]), np.array(c["left"]["D"])
    K2, D2 = np.array(c["right"]["K"]), np.array(c["right"]["D"])
    R, T = np.array(c["R"]), np.array(c["T"])
    R1, R2, P1, P2, Q, _, _ = cv2.stereoRectify(K1, D1, K2, D2, (W, H), R, T,
                                                flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
    m1 = cv2.initUndistortRectifyMap(K1, D1, R1, P1, (W, H), cv2.CV_16SC2)
    m2 = cv2.initUndistortRectifyMap(K2, D2, R2, P2, (W, H), cv2.CV_16SC2)
    L = cv2.remap(cv2.imread(lf), *m1, cv2.INTER_LINEAR)
    Rr = cv2.remap(cv2.imread(rf), *m2, cv2.INTER_LINEAR)

    # Check: vertical offset of matched features should be ~0 after rectification.
    g1, g2 = cv2.cvtColor(L, cv2.COLOR_BGR2GRAY), cv2.cvtColor(Rr, cv2.COLOR_BGR2GRAY)
    orb = cv2.ORB_create(3000)
    k1, d1 = orb.detectAndCompute(g1, None)
    k2, d2 = orb.detectAndCompute(g2, None)
    if d1 is not None and d2 is not None:
        ms = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(d1, d2)
        dy = np.array([k1[m.queryIdx].pt[1] - k2[m.trainIdx].pt[1] for m in ms])
        dx = np.array([k1[m.queryIdx].pt[0] - k2[m.trainIdx].pt[0] for m in ms])
        good = np.abs(dy) < 20
        print(f"ORB check: {good.sum()}/{len(ms)} matches, |dy| median {np.median(np.abs(dy[good])):.2f} px, "
              f"dx median {np.median(dx[good]):+.1f} px (must be > 0)")

    side = np.hstack([L, Rr])
    for y in range(0, H, 60):
        cv2.line(side, (0, y), (2 * W, y), (0, 255, 0), 1)
    cv2.imwrite("rectified.jpg", cv2.resize(side, None, fx=0.5, fy=0.5))

    sl, sr = cv2.resize(g1, None, fx=scale, fy=scale), cv2.resize(g2, None, fx=scale, fy=scale)
    nd, bs = 128, 5
    sgbm = cv2.StereoSGBM_create(minDisparity=0, numDisparities=nd, blockSize=bs,
                                 P1=8 * bs * bs, P2=32 * bs * bs, disp12MaxDiff=1,
                                 uniquenessRatio=10, speckleWindowSize=100, speckleRange=2,
                                 mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
    t = time.time()
    disp = sgbm.compute(sl, sr).astype(np.float32) / 16.0
    print(f"SGBM {sl.shape[1]}x{sl.shape[0]}, {nd} disparities: {time.time() - t:.2f} s")
    valid = disp > 0
    f = P1[0, 0] * scale
    B = abs(T[0]) if np.ndim(T) == 1 else abs(T[0, 0])
    z = np.zeros_like(disp)
    z[valid] = f * B / disp[valid]
    dv = np.zeros(disp.shape, np.uint8)
    dv[valid] = np.clip(disp[valid] * 255 / nd, 0, 255)
    cv2.imwrite("disparity.png", cv2.applyColorMap(dv, cv2.COLORMAP_JET) * valid[..., None])
    zv = np.zeros(disp.shape, np.uint8)
    zmax = 3.0  # m
    zv[valid] = np.clip(255 - z[valid] * 255 / zmax, 0, 255)
    dm = cv2.applyColorMap(zv, cv2.COLORMAP_TURBO) * valid[..., None]
    cv2.imwrite("depth.png", np.hstack([cv2.resize(L, (sl.shape[1], sl.shape[0])), dm]))
    zz = z[valid]
    print(f"valid {valid.mean() * 100:.0f} %, depth p10/p50/p90 = "
          f"{np.percentile(zz, 10):.2f} / {np.percentile(zz, 50):.2f} / {np.percentile(zz, 90):.2f} m"
          f" (f {f:.0f} px, B {B * 1000:.1f} mm, depth.png: red = near, 0-{zmax:.0f} m)")


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "depth"
    if cmd == "calib":
        read_calib()
    elif cmd == "capture":
        lc = int(sys.argv[2]) if len(sys.argv) > 2 else 0  # libcamera camera 0 = left (validated)
        capture(lc, 1 - lc)
    elif cmd == "depth":
        depth(*sys.argv[2:4])
    else:
        sys.exit(__doc__)
