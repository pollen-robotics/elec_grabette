# SC230AI driver – D-Robotics RDK stereo camera module

The module carries two SmartSens SC230AI sensors (1920×1080, RAW10, 2 lanes),
one per 22-pin FPC, each with its own 24 MHz oscillator and an EEPROM
(0x50/0x58). Sensor I2C addresses are 0x30 and 0x32: they follow the cable,
not the connector, so check them with `i2cdetect` after swapping cables.

| File | Role |
|---|---|
| `sc230ai.c`, `Makefile` | V4L2 sensor driver (register table from the Rockchip vendor driver, GPL-2.0) |
| `sc230ai-overlay.dts` | Overlay, params `addr`, `cam0`, `sync-master`, `sync-slave`, `rotation`, `orientation` |
| `install.sh` | Builds and installs the module, overlay, trigger script and service |
| `cam-sync-pwm.sh`, `cam-sync-pwm.service` | 25 Hz trigger on GPIO13 for hardware sync |
| `libcamera/cam_helper_sc230ai.cpp` | libcamera Raspberry Pi camera helper (gain code = gain × 1000) |
| `libcamera/sc230ai.json` | Tuning file (copy of `uncalibrated.json`, to calibrate; AGC shutter capped at 29 ms for sync) |
| `libcamera/build_ipa.sh` | Rebuilds `ipa_rpi_vc4.so` with the helper and installs it (original kept as `.orig`) |
| `depth/stereo_depth.py` | Factory calibration from the EEPROM, synced capture, rectification + StereoSGBM depth map |
| `depth/stereo_video.py` | Live depth on synced video, recorded as image + depth side by side |

## Install

```sh
sudo apt install linux-headers-rpi-v8 build-essential
sudo sh install.sh
# /boot/firmware/config.txt, instead of the imx708 lines (addresses as detected):
#   dtoverlay=sc230ai,addr=0x30
#   dtoverlay=sc230ai,cam0,addr=0x32
sudo reboot
sh libcamera/build_ipa.sh        # ~15 min on a CM4; re-run after an apt upgrade of libcamera-ipa
```

The module must be rebuilt after a kernel update (`sudo sh install.sh`).

## Test

```sh
rpicam-hello --list-cameras                     # 2 × sc230ai 1920x1080
rpicam-still --camera 0 -n -o left.jpg
rpicam-still --camera 1 -n -o right.jpg
# raw, without libcamera:
v4l2-ctl -d /dev/video0 --set-fmt-video=width=1920,height=1080,pixelformat=pBAA \
         --stream-mmap --stream-count=50 --stream-to=/dev/null
```

Default 25 fps, max 26.7 fps (line 2200 px at 66 MHz pixel rate, VTS ≥ 1125).

## Hardware sync (validated on grabetteio2, 12/2026)

On the module, pin 18 (CAM_IO1) of each FPC goes to the sensor's **EFSYNC** pad
(external trigger). The sensors are not linked to each other: the board must
send the trigger, as the RDK X5 does with its LPWM. On grabette_io:
GPIO13 (PWM0_1) → U21 (SN74LVC1T45, 3.3 V → 1.8 V) → R103 → CAM_SYNC →
**R101/R102 (fit 0 Ω)** → pin 18 of both FPCs.

```sh
# config.txt
dtoverlay=sc230ai,addr=0x30,sync-slave
dtoverlay=sc230ai,cam0,addr=0x32,sync-slave
dtoverlay=pwm,pin=13,func=4
# then
sudo systemctl enable cam-sync-pwm     # 25 Hz, 100 us pulses (cam-sync-pwm.sh [fps] [us])
```

- Slave registers come from the D-Robotics X5 driver
  (github.com/D-Robotics/x5-libcam-sensor, `sc230ai/inc/sc230ai_setting.h`):
  `0x3224 = 0x82` selects EFSYNC. The Rockchip value `0x92` selects FSYNC, which is
  not wired, so the sensor waits for a trigger that never comes.
- The frame rate comes from the trigger. In slave mode the driver forces VTS = 1124
  and caps exposure at 880 lines (29 ms). At 25 Hz, exposure ≤ 900 lines follows
  every pulse; 1000 lines skips one pulse in two, and the two sensors can then lock
  40 ms apart. Higher exposures need a lower trigger rate (45 ms period works with
  1000 lines).
- Measured with `../sync_drift.py 120` (libcamera): period 40.001 ms, offset
  |p50| 8 us / p95 15 us, no drift. Raw v4l2 timestamps: 1–4 us.
- Without a trigger, slave sensors produce no frames (v4l2), or libcamera stalls.
- Level: CAM_SYNC is already 1.8 V (U21), which matches the sensor IO, so 0 Ω is fine.
- `sync-master` (0x300a = 0x24) is untested: no FSYNC output was seen on the FPC.

## Depth map (first test)

`depth/stereo_depth.py` (needs `sudo apt install python3-opencv`):
```sh
python3 depth/stereo_depth.py calib     # factory calibration from the module EEPROM -> depth/calib.json
python3 depth/stereo_depth.py capture   # left.jpg = camera 0, right.jpg = camera 1
python3 depth/stereo_depth.py depth     # rectified.jpg, disparity.png, depth.png
```
- Video: `python3 depth/stereo_video.py 15` (Picamera2, frames paired on SensorTimestamp)
  writes `depth_video.avi` (left rectified | depth). On the CM4: 10.5 pairs/s,
  83 ms of processing per pair (SGBM at 480×270, 64 disparities), offset between
  the cameras p50 22 us / max 93 us. In a dim room the exposure is at its 29 ms
  cap, so moving the module gives motion blur.
- The factory calibration is in the EEPROM at 0x50 on one FPC only: header `\x01SC230AI`,
  then doubles (layout in the script). On grabetteio2: baseline 71.4 mm, fx ≈ 792 px,
  rms 0.09 px. libcamera camera 0 is the **left** camera.
- After rectification the vertical error is about 1 px. StereoSGBM at 960×540 with 128
  disparities takes 0.65 s on the CM4 and gives about 85 % valid pixels (indoor
  scene, 0.2 m to a few metres).
- To do: keep more of the 178° field of view (`alpha=0` crops a lot), and go faster
  (BM, smaller size, or an accelerator) to reach 25 pairs/s.

## Known limitations / to do

- libcamera warns "No static properties / sensor delays" (default delays used).
- Tuning is uncalibrated (no lens shading, generic CCM).
- In sync mode, row ~852 is very slightly different (≈0.6 grey level on average) in
  both images. It is visible only in a dark, high-gain image (lens caps on) and
  invisible in a real scene.
- libcamera software sync (`--sync server/client`) does not work: the rebuilt IPA is
  unsigned, so libcamera runs it isolated without network (multicast fails). Use the
  hardware sync above; free running is 0.8–1.7 ms apart (random at start, < 1 us/s drift).
- Only the 1080p mode is ported (the Rockchip driver also has 640×480 @ 120 fps).
