# "Grabette IO" Electronic Board

> Carrier board for a Raspberry Pi CM4: 2S LiFePO4 battery charger with USB-PD input, power button, 2 CSI cameras, USB hub, IMU, audio, Qwiic expansion and a Dynamixel bus (TTL + RS-485).

<img src="./docs/elec_grabette_io.png" alt="3d view" width="400"/>

Production files are in [`production/`](./production), the software needed on the CM4 in [`firmware/`](./firmware).

## Functions

| Function | Hardware | CM4 interface | Status |
|---|---|---|---|
| eMMC flashing | USB-C, nRPIBOOT switch | USB 2.0 (device) | ✅ see [hardware notes](#known-issues--next-revision) |
| Power / battery | BQ25792 charger (LiFePO4 2S 2000 mAh, BMS in the pack), Q4 ship FET | I2C1 `0x6B`, /INT GPIO6, /CE GPIO12 | ✅ |
| USB-PD input | HUSB238 sink | I2C1 `0x08` (only when USB is plugged) | ✅ |
| On/off button | SW1 → BQ25792 /QON | sense GPIO27, "press" via Q3 on GPIO17 | ✅ |
| 2× CSI cameras | 2× Raspberry Pi Camera Module 3 (imx708) | CAM0 (2 lanes) + CAM1 (4 lanes) | ✅ |
| USB hub | FE1.1s, USB camera, USB Ethernet | USB 2.0 (host) | ✅ 480M |
| IMU | LSM6DSV16X | I2C1 `0x6A` | ✅ |
| Qwiic | J10 + 2 others | I2C4 (GPIO8/9), I2C5 (GPIO10/11), I2C6 (GPIO22/23) | ✅ |
| Audio | TLV320AIC3104 codec + PAM8406 amp (speaker J7 = right channel), MEMS mic | I2S GPIO18-21, I2C1 `0x18` | ✅ |
| Dynamixel bus | TTL (J3/J4) + RS-485 (J1/J2), auto-direction, TPS22810 power switch | UART3 `/dev/ttyAMA3` (GPIO4/5), power GPIO16 | ✅ |

## Setup

1. **Flash the eMMC**: nRPIBOOT switch on *boot*, reset, then on the PC
   `sudo rpiboot -d mass-storage-gadget64` (usbboot from GitHub; the old `msd` firmware of the Ubuntu package hangs on writes).
   Flash with **Raspberry Pi Imager 2.x** (the 1.8 versions of the distro packages write a customisation that Trixie images ignore: no Wi-Fi, no user).
   Switch back to *run* and reset.
2. **Install everything** on the CM4:
   ```bash
   git clone <this repo> && cd elec_grabette/elec_grabette_io/firmware
   sudo sh setup.sh && sudo reboot
   sh audio/aic3104-mixer.sh && sudo alsactl store
   ```
   `setup.sh` installs [`firmware/config.txt`](./firmware/config.txt) (all overlays and boot GPIO states, the original is kept as `config.txt.orig`), the power service, the audio service and a Python venv `~/dxl-venv` with [rustypot](https://pypi.org/project/rustypot/).

## Testing each function

### Power, battery, button
```bash
grabette-battery                    # state of charge, battery current, board consumption
grabette-battery -w                 # live; --csv log.csv to record
grabette_power.py status            # full charger + USB-PD status
journalctl -u grabette-power        # power service log (SW1 presses)
```
Expected: `VREG 7.20 V, ICHG 1.00 A`, `SFET_PRESENT=True`, no fault. The board draws ~2-3.7 W.

- **Power off**: short press on SW1 (0.1-5 s) → clean `poweroff`, then the charger opens the ship FET 10 s later. **Power on**: press SW1. A long press (~10 s) is the charger's hard power reset.
- The battery state of charge is estimated from the voltage: coarse (±15-20 %) on the LiFePO4 plateau.
- The `grabette-power` service writes the LiFePO4 charge profile at boot and every 20 s (the BQ25792 resets to a Li-ion 8.4 V profile on power-on and resets ICHG on watchdog expiry). Charging is held off (/CE high from the firmware, `gpio=12=op,dh`) until the profile is confirmed.

### Cameras
```bash
sh firmware/cameras/stills.sh /tmp           # one picture per camera
sh firmware/cameras/record_3cams.sh 10 /tmp  # 3 cameras at the same time, 1080p30 MJPEG
python3 firmware/cameras/sync_check.py       # CSI frame offset with/without software sync
```
- `rpicam --camera 0` = **CAM1** connector, `--camera 1` = **CAM0** connector.
- The H.264 encoder sustains only **one** 1080p30 stream: record both CSI cameras in MJPEG at 1080p30, or in H.264 at 720p30.
- **Stereo sync**: software sync works (`rpicam-vid --sync server` / `--sync client`): ~20 µs between frames (vs. a random offset that drifts without it). Hardware sync is not available with Camera Module 3 (no trigger mode in the imx708 driver); `Cam_sync` (J27/J28, R101/R102, GPIO13 via U21) is for sensors with an external trigger input.

#### D-Robotics RDK stereo camera module (2× SC230AI)
Validated on grabetteio2 with an out-of-tree driver and a libcamera helper, see [`firmware/cameras/sc230ai/README.md`](firmware/cameras/sc230ai/README.md) (`install.sh`, then `libcamera/build_ipa.sh`).
- 1920×1080 RAW10 at 25 fps (max 26.7), works with `rpicam-*`. Sensor I2C address 0x30/0x32 follows the FPC cable, not the connector.
- **Hardware sync works**: pin 18 of each FPC is the sensor's EFSYNC trigger input. Fit **R101/R102 (0 Ω)**, use the `sync-slave` overlay option on both cameras and run the 25 Hz GPIO13 trigger (`cam-sync-pwm.service`). Result: 8 µs median offset (p95 15 µs), no drift, vs. 0.8–1.7 ms free running. Exposure is capped at 29 ms at 25 Hz.
- libcamera software sync (`--sync`) does not work with this sensor (the rebuilt IPA is unsigned and runs without network).

### IMU and Qwiic
```bash
python3 firmware/sensors/i2c_check.py
```
Expected: IMU `WHO_AM_I 0x70` and |a| ≈ 1 g. The script also reads the bring-up test sensors (AS5600L on I2C4/J10, HDC302x on I2C5, INA219 on I2C6): adapt to what is plugged. `i2cdetect -y 1|4|5|6` lists the devices.

### Audio
```bash
speaker-test -D hw:aic3104,0 -c 2 -r 48000 -t sine -f 440 -s 2 -l 1   # speaker = right channel
arecord -D hw:aic3104,0 -f S16_LE -r 48000 -c 2 -d 5 rec.wav          # mic data on the right channel only
```
Same codec setup as [elec_RPI_Robot_HAT](https://github.com/pollen-robotics/elec_RPI_Robot_HAT). Validated mixer settings ([`aic3104-mixer.sh`](./firmware/audio/aic3104-mixer.sh)): `Line DAC` −18 dB, `Line` 0 dB (more clips the amplifier), mic PGA +10 dB (+30 dB only adds noise).

### Dynamixel
```bash
D="$HOME/dxl-venv/bin/python firmware/dynamixel/dxl_test.py"
$D scan --power             # all baud rates, protocols 2 and 1
$D info 32 --power          # model, voltage, temperature, position
$D steps 32 --power         # ±512 steps and back
$D sine 1 --centre          # sine ±1800 steps, 2 s period: reports lag and tracking error
```
`--power` switches +BATT onto the motor connectors (GPIO16) for the test only. Omit it for motors with their own supply.
Validated with an XL330-M077 (TTL) and a 24 V brushless emulating an XL430 (RS-485 elec_oladi): 50 Hz write+read without error.

## Known issues / next revision

Found during the bring-up (2026-12):
- **SP0503BAHT TVS on the CM4 USB D+/D−** (30 pF): breaks USB high-speed (enumeration loop, `error -71`). Removed on the prototype; use a < 1 pF USB 2.0 TVS.
- **BQ25792 default profile is Li-ion 2S (8.4 V)** after every battery connection, until the CM4 has booted and written the LiFePO4 profile: replace the 100k pull-down on **/CE by a pull-up** so that charging is off by default.
- **SW1 cannot wake a halted CM4 when USB is plugged** (the charger does not enter ship mode with VBUS present): route SW1 to `GLOBAL_EN` or GPIO3 too.
- The USB-PD source capability is not used to set the charger input current limit (draws 1.4 A from a default 5 V Type-C source).

## Basically
 - Designed with KiCAD 10.
