#!/usr/bin/env python3
"""Grabette IO - check the on-board IMU and the Qwiic test sensors.

  I2C1 (GPIO2/3)  0x6A LSM6DSV16X IMU (on board)   also 0x6B BQ25792, 0x08 HUSB238
                                                    (only with USB power), 0x18 audio codec
  I2C4 (GPIO8/9, J10)  0x40 AS5600L    } test sensors used for the bring-up,
  I2C5 (GPIO10/11)     0x44 HDC302x    } adapt to what is plugged
  I2C6 (GPIO22/23)     0x40 INA219     }
Needs the i2c4/5/6 overlays of ../config.txt.
"""
import struct, time
from smbus2 import SMBus, i2c_msg

def check(name, fn):
    try:
        print(f"{name:10} {fn()}")
    except OSError as e:
        print(f"{name:10} not found ({e})")

def imu():
    with SMBus(1) as b:
        A = 0x6A
        who = b.read_byte_data(A, 0x0F)
        b.write_byte_data(A, 0x10, 0x04); b.write_byte_data(A, 0x11, 0x04)   # XL + G at 30 Hz
        time.sleep(0.3)
        t, gx, gy, gz, ax, ay, az = struct.unpack("<7h", bytes(b.read_i2c_block_data(A, 0x20, 14)))
        b.write_byte_data(A, 0x10, 0x00); b.write_byte_data(A, 0x11, 0x00)   # back to power-down
        g = 0.061e-3
        return (f"WHO_AM_I 0x{who:02x} (0x70 expected)  acc {ax*g:+.2f} {ay*g:+.2f} {az*g:+.2f} g  "
                f"|a| {((ax*ax+ay*ay+az*az)**.5)*g:.3f} g  gyro {gx*8.75e-3:+.1f} {gy*8.75e-3:+.1f} "
                f"{gz*8.75e-3:+.1f} dps  T {25 + t/256:.1f} °C")

def as5600l():
    with SMBus(4) as b:
        st = b.read_byte_data(0x40, 0x0B)
        raw = (b.read_byte_data(0x40, 0x0C) << 8 | b.read_byte_data(0x40, 0x0D)) & 0xFFF
        return f"status 0x{st:02x} magnet={'yes' if st & 0x20 else 'no'}  raw angle {raw} ({raw*360/4096:.1f}°)"

def hdc302x():
    with SMBus(5) as b:
        w, r = i2c_msg.write(0x44, [0x37, 0x81]), i2c_msg.read(0x44, 3); b.i2c_rdwr(w, r); m = list(r)
        b.i2c_rdwr(i2c_msg.write(0x44, [0x24, 0x00])); time.sleep(0.03)
        r = i2c_msg.read(0x44, 6); b.i2c_rdwr(r); d = list(r)
        return (f"manuf 0x{m[0]:02x}{m[1]:02x}  T {-45 + 175*((d[0]<<8)|d[1])/65535:.2f} °C  "
                f"RH {100*((d[3]<<8)|d[4])/65535:.1f} %")

def ina219():
    with SMBus(6) as b:
        r = lambda reg: (lambda v: ((v & 0xFF) << 8) | (v >> 8))(b.read_word_data(0x40, reg))
        vs = r(1); vs = vs - 65536 if vs & 0x8000 else vs
        return f"config 0x{r(0):04x}  Vbus {(r(2) >> 3) * 4e-3:.3f} V  Vshunt {vs * 10e-3:.2f} mV"

for n, f in (("IMU", imu), ("AS5600L", as5600l), ("HDC302x", hdc302x), ("INA219", ina219)):
    check(n, f)
