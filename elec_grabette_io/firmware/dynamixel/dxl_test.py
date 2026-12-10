#!/usr/bin/env python3
"""Grabette IO - Dynamixel bus test (rustypot).

Bus: UART3 /dev/ttyAMA3 (TX GPIO4, RX GPIO5), automatic direction from TX,
TTL (J3/J4) and RS-485 (J1/J2) in parallel. GPIO16 switches +BATT onto the
motor connectors (TPS22810, U4).

  dxl_test.py scan  [--power]                 all baud rates, protocols 2 and 1
  dxl_test.py info  ID [--baud B] [--power]   model, voltage, temperature, position
  dxl_test.py steps ID [--amp 512] [--power]  +amp / -amp / back, raw steps
  dxl_test.py sine  ID [--amp 1800] [--period 2] [--cycles 4] [--power]

--power drives GPIO16 high during the test and low afterwards. Leave it out
for a motor with its own supply (e.g. 24 V brushless on the RS-485 bus).
/!\\ +BATT is up to 7.2 V (LiFePO4 2S charging): over the 6.0 V max of XL330s.

Positions are handled as raw register values (works for genuine XL330/XL430
and for boards that emulate an XL430). Requires `pip install rustypot`
(see ../README.md).
"""
import argparse
import contextlib
import math
import subprocess
import time

from rustypot import MxPyController, Xl430PyController

PORT = "/dev/ttyAMA3"
BAUDS = (57600, 1_000_000, 115200, 2_000_000, 3_000_000, 4_000_000, 9600, 500_000)


@contextlib.contextmanager
def motor_power(on):
    if on:
        subprocess.run(["pinctrl", "set", "16", "op", "dh"], check=True)
        time.sleep(0.8)
    try:
        yield
    finally:
        if on:
            subprocess.run(["pinctrl", "set", "16", "op", "dl"], check=True)
            print("motor power off (GPIO16 low)")


def scan(_):
    for name, cls in (("protocol 2", Xl430PyController), ("protocol 1", MxPyController)):
        for baud in BAUDS:
            c = cls(PORT, baud, 0.03)
            try:
                found = (c.broadcast_scan() if c.supports_broadcast_ping()
                         else {i: None for i in range(0, 254) if c.ping(i)})
            finally:
                c.close()
            if found:
                print(f"{name} @ {baud:>8} baud: {found}  (id: model number)")
    print("scan done")


def reg(c, i, name):
    return c.read_register(i, name)


def info(a):
    c = Xl430PyController(PORT, a.baud, 0.05)
    try:
        for r in ("model_number", "firmware_version", "present_input_voltage", "present_temperature",
                  "present_position", "hardware_error_status", "operating_mode",
                  "min_voltage_limit", "max_voltage_limit", "torque_enable"):
            print(f"{r:22} {reg(c, a.id, r)}")
    finally:
        c.close()


def track(c, i, goals, dt, label):
    log = []
    t0 = time.time()
    for k, g in enumerate(goals):
        c.write_register(i, "goal_position", g)
        log.append((time.time() - t0, g, reg(c, i, "present_position")))
        time.sleep(max(0, t0 + (k + 1) * dt - time.time()))
    return log


def motion(a):
    c = Xl430PyController(PORT, a.baud, 0.02)
    try:
        p0 = reg(c, a.id, "present_position")
        c.write_register(a.id, "goal_position", p0)
        c.write_torque_enable(a.id, True)
        if not reg(c, a.id, "torque_enable"):
            print(f"torque refused, hardware error = {reg(c, a.id, 'hardware_error_status')} "
                  "(bit0 = input voltage)")
            return
        if a.cmd == "steps":
            for d in (+a.amp, -a.amp, 0):
                c.write_register(a.id, "goal_position", p0 + d)
                time.sleep(1.0)
                p = reg(c, a.id, "present_position")
                print(f"goal {d:+6d}  reached {p - p0:+6d}  error {reg(c, a.id, 'hardware_error_status')}")
        else:
            rate = 50
            n = int(a.period * a.cycles * rate)
            centre = 2048 if a.centre else p0
            # smooth move to the centre first
            track(c, a.id, [round(p0 + (centre - p0) * k / 25) for k in range(1, 26)], 0.02, "")
            goals = [centre + round(a.amp * math.sin(2 * math.pi * k / rate / a.period)) for k in range(n)]
            log = track(c, a.id, goals, 1 / rate, "sine")
            c.write_register(a.id, "goal_position", centre)
            time.sleep(0.5)
            g = [x[1] for x in log]
            p = [x[2] for x in log]
            skip = rate
            lag = min(range(40), key=lambda k: sum((p[j] - g[j - k]) ** 2 for j in range(skip, n)))
            res = math.sqrt(sum((p[j] - g[j - lag]) ** 2 for j in range(skip, n)) / (n - skip))
            print(f"{n} points in {log[-1][0]:.1f} s ({n / log[-1][0]:.0f} Hz)")
            print(f"position range {min(p) - centre:+d} .. {max(p) - centre:+d} (goal ±{a.amp})")
            print(f"lag {lag * 1000 // rate} ms, residual error after lag {res:.1f} steps "
                  f"({res * 360 / 4096:.1f}°)")
            if a.csv:
                with open(a.csv, "w") as f:
                    f.write("t,goal,pos\n")
                    f.writelines(f"{t:.3f},{gg - centre},{pp - centre}\n" for t, gg, pp in log)
    finally:
        with contextlib.suppress(Exception):
            c.write_torque_enable(a.id, False)
        c.close()
        print("torque off")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("scan")
    s.add_argument("--power", action="store_true")
    for name in ("info", "steps", "sine"):
        p = sub.add_parser(name)
        p.add_argument("id", type=int)
        p.add_argument("--baud", type=int, default=1_000_000)
        p.add_argument("--power", action="store_true")
        if name == "steps":
            p.add_argument("--amp", type=int, default=512)
        if name == "sine":
            p.add_argument("--amp", type=int, default=1800)
            p.add_argument("--period", type=float, default=2.0)
            p.add_argument("--cycles", type=int, default=4)
            p.add_argument("--centre", action="store_true",
                           help="oscillate around 2048 instead of the current position")
            p.add_argument("--csv", help="save t,goal,pos")
    a = ap.parse_args()
    with motor_power(a.power):
        {"scan": scan, "info": info, "steps": motion, "sine": motion}[a.cmd](a)


if __name__ == "__main__":
    main()
