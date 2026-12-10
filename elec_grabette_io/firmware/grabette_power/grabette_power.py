#!/usr/bin/env python3
"""Grabette IO - power management (BQ25792 charger + HUSB238 USB-PD sink + SW1).

Hardware (elec_grabette_io, power_supply sheet):
  I2C1 (GPIO2/3)  : U11 BQ25792 @0x6B (2S charger, ship FET Q4), U10 HUSB238 @0x08
  GPIO6  <- BQ /INT  (10k pull-up to 3V3, active low)
  GPIO12 -> BQ /CE   (100k pull-down: charge enabled by default). The firmware
            drives it high at boot (gpio=12=op,dh): charge stays off until
            the daemon has written the LiFePO4 settings.
  GPIO27 <- SW1 / BQ /QON sense, through 220k (pressed = low).
            The CM4 pull-down on GPIO27 must be disabled (gpio=27=ip,pn).
  GPIO17 -> Q3 BSS123 drain on /QON: lets the CM4 "press" QON itself
            (100k pull-down, off at boot).

Power on : SW1 -> /QON low -> BQ leaves ship mode -> SYS -> 5V -> CM4 boots.
Power off: SW1 short press -> daemon runs `systemctl poweroff`; the
           system-shutdown hook writes SDRV_CTRL=ship with 10 s delay
           (SFET_PRESENT must be 1, the POR default is 0).

Usage:
  grabette_power.py status [--json]
  grabette_power.py watch [-i SECONDS]
  grabette_power.py daemon          (systemd service: init + button)
  grabette_power.py init            (battery settings, SFET_PRESENT=1, ADC on)

Battery: LiFePO4 2S, 6.4 V nominal, 2000 mAh. The BQ25792 POR default is a
Li-ion 2S profile (VREG 8.40 V!), so the settings below must be written after
every charger reset. VREG survives the charger watchdog, ICHG does not: the
daemon rewrites them and kicks the watchdog every 20 s.
  grabette_power.py ship            (enter ship mode in 10 s - cuts power!)
"""

import argparse
import json
import os
import subprocess
import sys
import time

from smbus2 import SMBus

I2C_BUS = 1
BQ_ADDR = 0x6B
PD_ADDR = 0x08

GPIO_CHIP = "/dev/gpiochip0"
GPIO_BTN = 27  # low = SW1 pressed
GPIO_INT = 6   # low = BQ interrupt
GPIO_CE = 12   # high = charge disabled

# LiFePO4 2S 2000 mAh
VREG_MV = 7200      # 3.60 V/cell end-of-charge voltage
ICHG_MA = 1000      # 0.5C
VRECHG_MV = 800     # recharge below VREG - 800 mV = 6.40 V (3.20 V/cell): a LiFePO4
                    # rests at ~6.65 V after charge, a smaller offset restarts
                    # the charge in a loop (coil whine, 6.6 <-> 7.1 V)

# ---------------------------------------------------------------- BQ25792
CHG_STAT = ["not charging", "trickle charge", "pre-charge", "fast charge (CC)",
            "taper charge (CV)", "reserved", "top-off timer", "charge done"]
VBUS_STAT = {0x0: "no input", 0x1: "USB SDP (500 mA)", 0x2: "USB CDP (1.5 A)",
             0x3: "USB DCP (3.25 A)", 0x4: "HVDCP (1.5 A)", 0x5: "unknown adapter (3 A)",
             0x6: "non-standard adapter", 0x7: "OTG mode", 0x8: "not qualified adapter",
             0xB: "powered from VBUS"}
WATCHDOG = ["disabled", "0.5 s", "1 s", "2 s", "20 s", "40 s", "80 s", "160 s"]
SDRV = ["idle", "shutdown mode", "ship mode", "system power reset"]

FAULTS_0 = ["VAC1_OVP", "VAC2_OVP", "CONV_OCP", "IBAT_OCP", "IBUS_OCP",
            "VBAT_OVP", "VBUS_OVP", "IBAT_REG"]           # REG20 bit0..7
FAULTS_1 = [None, None, "TSHUT", None, "OTG_UVP", "OTG_OVP",
            "VSYS_OVP", "VSYS_SHORT"]                       # REG21 bit0..7
TS_FLAGS = ["TS_HOT", "TS_WARM", "TS_COOL", "TS_COLD", "VBATOTG_LOW"]  # REG1F


class BQ25792:
    def __init__(self, bus):
        self.bus = bus

    def r8(self, reg):
        return self.bus.read_byte_data(BQ_ADDR, reg)

    def w8(self, reg, val):
        self.bus.write_byte_data(BQ_ADDR, reg, val & 0xFF)

    def r16(self, reg, signed=False):
        hi, lo = self.bus.read_i2c_block_data(BQ_ADDR, reg, 2)  # big-endian
        v = (hi << 8) | lo
        if signed and v & 0x8000:
            v -= 0x10000
        return v

    def update(self, reg, mask, val):
        old = self.r8(reg)
        self.w8(reg, (old & ~mask) | (val & mask))

    def part(self):
        p = self.r8(0x48)
        return {0b001: "BQ25792", 0b000: "BQ25798"}.get((p >> 3) & 7, "?"), p & 7

    def set_battery(self):
        """Write the LiFePO4 charge profile, return True if VREG reads back OK."""
        self.bus.write_i2c_block_data(BQ_ADDR, 0x01, [VREG_MV // 10 >> 8, VREG_MV // 10 & 0xFF])
        self.bus.write_i2c_block_data(BQ_ADDR, 0x03, [ICHG_MA // 10 >> 8, ICHG_MA // 10 & 0xFF])
        # REG0A VRECHG[3:0] = (offset - 50 mV) / 50 mV
        self.update(0x0A, 0x0F, (VRECHG_MV - 50) // 50)
        return self.r16(0x01) == VREG_MV // 10 and self.r16(0x03) == ICHG_MA // 10

    def init(self):
        ok = self.set_battery()
        self.kick_watchdog()
        # REG14 bit7 SFET_PRESENT: ship FET Q4 is populated -> enables ship
        # mode, shutdown mode and the /QON functions.
        # REG14 bit5 EN_IBAT: battery discharge current sensing (for IBAT ADC).
        self.update(0x14, 0xA0, 0xA0)
        # REG2E ADC_CTRL: ADC_EN=1, continuous, 15-bit, no averaging.
        self.w8(0x2E, 0x80)
        return ok

    def kick_watchdog(self):
        self.update(0x10, 0x08, 0x08)  # WD_RST

    def ship(self, delay=True, mode=2):
        """mode: 1=shutdown (exit only by adapter), 2=ship (exit by QON or adapter)."""
        self.update(0x14, 0x80, 0x80)
        # REG11 SDRV_CTRL[2:1], SDRV_DLY bit0 (0 = 10 s delay, 1 = no delay)
        self.update(0x11, 0x07, (mode << 1) | (0 if delay else 1))

    def status(self):
        s0, s1, s2, s3, s4 = (self.r8(r) for r in range(0x1B, 0x20))
        f0, f1 = self.r8(0x20), self.r8(0x21)
        cell = (self.r8(0x0A) >> 6) + 1
        adc_on = bool(self.r8(0x2E) & 0x80)
        d = {
            "part": "%s rev %d" % self.part(),
            "cells": cell,
            "vreg_V": self.r16(0x01) * 0.010,
            "ichg_A": self.r16(0x03) * 0.010,
            "iindpm_A": self.r16(0x06) * 0.010,
            "vindpm_V": self.r8(0x05) * 0.100,
            "vsysmin_V": 2.5 + (self.r8(0x00) & 0x3F) * 0.250,
            "vbus_present": bool(s0 & 0x01),
            "power_good": bool(s0 & 0x08),
            "iindpm_active": bool(s0 & 0x80),
            "vindpm_active": bool(s0 & 0x40),
            "watchdog_expired": bool(s0 & 0x20),
            "charge": CHG_STAT[(s1 >> 5) & 7],
            "input": VBUS_STAT.get((s1 >> 1) & 0xF, "reserved"),
            "battery_present": bool(s2 & 0x01),
            "thermal_reg": bool(s2 & 0x04),
            "vsys_reg": bool(s3 & 0x10),
            "ts": [n for i, n in enumerate(TS_FLAGS) if s4 >> i & 1] or ["normal"],
            "faults": [n for i, n in enumerate(FAULTS_0) if f0 >> i & 1]
                      + [n for i, n in enumerate(FAULTS_1) if n and f1 >> i & 1],
            "charge_enabled": bool(self.r8(0x0F) & 0x20),
            "hiz": bool(self.r8(0x0F) & 0x04),
            "watchdog": WATCHDOG[self.r8(0x10) & 7],
            "sfet_present": bool(self.r8(0x14) & 0x80),
            "sdrv_ctrl": SDRV[(self.r8(0x11) >> 1) & 3],
            "adc_enabled": adc_on,
        }
        if adc_on:
            d.update({
                "vbus_V": self.r16(0x35) / 1000,
                "ibus_A": self.r16(0x31, True) / 1000,
                "vbat_V": self.r16(0x3B) / 1000,
                "ibat_A": self.r16(0x33, True) / 1000,  # >0 charging, <0 discharging
                "vsys_V": self.r16(0x3D) / 1000,
                "ts_pct": round(self.r16(0x3F) * 0.0976563, 1),
                "tdie_C": self.r16(0x41, True) * 0.5,
            })
        return d


# ---------------------------------------------------------------- HUSB238
PD_V = ["unattached", "5V", "9V", "12V", "15V", "18V", "20V"]
PD_I = [0.5, 0.7, 1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5, 2.75, 3.0, 3.25, 3.5, 4.0, 4.5, 5.0]
PD_RESP = ["no response", "success", "?", "invalid command", "not supported",
           "transaction failed", "?", "?"]
TYPEC_5V_I = ["default (USB)", "1.5 A", "2.4 A", "3 A"]


class HUSB238:
    def __init__(self, bus):
        self.bus = bus

    def status(self):
        r = self.bus.read_i2c_block_data(PD_ADDR, 0x00, 8)
        s0, s1 = r[0], r[1]
        pdos = {}
        for i, v in enumerate(["5V", "9V", "12V", "15V", "18V", "20V"]):
            if r[2 + i] & 0x80:
                pdos[v] = PD_I[r[2 + i] & 0x0F]
        v = (s0 >> 4) & 0xF
        return {
            "attached": bool(s1 & 0x40),
            "cc": "CC2" if s1 & 0x80 else "CC1",
            "contract_V": PD_V[v] if v < len(PD_V) else "?",
            "contract_A": PD_I[s0 & 0xF] if v else None,
            "pd_response": PD_RESP[(s1 >> 3) & 7],
            "typec_5V_current": TYPEC_5V_I[s1 & 3] if s1 & 0x04 else None,
            "source_pdos_A": pdos,
        }


# ---------------------------------------------------------------- CLI
def read_all():
    with SMBus(I2C_BUS) as bus:
        out = {"charger": BQ25792(bus).status()}
        try:
            out["usb_pd"] = HUSB238(bus).status()
        except OSError as e:
            out["usb_pd"] = {"error": str(e)}
    return out


def fmt(d):
    c, p = d["charger"], d["usb_pd"]
    L = []
    L.append(f"== Chargeur {c['part']}  ({c['cells']}S, VREG {c['vreg_V']:.2f} V, "
             f"ICHG {c['ichg_A']:.2f} A, IINDPM {c['iindpm_A']:.2f} A)")
    if c["adc_enabled"]:
        L.append(f"  VBUS {c['vbus_V']:6.3f} V  IBUS {c['ibus_A']:+.3f} A")
        L.append(f"  VBAT {c['vbat_V']:6.3f} V  IBAT {c['ibat_A']:+.3f} A")
        L.append(f"  VSYS {c['vsys_V']:6.3f} V  TS {c['ts_pct']} %  Tdie {c['tdie_C']:.1f} °C")
    else:
        L.append("  ADC off (lancer `init`)")
    L.append(f"  charge : {c['charge']}  (enabled={c['charge_enabled']}, HiZ={c['hiz']})")
    L.append(f"  entrée : {c['input']}  PG={c['power_good']}  "
             f"IINDPM={c['iindpm_active']}  VINDPM={c['vindpm_active']}")
    L.append(f"  batterie présente={c['battery_present']}  TS={','.join(c['ts'])}  "
             f"thermal_reg={c['thermal_reg']}")
    L.append(f"  fautes : {', '.join(c['faults']) or 'aucune'}")
    L.append(f"  watchdog {c['watchdog']} (expiré={c['watchdog_expired']})  "
             f"SFET_PRESENT={c['sfet_present']}  SDRV={c['sdrv_ctrl']}")
    L.append("== USB-PD HUSB238")
    if "error" in p:
        L.append(f"  erreur : {p['error']}")
    else:
        L.append(f"  attaché={p['attached']} ({p['cc']})  contrat : {p['contract_V']}"
                 + (f" {p['contract_A']} A" if p['contract_A'] else ""))
        if p["typec_5V_current"]:
            L.append(f"  Type-C 5 V sans PD : {p['typec_5V_current']}")
        L.append(f"  PDO source : {p['source_pdos_A'] or 'aucun'}  "
                 f"(dernière requête : {p['pd_response']})")
    return "\n".join(L)


def cmd_daemon(args):
    import gpiod
    from gpiod.line import Bias, Direction, Edge, Value

    ce = gpiod.request_lines(
        GPIO_CHIP, consumer="grabette-power-ce",
        config={GPIO_CE: gpiod.LineSettings(direction=Direction.OUTPUT,
                                            output_value=Value.ACTIVE)})

    def configure():
        """Charge allowed only when the LiFePO4 profile is confirmed."""
        try:
            with SMBus(I2C_BUS) as bus:
                ok = BQ25792(bus).init()
        except OSError as e:
            print(f"grabette-power: I2C error {e}", flush=True)
            ok = False
        ce.set_value(GPIO_CE, Value.INACTIVE if ok else Value.ACTIVE)
        return ok

    ok = configure()
    print(f"grabette-power: LiFePO4 {VREG_MV / 1000:.2f} V / {ICHG_MA} mA, "
          f"SFET_PRESENT=1, ADC on, charge {'enabled' if ok else 'DISABLED'}", flush=True)

    req = gpiod.request_lines(
        GPIO_CHIP, consumer="grabette-power",
        config={GPIO_BTN: gpiod.LineSettings(direction=Direction.INPUT, bias=Bias.DISABLED,
                                             edge_detection=Edge.BOTH,
                                             debounce_period=__import__("datetime").timedelta(milliseconds=20))})
    pressed_at = None
    last_init = time.monotonic()
    while True:
        if req.wait_edge_events(1.0):
            for ev in req.read_edge_events():
                if ev.event_type == ev.Type.FALLING_EDGE:
                    pressed_at = time.monotonic()
                elif pressed_at is not None:
                    dt = time.monotonic() - pressed_at
                    pressed_at = None
                    print(f"grabette-power: SW1 pressed {dt:.2f} s", flush=True)
                    if args.min_press <= dt < 5.0:
                        print("grabette-power: poweroff", flush=True)
                        subprocess.run(["systemctl", "poweroff"])
        # Kick the 40 s charger watchdog and re-assert the settings (ICHG and
        # SFET_PRESENT are lost on a watchdog expiry / charger reset).
        if time.monotonic() - last_init > 20:
            last_init = time.monotonic()
            new_ok = configure()
            if new_ok != ok:
                print("grabette-power: charge " + ("enabled" if new_ok else
                      "DISABLED (battery profile not confirmed)"), flush=True)
            ok = new_ok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("status"); s.add_argument("--json", action="store_true")
    w = sub.add_parser("watch"); w.add_argument("-i", type=float, default=1.0)
    d = sub.add_parser("daemon"); d.add_argument("--min-press", type=float, default=0.1)
    sub.add_parser("init")
    sh = sub.add_parser("ship")
    sh.add_argument("--now", action="store_true", help="no 10 s delay")
    sh.add_argument("--shutdown-mode", action="store_true",
                    help="shutdown mode instead of ship mode (wake only by plugging an adapter)")
    args = ap.parse_args()

    if args.cmd == "status":
        d = read_all()
        print(json.dumps(d, indent=2, ensure_ascii=False) if args.json else fmt(d))
    elif args.cmd == "watch":
        while True:
            os.system("clear")
            print(time.strftime("%H:%M:%S"))
            print(fmt(read_all()))
            time.sleep(args.i)
    elif args.cmd == "init":
        with SMBus(I2C_BUS) as bus:
            BQ25792(bus).init()
    elif args.cmd == "ship":
        with SMBus(I2C_BUS) as bus:
            BQ25792(bus).ship(delay=not args.now, mode=1 if args.shutdown_mode else 2)
        print("ship/shutdown mode demandé" + ("" if args.now else " (dans 10 s)"))
    elif args.cmd == "daemon":
        cmd_daemon(args)


if __name__ == "__main__":
    sys.exit(main())
