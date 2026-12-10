#!/usr/bin/env python3
"""Grabette IO - état de charge et consommation (lecture du BQ25792).

  grabette_battery.py                 une mesure
  grabette_battery.py -w [-i 2]       en continu
  grabette_battery.py --csv log.csv   en continu + enregistrement CSV
  grabette_battery.py --json          une mesure, sortie JSON

Batterie : LiFePO4 2S, 6,4 V nominal, 2000 mAh.
Le % est estimé à partir de la tension (courbe OCV LiFePO4), corrigée de la
chute ohmique (--rpack). Attention : le plateau LiFePO4 est très plat
(~3,25-3,33 V/élt entre 20 et 90 %), l'estimation y est grossière (±15-20 %).
Elle n'est fiable qu'aux extrémités (presque vide / presque plein).
"""

import argparse
import csv
import json
import os
import sys
import time

from smbus2 import SMBus

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from grabette_power import BQ25792, CHG_STAT, I2C_BUS, VBUS_STAT  # noqa: E402

# OCV LiFePO4 par élément au repos (V) -> % (approximatif)
OCV = [(2.80, 0), (3.00, 3), (3.10, 6), (3.20, 12), (3.23, 20), (3.25, 30),
       (3.27, 40), (3.29, 50), (3.30, 60), (3.31, 70), (3.33, 80), (3.35, 90),
       (3.40, 98), (3.45, 100)]


def soc_from_cell(v):
    if v <= OCV[0][0]:
        return 0.0
    for (v0, p0), (v1, p1) in zip(OCV, OCV[1:]):
        if v <= v1:
            return p0 + (p1 - p0) * (v - v0) / (v1 - v0)
    return 100.0


def measure(bq, samples=5):
    """Moyenne de quelques lectures ADC (l'ADC tourne en continu)."""
    acc = {"vbus": 0, "ibus": 0, "vbat": 0, "ibat": 0, "vsys": 0}
    for i in range(samples):
        acc["vbus"] += bq.r16(0x35) / 1000
        acc["ibus"] += bq.r16(0x31, True) / 1000
        acc["vbat"] += bq.r16(0x3B) / 1000
        acc["ibat"] += bq.r16(0x33, True) / 1000
        acc["vsys"] += bq.r16(0x3D) / 1000
        if i < samples - 1:
            time.sleep(0.05)
    m = {k: v / samples for k, v in acc.items()}
    m["tdie"] = bq.r16(0x41, True) * 0.5
    s1 = bq.r8(0x1C)
    m["charge"] = CHG_STAT[(s1 >> 5) & 7]
    m["input"] = VBUS_STAT.get((s1 >> 1) & 0xF, "reserved")
    m["cells"] = (bq.r8(0x0A) >> 6) + 1
    return m


def compute(m, rpack, capacity_mah):
    p_in = m["vbus"] * m["ibus"]
    p_bat = m["vbat"] * m["ibat"]          # >0 charge, <0 décharge
    # Puissance consommée par la carte (sortie SYS), pertes du chargeur incluses
    # quand on est sur secteur.
    p_sys = p_in - p_bat if p_in > 0.05 else -p_bat
    v_ocv = m["vbat"] - m["ibat"] * rpack
    soc = soc_from_cell(v_ocv / m["cells"])
    r = dict(m, p_in=p_in, p_bat=p_bat, p_sys=p_sys, v_ocv=v_ocv, soc=soc, eta_h=None)
    if capacity_mah:
        if m["ibat"] < -0.02:
            r["eta_h"] = capacity_mah / 1000 * soc / 100 / -m["ibat"]
            r["eta_kind"] = "autonomie"
        elif m["ibat"] > 0.02:
            r["eta_h"] = capacity_mah / 1000 * (100 - soc) / 100 / m["ibat"]
            r["eta_kind"] = "charge pleine dans"
    return r


def hm(h):
    return f"{int(h)}h{int(h * 60) % 60:02d}"


def bar(pct, n=20):
    k = round(pct / 100 * n)
    return "█" * k + "░" * (n - k)


def fmt(r):
    src = "secteur" if r["vbus"] > 3.5 else "batterie"
    L = [f"Batterie  {bar(r['soc'])} {r['soc']:5.1f} %   "
         f"{r['vbat']:.3f} V ({r['vbat'] / r['cells']:.3f} V/élt, OCV≈{r['v_ocv']:.2f} V)",
         f"Courant   {r['ibat']:+.3f} A  ({r['p_bat']:+.2f} W)   état : {r['charge']}",
         f"Carte     {r['p_sys']:.2f} W consommés   VSYS {r['vsys']:.3f} V   Tdie {r['tdie']:.1f} °C",
         f"Entrée    {src} : {r['vbus']:.3f} V × {r['ibus']:.3f} A = {r['p_in']:.2f} W  ({r['input']})"]
    if r["eta_h"] is not None:
        L.append(f"Estimation {r['eta_kind']} : {hm(r['eta_h'])}")
    return "\n".join(L)


FIELDS = ["time", "vbat", "ibat", "soc", "vbus", "ibus", "vsys", "p_in", "p_bat", "p_sys", "tdie", "charge"]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-w", "--watch", action="store_true", help="affichage continu")
    ap.add_argument("-i", "--interval", type=float, default=2.0, help="période en s (défaut 2)")
    ap.add_argument("--csv", metavar="FICHIER", help="enregistre en continu dans un CSV")
    ap.add_argument("--json", action="store_true", help="une mesure en JSON")
    ap.add_argument("--capacity", type=float, default=2000, metavar="mAh",
                    help="capacité batterie (défaut 2000), 0 = pas d'estimation")
    ap.add_argument("--rpack", type=float, default=0.10, metavar="OHM",
                    help="résistance interne du pack pour corriger le %% (défaut 0.10)")
    a = ap.parse_args()

    with SMBus(I2C_BUS) as bus:
        bq = BQ25792(bus)
        if not bq.r8(0x2E) & 0x80:      # ADC éteint (service non lancé) : l'allumer
            bq.w8(0x2E, 0x80)
            time.sleep(0.5)

        if a.json:
            r = compute(measure(bq), a.rpack, a.capacity)
            r = {k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()}
            print(json.dumps(r, indent=2, ensure_ascii=False))
            return
        if not (a.watch or a.csv):
            print(fmt(compute(measure(bq), a.rpack, a.capacity)))
            return

        f = w = None
        if a.csv:
            new = not os.path.exists(a.csv)
            f = open(a.csv, "a", newline="")
            w = csv.DictWriter(f, FIELDS, extrasaction="ignore")
            if new:
                w.writeheader()
        try:
            while True:
                r = compute(measure(bq), a.rpack, a.capacity)
                r["time"] = time.strftime("%Y-%m-%d %H:%M:%S")
                if w:
                    w.writerow({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()})
                    f.flush()
                if a.watch:
                    print("\033[H\033[J" + r["time"] + "\n" + fmt(r), flush=True)
                elif w:
                    print(f"{r['time']}  {r['vbat']:.3f} V  {r['ibat']:+.3f} A  "
                          f"{r['soc']:.0f} %  {r['p_sys']:.2f} W", flush=True)
                time.sleep(a.interval)
        except KeyboardInterrupt:
            pass
        finally:
            if f:
                f.close()


if __name__ == "__main__":
    main()
