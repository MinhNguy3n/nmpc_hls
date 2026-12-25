#!/usr/bin/env python3
"""Bifilar-pendulum calculator for the X500 (procedure section 4, method A).

Input: a CSV file with one row per trial.

  hang,m_kg,L_m,d_m,t20_s,theta_deg,props,plate_a_m,plate_b_m,note

  hang       level | rear | front | left | right | plate
  m_kg       mass of what hangs (drone as flown, or the plate)
  L_m        string length, top hook to the knot on the drone
  d_m        distance between the two strings (centre to centre)
  t20_s      time for 20 FULL periods
  theta_deg  tilt of the twist axis from the body axis, SIGNED:
             + when the landing-gear side faces slightly down
             (CoM below the tie points), - when the top (KV260)
             side faces slightly down. Blank for level and plate.
  props      on | off
  plate_a_m, plate_b_m   plate side lengths (plate rows only)

Output: per-trial T and I, per-hang mean/SD/CV, Izz, then Ixx and J_xz
from rear+front and Iyy and J_yz from left+right (exact 2x2 solve), each
with a 1-sigma estimate from the trial scatter and +-1 deg in theta.

  python3 bifilar.py trials.csv [--theta-sd 1.0]
  python3 bifilar.py --template > trials.csv
"""
import argparse
import csv
import math
import statistics as st
import sys

G = 9.81
TEMPLATE = """hang,m_kg,L_m,d_m,t20_s,theta_deg,props,plate_a_m,plate_b_m,note
plate,,1.29,,,,,,,reference plate trial 1
level,,1.29,0.17,45.3,,off,,,Izz trial from 2026-11-27 (mass still to fill in)
rear,,1.29,,,,on,,,
front,,1.29,,,,on,,,
left,,1.29,,,,on,,,
right,,1.29,,,,on,,,
"""


def i_bifilar(m, L, d, T):
    return m * G * d * d * T * T / (16 * math.pi ** 2 * L)


def solve_pair(I1, th1, I2, th2, Izz):
    """I1 = A c1 + Izz s1 + J p1 ;  I2 = A c2 + Izz s2 - J p2  (theta in rad)."""
    c1, s1, p1 = math.cos(th1) ** 2, math.sin(th1) ** 2, math.sin(2 * th1)
    c2, s2, p2 = math.cos(th2) ** 2, math.sin(th2) ** 2, math.sin(2 * th2)
    R1, R2 = I1 - Izz * s1, I2 - Izz * s2
    D = c1 * p2 + c2 * p1
    if abs(D) < 1e-9:
        # both angles ~0: J cannot be resolved, A is the mean
        return (R1 / c1 + R2 / c2) / 2, float("nan")
    return (R1 * p2 + R2 * p1) / D, (R1 * c2 - R2 * c1) / D


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="?")
    ap.add_argument("--theta-sd", type=float, default=1.0,
                    help="assumed 1-sigma error of each theta reading, deg")
    ap.add_argument("--template", action="store_true")
    a = ap.parse_args()
    if a.template:
        sys.stdout.write(TEMPLATE)
        return
    if not a.csv:
        ap.error("give a CSV file, or --template")

    hangs = {}
    print(f"{'hang':6} {'m':>6} {'L':>5} {'d':>6} {'t20':>6} {'T':>6} "
          f"{'theta':>6} {'I_hang':>9}  props")
    with open(a.csv, newline="") as f:
        for r in csv.DictReader(f):
            if not (r.get("t20_s") or "").strip():
                continue
            try:
                m, L, d = float(r["m_kg"]), float(r["L_m"]), float(r["d_m"])
                t20 = float(r["t20_s"])
            except ValueError:
                print(f"skipped (missing m, L or d): {r}")
                continue
            T = t20 / 20
            th = float(r["theta_deg"]) if (r.get("theta_deg") or "").strip() else 0.0
            I = i_bifilar(m, L, d, T)
            h = r["hang"].strip()
            hangs.setdefault(h, []).append((I, th, r))
            print(f"{h:6} {m:6.3f} {L:5.3f} {d:6.4f} {t20:6.2f} {T:6.4f} "
                  f"{th:6.1f} {I:9.6f}  {r.get('props', '')}")

    print("\nper hang: mean I, SD, CV, mean theta, n")
    agg = {}
    for h, rows in hangs.items():
        Is = [x[0] for x in rows]
        ths = [x[1] for x in rows]
        mI = st.mean(Is)
        sd = st.stdev(Is) if len(Is) > 1 else float("nan")
        agg[h] = (mI, sd / math.sqrt(len(Is)) if len(Is) > 1 else 0.0, st.mean(ths))
        print(f"  {h:6} {mI:9.6f}  SD {sd:9.6f}  CV {100 * sd / mI:5.2f} %  "
              f"theta {st.mean(ths):5.1f} deg  n={len(Is)}")

    if "plate" in hangs:
        r = hangs["plate"][0][2]
        try:
            pa, pb, pm = float(r["plate_a_m"]), float(r["plate_b_m"]), float(r["m_kg"])
            ref = pm * (pa * pa + pb * pb) / 12
            print(f"\nplate: measured {agg['plate'][0]:.6f}, computed {ref:.6f}, "
                  f"error {100 * (agg['plate'][0] / ref - 1):+.2f} %  (pass: within 5 %)")
        except (ValueError, KeyError):
            print("\nplate: fill in plate_a_m, plate_b_m and m_kg to check it")

    if "level" not in agg:
        print("\nno 'level' rows: Izz is needed for Ixx and Iyy")
        return
    Izz, sIzz, _ = agg["level"]
    print(f"\nIzz = {Izz:.6f} kg m^2  (1 sigma {sIzz:.6f} from the trial scatter)")

    tsd = math.radians(a.theta_sd)
    for (h1, h2, name, jname) in (("rear", "front", "Ixx", "J_xz"),
                                  ("left", "right", "Iyy", "J_yz")):
        if h1 not in agg or h2 not in agg:
            print(f"{name}: needs both '{h1}' and '{h2}' rows")
            continue
        (I1, s1, t1), (I2, s2, t2) = agg[h1], agg[h2]
        t1, t2 = math.radians(t1), math.radians(t2)
        A, J = solve_pair(I1, t1, I2, t2, Izz)
        # 1-sigma by numerical partials over the five inputs
        base = (I1, t1, I2, t2, Izz)
        sig = (s1, tsd, s2, tsd, sIzz)
        vA = vJ = 0.0
        for k in range(5):
            if sig[k] == 0:
                continue
            x = list(base)
            x[k] += sig[k]
            A2, J2 = solve_pair(*x)
            vA += (A2 - A) ** 2
            vJ += (J2 - J) ** 2
        print(f"{name} = {A:.6f} kg m^2  (1 sigma {math.sqrt(vA):.6f}, "
              f"{100 * math.sqrt(vA) / A:.1f} %)   "
              f"{jname} = {J:+.6f}  (1 sigma {math.sqrt(vJ):.6f})")
        if abs(math.degrees(t1) - math.degrees(t2)) <= 2:
            tm = (t1 + t2) / 2
            hand = ((I1 + I2) / 2 - Izz * math.sin(tm) ** 2) / math.cos(tm) ** 2
            print(f"      hand check, mean theta: {hand:.6f}")
        for t in (t1, t2):
            if abs(math.degrees(t)) > 20:
                print("      theta over 20 deg: use method B (the jig)")
                break


if __name__ == "__main__":
    main()
