"""Held-tilt table (STOP S1 review, decision 2; offline, before S4): the solver model's attitude and position error
against the exact rigid body per 0.5 s window, with the tilt held near 5/10/15/20 deg. SITL; mockup constants.

Per sample: tilt alpha in a random direction (roll/pitch split), random yaw, Euler rates uniform in +-RATE rad/s,
collective thrust m g / cos(alpha) (holds altitude at that tilt), body torques uniform in +-TAU N m, constant over the
window; both models integrated from the same state with the same per-rotor thrusts (RK4, 1 ms). Reported: the
largest Euler-angle and position divergence within the window (median, p95, max over N samples per tilt).
    /usr/bin/python3 app/x500/held_tilt_table.py [--n 300]
"""
from __future__ import annotations
import argparse, json, math, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import rigid_body as R

RATE, TAU, WINDOW, H = 0.3, 0.3, 0.5, 1e-3

def thrusts(T, tau):
    """Per-rotor w from collective T and body torques (the solver's mixer)."""
    u_param = np.r_[T - 4 * R.B_HOVER, tau] / np.array([R.KF, R.L_ARM * R.KF, R.L_ARM * R.KF, R.KM])
    Minv = np.array([[0.25, 0, -0.5, -0.25], [0.25, -0.5, 0, 0.25], [0.25, 0, 0.5, -0.25], [0.25, 0.5, 0, 0.25]])
    return R.B_HOVER + Minv @ u_param

def table(n, tilts=(5, 10, 15, 20), seed=0):
    rng = np.random.default_rng(seed); out = {}
    for a_deg in tilts:
        a = math.radians(a_deg); ang, pos = [], []
        for _ in range(n):
            d = rng.uniform(0, 2 * math.pi)
            x = np.zeros(12); x[2] = 1.5
            x[3], x[4] = a * math.cos(d), a * math.sin(d); x[5] = rng.uniform(-math.pi, math.pi)
            x[9:12] = rng.uniform(-RATE, RATE, 3)
            w = thrusts(R.MASS * R.G / (math.cos(x[3]) * math.cos(x[4])), rng.uniform(-TAU, TAU, 3))
            xa, xb = x.copy(), x.copy(); da = dp = 0.0
            for _ in range(int(round(WINDOW / H))):
                xa = R.rk4(R.solver_derivative_w, xa, w, H); xb = R.rk4(R.rigid_derivative_w, xb, w, H)
                da = max(da, math.degrees(np.abs(xa[3:6] - xb[3:6]).max())); dp = max(dp, np.linalg.norm(xa[0:3] - xb[0:3]))
            ang.append(da); pos.append(dp)
        ang, pos = np.array(ang), np.array(pos)
        out[a_deg] = {"n": n, "ang_deg": {"median": float(np.median(ang)), "p95": float(np.percentile(ang, 95)), "max": float(ang.max())},
                      "pos_cm": {"median": float(np.median(pos) * 100), "p95": float(np.percentile(pos, 95) * 100), "max": float(pos.max() * 100)},
                      "share_ang_lt_1deg": float(np.mean(ang < 1.0))}
    return out

if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--n", type=int, default=300); a = ap.parse_args()
    t = table(a.n)
    print(json.dumps({"label": "offline, solver model vs exact rigid body, mockup constants", "rate_rad_s": RATE, "tau_Nm": TAU, "window_s": WINDOW, "table": t}, indent=1))
