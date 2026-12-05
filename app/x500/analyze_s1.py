"""Offline analysis of an S1 SITL session (run AFTER Gazebo has stopped; never alongside a run).
Label: SITL, mockup sniff-drone constants.

    /usr/bin/python3 app/x500/analyze_s1.py RUN_DIR [--gen app/x500/gen]

1. Hover: RMS 3-D position error (PX4 EKF odometry, and Gazebo ground truth) over the 30 s hover phase.
2. Steps (plan steps/full): for each position step, rise time 10-90 %, overshoot (% of the step), settling time
   to +-5 % of the step, and the number of oscillations (zero crossings of the error with |error| > 1 cm after
   the first crossing); the velocity step likewise on the velocity; the circle: RMS error to the reference.
   Rule (brief S1.3): no oscillation, overshoot < 20 %.
3. Rate doublets (plan rates/full): per axis, the body-rate response to +-0.5 rad/s: peak, rise time to 90 %,
   overshoot, oscillations after the doublet ends.
4. Open-loop plant check: Gazebo's measured per-rotor thrusts (k (10 |joint velocity|)^2) drive, from the
   ground-truth state at the start of every 0.5 s window, (a) quadrotor.py's model (the solver's) and (b) the
   exact rigid body with the same constants; the divergence from the ground truth at any point of the window
   is reported. Rule (brief S1.4): < 2 cm and < 1 deg per 0.5 s window. (b) tests frames, mixer and units;
   (a) - (b) is the solver model's own approximation (rigid_body.py).
Writes RUN_DIR/analysis.json and prints a summary.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import rigid_body as R  # noqa: E402

WINDOW_S = 0.5
POS_TOL_M, ANG_TOL_DEG = 0.02, 1.0


# ------------------------------------------------------------- helpers

def quat_to_euler_zyx(qw, qx, qy, qz):
    """(phi, theta, psi) with R = Rz(psi) Ry(theta) Rx(phi) from a unit quaternion (Hamilton, w first)."""
    phi = np.arctan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    theta = np.arcsin(np.clip(2 * (qw * qy - qz * qx), -1, 1))
    psi = np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return phi, theta, psi


def phase_windows(flight: dict, odom_t_us: np.ndarray) -> dict:
    """Phase name -> (t_start_us, t_end_us) in PX4 time, from the logged phase events."""
    ev = [e for e in flight["events"] if e["event"].startswith("phase ") or e["event"] == "land"]
    out = {}
    for a, b in zip(ev, ev[1:] + [None]):
        if a["event"] == "land":
            continue
        name = a["event"][len("phase "):]
        out[name] = (a["px4_t_us"], b["px4_t_us"] if b else odom_t_us[-1])
    return out


def step_metrics(t: np.ndarray, y: np.ndarray, y0: float, y1: float) -> dict:
    """Step from y0 to y1 at t[0]."""
    s = y1 - y0
    if abs(s) < 1e-9 or len(t) < 5:
        return {}
    r = (y - y0) / s                                          # normalized response
    tt = t - t[0]
    def first(cond):
        i = np.argmax(cond)
        return float(tt[i]) if cond.any() else float("nan")
    t10, t90 = first(r >= 0.1), first(r >= 0.9)
    over = max(0.0, float(r.max() - 1.0)) * 100.0
    outside = np.abs(r - 1.0) > 0.05
    settle = float(tt[np.where(outside)[0][-1] + 1]) if outside.any() and np.where(outside)[0][-1] + 1 < len(tt) \
        else (0.0 if not outside.any() else float("nan"))
    e = (y - y1)
    i0 = np.argmax(r >= 1.0) if (r >= 1.0).any() else len(r)
    sig = e[i0:][np.abs(e[i0:]) > 0.01]
    osc = int(np.sum(np.diff(np.sign(sig)) != 0)) if sig.size > 1 else 0
    return {"step": float(s), "rise_10_90_s": t90 - t10, "overshoot_pct": over, "settle_5pct_s": settle,
            "oscillations": osc, "final_error": float(e[-1])}


# ------------------------------------------------------------- analysis parts

def analyze_flight(run: Path) -> dict:
    flight = json.loads((run / "flight.json").read_text())
    od = np.load(run / "px4_odometry.npz")["a"]
    sp = np.load(run / "setpoints.npz")["a"]
    t = od[:, 0]
    ph = phase_windows(flight, t)
    res = {"plan": flight["plan"], "result": flight["result"], "counts": flight["counts"]}
    # hover (EKF)
    if "hover" in ph:
        a, b = ph["hover"]
        w = (t >= a) & (t < b)
        target = np.array(flight["origin_ned"]) + np.array([0, 0, -flight["alt"]])
        e = od[w, 1:4] - target
        n = np.linalg.norm(e, axis=1)
        res["hover"] = {"rms_3d_m": float(np.sqrt(np.mean(n ** 2))), "max_3d_m": float(n.max()),
                        "rms_xyz_m": np.sqrt(np.mean(e ** 2, axis=0)).tolist(), "samples": int(w.sum()),
                        "pass_lt_0p1m": bool(np.sqrt(np.mean(n ** 2)) < 0.1)}
    # position steps
    steps = {}
    for name, (a, b) in ph.items():
        if name.startswith("step_"):
            ax = "xyz".index(name.split("_")[1])
            w = (t >= a) & (t < b)
            spw = sp[(sp[:, 0] >= a) & (sp[:, 0] < b) & (sp[:, 1] == 0)]
            if not w.any() or not len(spw):
                continue
            y1 = spw[-1, 2 + ax]
            y0 = od[np.searchsorted(t, a) - 1, 1 + ax]
            steps[name] = step_metrics(t[w] * 1e-6, od[w, 1 + ax], y0, y1)
    if "vel_step_x" in ph:
        a, b = ph["vel_step_x"]
        w = (t >= a) & (t < b)
        steps["vel_step_x"] = step_metrics(t[w] * 1e-6, od[w, 4], od[np.searchsorted(t, a) - 1, 4], 0.5)
    if "circle" in ph:
        a, b = ph["circle"]
        w = (t >= a) & (t < b)
        sw = sp[(sp[:, 0] >= a) & (sp[:, 0] < b) & (sp[:, 1] == 0)]
        ref = np.stack([np.interp(t[w], sw[:, 0], sw[:, 2 + k]) for k in range(3)], axis=1)
        e = np.linalg.norm(od[w, 1:4] - ref, axis=1)
        steps["circle"] = {"rms_3d_m": float(np.sqrt(np.mean(e ** 2))), "max_3d_m": float(e.max())}
    if steps:
        pos = [v for k, v in steps.items() if k.startswith("step_") or k == "vel_step_x"]
        res["steps"] = steps
        # valid only for a completed run whose measured steps are the commanded ones (0.5 m, 0.5 m/s, +-0.1)
        expected = {k: 0.5 for k in steps if k.startswith("step_") or k == "vel_step_x"}
        bad = [k for k in expected if not steps[k] or abs(abs(steps[k]["step"]) - expected[k]) > 0.1]
        complete = flight["result"].get("outcome") == "complete" and len(expected) == 7
        res["steps_rule"] = {"max_overshoot_pct": max((v.get("overshoot_pct", float("nan")) for v in pos), default=float("nan")),
                             "max_oscillations": max((v.get("oscillations", -1) for v in pos), default=-1),
                             "valid": bool(complete and not bad), "invalid_steps": bad,
                             "pass": bool(complete and not bad and all(v["overshoot_pct"] < 20 and v["oscillations"] == 0
                                                                       for v in pos))}
    # rate doublets (body rates FRD from the odometry)
    rates = {}
    for name, (a, b) in ph.items():
        if name.startswith("rate_") and not name.endswith("_recover"):
            k = ("roll", "pitch", "yaw").index(name.split("_")[1])
            lead = flight.get("rate_lead_s", 0.0)
            w = (t >= a + lead * 1e6) & (t < b + 3e6)
            tt = (t[w] - a) * 1e-6 - lead
            wr = od[w, 11 + k]
            first = tt < 0.4
            pk = float(wr[first].max()) if first.any() else float("nan")
            r90 = float(tt[np.argmax(wr >= 0.45)]) if (wr[first] >= 0.45).any() else float("nan")
            after = wr[tt > 1.0]
            sig = after[np.abs(after) > 0.05]
            rates[name] = {"peak_first_half_rad_s": pk, "rise_to_90pct_s": r90,
                           "overshoot_pct": max(0.0, (float(wr[tt < 0.8].max()) - 0.5) / 0.5 * 100),
                           "min_second_half_rad_s": float(wr[(tt >= 0.4) & (tt < 0.8)].min()),
                           "oscillations_after": int(np.sum(np.diff(np.sign(sig)) != 0)) if sig.size > 1 else 0,
                           "max_abs_after_1s": float(np.abs(after).max()) if after.size else float("nan")}
    if rates:
        res["rates"] = rates
    return res


def open_loop(run: Path, kf_gz: float, slowdown: float = 10.0, g: float = 9.81) -> dict:
    gt = np.load(run / "ground_truth.npz")["a"]
    js = np.load(run / "joint_states.npz")["a"]
    if len(gt) < 100 or len(js) < 100:
        return {"error": "no ground truth"}
    t = gt[:, 0]
    phi, th, psi = quat_to_euler_zyx(gt[:, 4], gt[:, 5], gt[:, 6], gt[:, 7])
    eul = np.unwrap(np.stack([phi, th, psi], axis=1), axis=0)
    pos = gt[:, 1:4]
    vel = np.gradient(pos, t, axis=0)                       # world-frame velocity (exact physics, 250 Hz)
    eul_d = np.gradient(eul, t, axis=0)
    X = np.hstack([pos, eul, vel, eul_d])
    tj = js[:, 0]
    thrust = kf_gz * (slowdown * js[:, 1:5]) ** 2           # per-rotor thrust from the joint speeds
    airborne = pos[:, 2] > 0.3
    res = {"windows": [], "rule": {"pos_m": POS_TOL_M, "ang_deg": ANG_TOL_DEG, "window_s": WINDOW_S}}
    t0 = t[0]
    while t0 + WINDOW_S <= t[-1]:
        i0, i1 = np.searchsorted(t, t0), np.searchsorted(t, t0 + WINDOW_S)
        if airborne[i0:i1].all() and i1 - i0 > 10:
            xa = X[i0].copy()
            xb = X[i0].copy()
            dp_a = dp_b = da_a = da_b = 0.0
            ok_box = True
            for i in range(i0, i1 - 1):
                h = t[i + 1] - t[i]
                tm = t[i] + h / 2
                w = np.array([np.interp(tm, tj, thrust[:, k]) for k in range(4)])
                ok_box &= R.in_box(w)
                xa = R.rk4(R.solver_derivative_w, xa, w, h)
                xb = R.rk4(lambda x, u: R.rigid_derivative_w(x, u, g), xb, w, h)
                dp_a = max(dp_a, np.linalg.norm(xa[0:3] - X[i + 1, 0:3]))
                dp_b = max(dp_b, np.linalg.norm(xb[0:3] - X[i + 1, 0:3]))
                da_a = max(da_a, np.degrees(np.abs(xa[3:6] - X[i + 1, 3:6]).max()))
                da_b = max(da_b, np.degrees(np.abs(xb[3:6] - X[i + 1, 3:6]).max()))
            res["windows"].append({"t0": float(t0 - t[0]), "pos_model_m": dp_a, "ang_model_deg": da_a,
                                   "pos_rigid_m": dp_b, "ang_rigid_deg": da_b, "in_box": bool(ok_box),
                                   "max_tilt_deg": float(np.degrees(np.abs(X[i0:i1, 3:5]).max())),
                                   "max_rate_rad_s": float(np.abs(X[i0:i1, 9:12]).max())})
        t0 += WINDOW_S
    W = res["windows"]
    if W:
        for m in ("model", "rigid"):
            p = np.array([w[f"pos_{m}_m"] for w in W])
            a = np.array([w[f"ang_{m}_deg"] for w in W])
            res[m] = {"n_windows": len(W), "pos_median_m": float(np.median(p)), "pos_max_m": float(p.max()),
                      "ang_median_deg": float(np.median(a)), "ang_max_deg": float(a.max()),
                      "share_pass": float(np.mean((p < POS_TOL_M) & (a < ANG_TOL_DEG)))}
        res["in_box_share"] = float(np.mean([w["in_box"] for w in W]))
    return res


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    ap.add_argument("--gen", default=str(HERE / "gen"))
    ap.add_argument("--no-open-loop", action="store_true")
    a = ap.parse_args(argv)
    run = Path(a.run)
    summ = json.loads((Path(a.gen) / "summary.json").read_text())
    out = {"label": "SITL, mockup sniff-drone constants; offline analysis", "run": str(run),
           "flight": analyze_flight(run)}
    if not a.no_open_loop:
        out["open_loop"] = open_loop(run, summ["derived"]["kf_gz"], g=summ["derived"]["gravity"])
    (run / "analysis.json").write_text(json.dumps(out, indent=1, default=float))
    f = out["flight"]
    print(json.dumps({k: f[k] for k in f if k in ("result", "hover", "steps_rule", "rates")}, indent=1, default=float))
    if "steps" in f:
        for k, v in f["steps"].items():
            print(f"  {k:16s}", {kk: round(vv, 3) if isinstance(vv, float) else vv for kk, vv in v.items()})
    if "open_loop" in out and "model" in out["open_loop"]:
        ol = out["open_loop"]
        print("open loop: model", {k: round(v, 4) for k, v in ol["model"].items()})
        print("open loop: rigid", {k: round(v, 4) for k, v in ol["rigid"].items()}, "in-box share", round(ol["in_box_share"], 3))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
