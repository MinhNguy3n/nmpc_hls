"""N2 (X500, handoff 2026-12-05-claude-to-claude-x500-go-n2-n1-w8.md section 2): a latency-compensated starting state.
OFFLINE on existing SIL logs (T1 evaluation runs, H0 W3 runs). Label: diagnostic, SIL logs. Causal variants only:
everything a live node could compute at t_meas from data it has or can subscribe to.

Delays (fitted ONCE here, by cross-correlation on the steady-state ticks of both run sets pooled, 5 ms grid, as in S; they
become fixed constants for N1 and are never refitted on N1's runs):
  L_a    the node's logged a (80 ms backward difference at t_meas, held) against the truth-based a: logged a at tick
         = truth a at t_apply - L_a
  L_px4  PX4's vehicle_local_position ax/ay sampled at t_meas against the truth-based a: = truth a at t_meas - L_px4
Variants (each gives the state at t_apply, then D1 runs unchanged: setpoints actually sent, solver form, stages 5/10/25):
  S0     logged x_pred (anchor)             S1   truth p, v, a at t_apply (anchor)       S3a  logged p, v; PX4 a at t_meas
  N2a    start at t_e = t_apply - L_a: p, v from the odometry buffer at t_e, a = the logged a, p_sp = the setpoint in
         force at t_e; propagate with the PX4CL solver form driven by the setpoints actually sent from t_e to t_apply
  N2b    as N2a with PX4's a at t_e = t_meas - L_px4 (p, v from the odometry at that t_e)
  N2c    p, v from the odometry at t_meas; a = N2a's propagated a at t_meas; the solver form from t_meas to t_apply
         (instead of v dt with a held)
Also: the starting-state error at t_apply (p, v, a vs truth; the +6 mm along-track lead), and the per-tick Python cost of
the propagation (median, max) against the charged delay.
CHOICE FOR N1 (fixed in the handoff): the causal variant (N2a/b/c or S3a) with the lowest steady RMS at 0.5 s; if it beats
S3a by < 3 percentage points of reduction, S3a; if none reaches S3a's 20.7 %, S3a. Written to n2_latency.json ("n1_choice").

    nice -n 19 /usr/bin/python3 -s app/x500/n2_latency.py            -> ~/nmpc_sim/logs/x500_sitl/n2_latency.json
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_s5b as A5  # noqa: E402
import d_model_error as D  # noqa: E402
import planner_cl as PC  # noqa: E402
import px4cl_model as M  # noqa: E402
import references as REF  # noqa: E402
import s_start_state as SS  # noqa: E402

LOGS = A5.LOGS
NH, TS = 25, 0.05
VARIANTS = ("S0", "S1", "S3a", "N2a", "N2b", "N2c")
SHIFTS = np.round(np.arange(-0.05, 0.2001, 0.005), 3)


def odom_full(run_dir: Path):
    od = np.load(run_dir / "odom.npz")["a"]
    ok = od[:, 4] > 0.5
    t, p, v = od[ok, 3], od[ok, 5:8], od[ok, 11:14]
    keep = np.r_[True, np.diff(t) > 1e-9]
    return t[keep], p[keep], v[keep]


def at(t, ts, vals):
    return np.array([np.interp(t, ts, vals[:, i]) for i in range(vals.shape[1])])


def propagate(x0, t0, t1, tsp, psp, vsp):
    """Solver form from t0 to t1 (RK4, steps <= 10 ms), p_sp and v_sp = the setpoint in force at each step."""
    x = np.asarray(x0, float).copy()
    if t1 <= t0:
        return x
    n = max(1, int(math.ceil((t1 - t0) / 0.01 - 1e-9)))
    h = (t1 - t0) / n
    for k in range(n):
        t = t0 + k * h
        j = int(np.clip(np.searchsorted(tsp, t, side="right") - 1, 0, len(tsp) - 1))
        x[9:12] = psp[j]
        u = np.nan_to_num(vsp[j]) / M.U_SCALE

        def f(xx):
            dd = M.derivative_solver(xx, u)
            dd[9:12] = 0.0
            return dd
        k1 = f(x)
        k2 = f(x + h / 2 * k1)
        k3 = f(x + h / 2 * k2)
        k4 = f(x + h * k3)
        x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return x


def collect(datasets):
    """Per tick: what the delay fits and the variants need."""
    out = []
    for d, rd in datasets:
        S = d["S"]
        tk = np.load(rd / "ticks.npz")["a"]
        t_meas_of = {int(r[0]): float(r[2]) for r in tk}
        at_truth = SS.truth_acc(d)
        pa = SS.px4_acc(d["run"])
        to, po, vo = odom_full(rd)
        for j in D.ticks(d, 2):
            k = int(S["k"][j, 0])
            if k not in t_meas_of:
                continue
            out.append({"d": d, "rd": rd, "j": j, "t_a": float(S["t_apply"][j, 0]), "t_m": t_meas_of[k],
                        "at_truth": at_truth, "pa": pa, "odom": (to, po, vo)})
    return out


def fit_delay(cases, which):
    best_c, best_s = -2, None
    curve = {}
    for sh in SHIFTS:
        xs, ys = [], []
        for c in cases:
            if c["t_a"] - c["d"]["t0"] < D.T_TRANSIENT:
                continue
            if which == "logged":
                a = c["d"]["S"]["x_pred"][c["j"]][6:8]
                tref = c["t_a"] - sh
            else:
                a = at(c["t_m"], c["pa"][0], c["pa"][1])[0:2]
                tref = c["t_m"] - sh
            tr = at(tref, c["d"]["tg"], c["at_truth"])[0:2]
            xs += list(a)
            ys += list(tr)
        cc = float(np.corrcoef(xs, ys)[0, 1])
        curve[float(sh)] = cc
        if cc > best_c:
            best_c, best_s = cc, float(sh)
    return best_s, best_c, curve


def starts(c, L_a, L_px4, cost):
    d, j, t_a, t_m = c["d"], c["j"], c["t_a"], c["t_m"]
    S = d["S"]
    x_log = S["x_pred"][j]
    to, po, vo = c["odom"]
    tsp, psp, vsp = D.setpoints(d, t_a, back=0.4)
    tr = D.truth_at(d, t_a)
    a_tr = at(t_a, d["tg"], c["at_truth"])
    x = {"S0": x_log.copy(), "S1": np.r_[tr[0:3], tr[6:9], a_tr[0], a_tr[1], 0.0, x_log[9:12]]}
    a_px4 = at(t_m, c["pa"][0], c["pa"][1])
    x["S3a"] = np.r_[x_log[0:6], a_px4[0], a_px4[1], 0.0, x_log[9:12]]

    def psp_at(t):
        jj = int(np.clip(np.searchsorted(tsp, t, side="right") - 1, 0, len(tsp) - 1))
        return psp[jj]
    t0 = time.perf_counter()
    te = t_a - L_a
    x0 = np.r_[at(te, to, po), at(te, to, vo), x_log[6], x_log[7], 0.0, psp_at(te)]
    x["N2a"] = propagate(x0, te, t_a, tsp, psp, vsp)
    cost["N2a"].append(time.perf_counter() - t0)
    t0 = time.perf_counter()
    te2 = t_m - L_px4
    x0b = np.r_[at(te2, to, po), at(te2, to, vo), a_px4[0], a_px4[1], 0.0, psp_at(te2)]
    x["N2b"] = propagate(x0b, te2, t_a, tsp, psp, vsp)
    cost["N2b"].append(time.perf_counter() - t0)
    t0 = time.perf_counter()
    if t_m > te:
        a_m = propagate(x0, te, t_m, tsp, psp, vsp)[6:8]
    else:
        a_m = x0[6:8]
    x0c = np.r_[at(t_m, to, po), at(t_m, to, vo), a_m[0], a_m[1], 0.0, psp_at(t_m)]
    x["N2c"] = propagate(x0c, t_m, t_a, tsp, psp, vsp)
    cost["N2c"].append(time.perf_counter() - t0)
    for v in x.values():
        v[8] = 0.0
    return x, tr, a_tr


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=str(LOGS / "n2_latency.json"))
    a = ap.parse_args(argv)
    PC.use_point("x500_est_h0")
    sets = {"T1": "o2_eval_T1_{ref}_seed{s}_*", "H0_W3": "h0_sil_w3_{ref}_seed{s}_*"}
    data = {k: [] for k in sets}
    for k, pat in sets.items():
        for ref in REF.NAMES:
            for s in (1, 2, 3, 4, 5):
                rd = A5.A3.latest(pat.format(ref=ref, s=s))
                data[k].append((D.load(rd), rd))
    cases = {k: collect(v) for k, v in data.items()}
    pooled = cases["T1"] + cases["H0_W3"]
    L_a, c_a, curve_a = fit_delay(pooled, "logged")
    L_px4, c_p, curve_p = fit_delay(pooled, "px4")
    res = {"label": "N2: latency-compensated starting state (diagnostic, SIL logs)",
           "delays": {"L_a_s": L_a, "corr_L_a": c_a, "L_px4_s": L_px4, "corr_L_px4": c_p,
                      "fitted_on": "steady-state ticks, T1 + H0 W3 pooled, 5 ms grid; fixed for N1",
                      "corr_curve_logged": curve_a, "corr_curve_px4": curve_p}}
    print("delays", L_a, round(c_a, 5), L_px4, round(c_p, 5), flush=True)
    for k, cs in cases.items():
        rows, st_err = [], []
        cost = {v: [] for v in ("N2a", "N2b", "N2c")}
        for c in cs:
            xs0, tr, a_tr = starts(c, L_a, L_px4, cost)
            d = c["d"]
            tsp, psp, vsp = D.setpoints(d, c["t_a"])
            rec = {"t_rel": c["t_a"] - d["t0"]}
            r, tang, norm = D.frame(d["ref"], c["t_a"] - d["t0"], d["yaw"])
            se = {"t_rel": rec["t_rel"]}
            for name, x0 in xs0.items():
                xs = D.sim(x0, c["t_a"], tsp, psp, vsp, int(round(NH * TS / D.H)))
                for i in (5, 10, 25):
                    t = c["t_a"] + i * TS
                    tt = D.truth_at(d, t)
                    rr, tg_, nm_ = D.frame(d["ref"], t - d["t0"], d["yaw"])
                    rec[f"{name}_p{i}"] = D.project(xs[int(round(i * TS / D.H)), 0:3] - tt[0:3], tg_, nm_).tolist()
                se[name] = {"p": D.project(x0[0:3] - tr[0:3], tang, norm).tolist(),
                            "v": D.project(x0[3:6] - tr[6:9], tang, norm).tolist(),
                            "a": D.project(np.r_[x0[6:8], 0.0] - np.r_[a_tr[0:2], 0.0], tang, norm).tolist()}
            rows.append(rec)
            st_err.append(se)
        steady = lambda r: r["t_rel"] >= D.T_TRANSIENT                      # noqa: E731
        o = {"n_ticks": len(rows), "variants": {}}
        for v in VARIANTS:
            o["variants"][v] = {f"stage{i}": SS.rms3(rows, f"{v}_p{i}", steady) for i in (5, 10, 25)}
        s0 = o["variants"]["S0"]["stage10"]["rms3d_m"]
        o["steady_rms3d_0p5s_m"] = {v: o["variants"][v]["stage10"]["rms3d_m"] for v in VARIANTS}
        o["reduction_vs_S0"] = {v: 1 - x / s0 for v, x in o["steady_rms3d_0p5s_m"].items()}
        o["start_error_steady"] = {}
        for v in VARIANTS:
            arr = {q: np.array([se[v][q] for se in st_err if se["t_rel"] >= D.T_TRANSIENT]) for q in ("p", "v", "a")}
            o["start_error_steady"][v] = {q: {c: {"bias": float(arr[q][:, i].mean()), "rms": float(np.sqrt(np.mean(arr[q][:, i] ** 2)))}
                                              for i, c in enumerate(("along", "cross", "z"))} for q in arr}
        o["propagation_cost_ms"] = {v: {"median": 1e3 * float(np.median(c)), "max": 1e3 * float(np.max(c))}
                                    for v, c in cost.items()}
        res[k] = o
        print(k, {v: round(x * 1e3, 1) for v, x in o["steady_rms3d_0p5s_m"].items()},
              {v: round(x, 3) for v, x in o["reduction_vs_S0"].items()}, flush=True)
    red = res["T1"]["reduction_vs_S0"]
    causal = {v: red[v] for v in ("S3a", "N2a", "N2b", "N2c")}
    best = max(causal, key=causal.get)
    if causal[best] < red["S3a"] or best == "S3a":
        choice, why = "S3a", "S3a is the best causal variant (or none beats it)"
    elif causal[best] - red["S3a"] < 0.03:
        choice, why = "S3a", f"{best} beats S3a by < 3 percentage points ({100 * (causal[best] - red['S3a']):.1f})"
    else:
        choice, why = best, f"{best} beats S3a by {100 * (causal[best] - red['S3a']):.1f} percentage points"
    res["n1_choice"] = {"variant": choice, "reason": why, "constants": {"L_a_s": L_a, "L_px4_s": L_px4},
                        "rule": "lowest steady RMS at 0.5 s among N2a/b/c and S3a (T1 runs); S3a if the best beats it by < 3 pp"}
    Path(a.out).write_text(json.dumps(res, indent=1))
    print("N1 choice:", res["n1_choice"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
