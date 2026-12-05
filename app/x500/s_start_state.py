"""S (X500, handoff 2026-12-05-claude-to-claude-x500-go-s-and-c.md section 2): is D1's steady-state prediction spread the
model's dynamics or the solver's starting state? OFFLINE on existing SIL logs. Label: diagnostic, SIL logs.

D1 (d_model_error.py) unchanged in every other respect (T1 evaluation runs and H0 W3 runs, the same model, frame, stages,
setpoints actually sent, p_sp logged), with the starting state replaced:
  S0   logged x_pred (D1 itself; recomputed as a check)
  S1   p, v = Gazebo truth at t_apply; a_xy = truth-based (below)
  S2   p, v logged; a_xy = truth-based
  S3a  p, v logged; a_xy = PX4's own estimate (vehicle_local_position ax/ay, NED -> ENU; extracted from each run's
       .ulg with the PX4 image's ulog2csv into ~/nmpc_sim/logs/x500_sitl/s_vlp/) at t_meas, held to t_apply
  S3b  p, v logged; a_xy = the previous plan's predicted a at t_apply (rollout of the previous solve, causal)
  S3c1 p, v logged; a_xy = backward difference of the EKF velocity over 40 ms (instead of 80 ms), at t_meas
  S3c2 p, v logged; a_xy = the node's 80 ms backward difference, causally first-order filtered (tau_f = 40 ms) on the
       odometry stream, at t_meas
Truth-based a: the truth velocity (analyze_s2.gt_states: differences of Gazebo positions) differentiated with a centred
difference over +-40 ms (ident_px4cl.smooth_diff), then a centred 5-sample moving average; at t_apply.
Also: the starting-state errors (x_pred vs truth: p, v, a; bias and RMS, steady/transient, in the along/cross frame)
and the lag of the logged a against the truth-based a (cross-correlation over the ticks, shifts -100..+200 ms).
READING (fixed in the handoff): steady-state 3-D RMS at 0.5 s, S0 vs S1: S1 >= 40 % lower -> starting state is the main
source (then S2 >= 2/3 of S1's reduction -> the acceleration estimate; a causal variant >= 1/2 of S2's -> candidate node
fix, proposed not run); S1 < 20 % lower -> the model's dynamics ((d) is the route); in between -> mixed.

    nice -n 19 /usr/bin/python3 -s app/x500/s_start_state.py        -> ~/nmpc_sim/logs/x500_sitl/s_start_state.json
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_s5b as A5  # noqa: E402
import d_model_error as D  # noqa: E402
import ident_px4cl as ID  # noqa: E402
import planner_cl as PC  # noqa: E402
import references as REF  # noqa: E402
import state_bridge as B  # noqa: E402

LOGS = A5.LOGS
VLP = LOGS / "s_vlp"
NH, TS, H = 25, 0.05, D.H
VARIANTS = ("S0", "S1", "S2", "S3a", "S3b", "S3c1", "S3c2")


def truth_acc(d):
    a = ID.smooth_diff(d["tg"], d["Xg"][:, 6:9], half_window=0.04)
    k = np.ones(5) / 5
    return np.column_stack([np.convolve(a[:, i], k, mode="same") for i in range(3)])


def interp(t, ts, vals):
    return np.array([np.interp(t, ts, vals[:, i]) for i in range(vals.shape[1])])


def px4_acc(run: str):
    f = sorted((VLP / run).glob("*_vehicle_local_position_0.csv"))
    if not f:
        return None
    rows = list(csv.DictReader(open(f[0])))
    t = np.array([float(r["timestamp_sample"]) for r in rows]) * 1e-6
    a_ned = np.array([[float(r["ax"]), float(r["ay"]), float(r["az"])] for r in rows])
    return t, a_ned @ B.T.T


def odom_series(run_dir: Path):
    od = np.load(run_dir / "odom.npz")["a"]
    ok = od[:, 4] > 0.5
    t, v = od[ok, 3], od[ok, 11:14]                  # t_px4_sample; x(12) starts at column 5: v = x[6:9]
    keep = np.r_[True, np.diff(t) > 1e-9]
    return t[keep], v[keep]


def backward_acc(t, v, t_meas, window):
    i = int(np.searchsorted(t, t_meas, side="right") - 1)
    j = int(np.searchsorted(t, t_meas - window))
    if i <= j:
        return np.zeros(3)
    return (v[i] - v[j]) / (t[i] - t[j])


def filtered_acc_series(t, v, window=0.08, tau=0.04):
    a80 = np.array([backward_acc(t, v, tt, window) for tt in t])
    out = np.zeros_like(a80)
    for k in range(1, len(t)):
        al = 1 - np.exp(-(t[k] - t[k - 1]) / tau)
        out[k] = out[k - 1] + al * (a80[k] - out[k - 1])
    return out


def run_variants(d, run_dir: Path, every=2):
    S = d["S"]
    tk = np.load(run_dir / "ticks.npz")["a"]
    t_meas_of = {int(r[0]): float(r[2]) for r in tk}
    at = truth_acc(d)
    pa = px4_acc(d["run"])
    to, vo = odom_series(run_dir)
    af = filtered_acc_series(to, vo)
    rows, starts = [], []
    k_index = {int(S["k"][j, 0]): j for j in range(len(S["k"]))}
    for j in D.ticks(d, every):
        t_a = float(S["t_apply"][j, 0])
        k = int(S["k"][j, 0])
        if k not in t_meas_of:
            continue
        t_m = t_meas_of[k]
        tsp, psp, vsp = D.setpoints(d, t_a)
        if tsp.size < 5:
            continue
        x_log = S["x_pred"][j].copy()
        tr = D.truth_at(d, t_a)
        a_tr = interp(t_a, d["tg"], at)
        x0 = {"S0": x_log}
        x0["S1"] = np.r_[tr[0:3], tr[6:9], a_tr[0], a_tr[1], 0.0, x_log[9:12]]
        x0["S2"] = np.r_[x_log[0:6], a_tr[0], a_tr[1], 0.0, x_log[9:12]]
        if pa is not None:
            a_p = interp(t_m, pa[0], pa[1])
            x0["S3a"] = np.r_[x_log[0:6], a_p[0], a_p[1], 0.0, x_log[9:12]]
        jp = k_index.get(k - 1)
        if jp is not None:
            prev = PC.rollout(S["x_pred"][jp], S["useq"][jp])
            s = (t_a - float(S["t_apply"][jp, 0])) / TS
            i0 = int(np.clip(np.floor(s), 0, NH - 1))
            w = s - i0
            a_prev = (1 - w) * prev[i0, 6:8] + w * prev[i0 + 1, 6:8]
            x0["S3b"] = np.r_[x_log[0:6], a_prev, 0.0, x_log[9:12]]
        a40 = backward_acc(to, vo, t_m, 0.04)
        x0["S3c1"] = np.r_[x_log[0:6], a40[0], a40[1], 0.0, x_log[9:12]]
        a_f = interp(t_m, to, af)
        x0["S3c2"] = np.r_[x_log[0:6], a_f[0], a_f[1], 0.0, x_log[9:12]]
        rec = {"t_rel": t_a - d["t0"], "t_a": t_a}
        for name, x in x0.items():
            xs = D.sim(x, t_a, tsp, psp, vsp, int(round(NH * TS / H)))
            for i in (5, 10, 25):
                t = t_a + i * TS
                tt = D.truth_at(d, t)
                r, tang, norm = D.frame(d["ref"], t - d["t0"], d["yaw"])
                rec[f"{name}_p{i}"] = D.project(xs[int(round(i * TS / H)), 0:3] - tt[0:3], tang, norm).tolist()
        r, tang, norm = D.frame(d["ref"], t_a - d["t0"], d["yaw"])
        starts.append({"t_rel": t_a - d["t0"], "t_a": t_a,
                       "p": D.project(x_log[0:3] - tr[0:3], tang, norm).tolist(),
                       "v": D.project(x_log[3:6] - tr[6:9], tang, norm).tolist(),
                       "a": D.project(np.r_[x_log[6:8], 0.0] - np.r_[a_tr[0:2], 0.0], tang, norm).tolist(),
                       "a_log": x_log[6:8].tolist(), "a_truth": a_tr[0:2].tolist()})
        rows.append(rec)
    return rows, starts, (d["tg"], at)


def rms3(rows, key, sel):
    v = np.array([r[key] for r in rows if key in r and sel(r)])
    return {"n": int(len(v)), "rms3d_m": float(np.sqrt(np.mean(np.sum(v ** 2, axis=1)))) if len(v) else None,
            "rms_along_m": float(np.sqrt(np.mean(v[:, 0] ** 2))) if len(v) else None,
            "rms_cross_m": float(np.sqrt(np.mean(v[:, 1] ** 2))) if len(v) else None,
            "bias_along_m": float(np.mean(v[:, 0])) if len(v) else None}


def lag(datasets_starts, truth_series):
    best = {}
    shifts = np.arange(-0.10, 0.2001, 0.005)
    for comp in (0, 1):
        cs = []
        for sh in shifts:
            xs, ys = [], []
            for starts, (tg, at) in zip(datasets_starts, truth_series):
                for s in starts:
                    if s["t_rel"] < D.T_TRANSIENT:
                        continue
                    xs.append(s["a_log"][comp])
                    ys.append(np.interp(s["t_a"] - sh, tg, at[:, comp]))
            cs.append(float(np.corrcoef(xs, ys)[0, 1]))
        i = int(np.argmax(cs))
        best["xy"[comp]] = {"best_shift_s": float(shifts[i]), "corr_at_best": cs[i], "corr_at_0": cs[int(np.argmin(np.abs(shifts)))]}
    return best


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--every", type=int, default=2)
    ap.add_argument("--out", default=str(LOGS / "s_start_state.json"))
    a = ap.parse_args(argv)
    PC.use_point("x500_est_h0")
    res = {"label": "S: starting-state check (diagnostic, SIL logs); D1 with replaced starting states",
           "truth_acc_filter": "centred difference of the truth velocity over +-40 ms, then a centred 5-sample moving average",
           "s3c2_filter": "80 ms backward difference on the odometry stream, causal first-order low-pass tau_f = 40 ms"}
    for setname, pat in (("T1", "o2_eval_T1_{ref}_seed{s}_*"), ("H0_W3", "h0_sil_w3_{ref}_seed{s}_*")):
        rows, starts_all, truth_all = [], [], []
        missing_px4 = []
        for ref in REF.NAMES:
            for s in (1, 2, 3, 4, 5):
                rd = A5.A3.latest(pat.format(ref=ref, s=s))
                d = D.load(rd)
                if px4_acc(d["run"]) is None:
                    missing_px4.append(d["run"])
                r, st, ts = run_variants(d, rd, a.every)
                rows += r
                starts_all.append(st)
                truth_all.append(ts)
        steady = lambda r: r["t_rel"] >= D.T_TRANSIENT                        # noqa: E731
        trans = lambda r: r["t_rel"] < D.T_TRANSIENT                          # noqa: E731
        out = {"n_ticks": len(rows), "px4_acc_missing_runs": missing_px4, "variants": {}}
        for v in VARIANTS:
            out["variants"][v] = {f"stage{i}": {"steady": rms3(rows, f"{v}_p{i}", steady),
                                                "transient": rms3(rows, f"{v}_p{i}", trans)} for i in (5, 10, 25)}
        s0 = out["variants"]["S0"]["stage10"]["steady"]["rms3d_m"]
        out["steady_rms3d_0p5s_m"] = {v: out["variants"][v]["stage10"]["steady"]["rms3d_m"] for v in VARIANTS}
        out["reduction_vs_S0"] = {v: (1 - x / s0) if x is not None else None for v, x in out["steady_rms3d_0p5s_m"].items()}
        flat = [s for st in starts_all for s in st]
        out["start_errors"] = {}
        for nm, sel in (("steady", steady), ("transient", trans)):
            o = {}
            for q in ("p", "v", "a"):
                arr = np.array([s[q] for s in flat if sel(s)])
                o[q] = {c: {"bias": float(arr[:, i].mean()), "rms": float(np.sqrt(np.mean(arr[:, i] ** 2)))}
                        for i, c in enumerate(("along", "cross", "z"))}
            out["start_errors"][nm] = o
        out["logged_a_lag"] = lag(starts_all, truth_all)
        res[setname] = out
        print(setname, json.dumps(out["steady_rms3d_0p5s_m"]), flush=True)
    t1 = res["T1"]["reduction_vs_S0"]
    r1, r2 = t1["S1"], t1["S2"]
    causal = {v: t1.get(v) for v in ("S3a", "S3b", "S3c1", "S3c2")}
    if r1 >= 0.40:
        reading = "starting state is the main source"
        reading += "; the acceleration estimate is the main part" if r2 >= (2 / 3) * r1 else "; not mainly the acceleration"
        cands = [v for v, x in causal.items() if x is not None and r2 > 0 and x >= 0.5 * r2]
        reading += f"; causal candidates: {cands}" if cands else "; no causal variant reaches half of S2's reduction"
    elif r1 < 0.20:
        reading = "the model's dynamics ((d) is the route)"
    else:
        reading = "mixed"
    res["reading_T1"] = reading
    Path(a.out).write_text(json.dumps(res, indent=1))
    print(reading)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
