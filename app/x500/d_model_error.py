"""D (X500, handoff 2026-12-05-claude-to-claude-x500-go-model-error.md): is the NMPC's loss to B1 mostly model error
or mostly structure? OFFLINE on existing SIL logs (no Gazebo, board or build). Label: SIL analysis, diagnostic.

Model: the PX4CL solver form at x500_est_h0 (px4cl_model.derivative_solver: the solver's equations and constants;
tau_z -> 0; the horizontal clamp never binds, H1), integrated with RK4 at h = 10 ms between the logged setpoints.
Truth: Gazebo ground truth (analyze_s2.gt_states: positions, velocities by differences).
Frame: at each prediction time, along = the reference velocity direction (signed), cross = its horizontal normal
(signed, left of travel), z = up. (path_errors' cross-track is unsigned and includes z; D needs signed biases.)

D1  per tick (every 2nd): from the solver's input state x_pred at t_apply, simulate with the setpoints actually sent to
    PX4 (stream log: p_sp and v_sp, piecewise constant at their stamps; p_sp follows the log, as PX4 got it) for 25
    stages; error = model - truth at 1, 5, 10, 25 stages (and 0: the input-state error itself). Position: along /
    cross / z, mean (bias), RMS, median, p90, and the share of ticks with the bias's sign. Velocity at 1 and 5 stages.
    Splits: transient (t - active_t0 < 5 s) / steady; plan's first stage at the rate-window bound (|u0 - u_curr| >=
    du_max - 1e-3 in x or y) or not; sent |v_sp| beyond v_valid (as analyze_s5b.extrapolation) or not.
D2  per tick: the plan's own predicted tracking error (plan_xyz[i] vs the reference at t_apply + i Ts) against the
    realized one (truth at the same time), stages 1, 5, 10: along (signed), cross (unsigned, as path_errors), 3-D;
    median gap = realized - predicted, transient / steady.
D3  dead time d (0-100 ms, 5 ms steps): the sent setpoints delayed by d; d minimizing the mean squared horizontal
    D1 position error at 5 stages over all ticks (every 4th); then tau_xy refit with d fixed (0.15-0.60 s).
D4  the start: T1 vs B1, R1 seed 1, first 2 s: reference, sent setpoints, the first plan's prediction, truth; peak
    error and time; ramp of the sent speed; first-stage rate-bound share; and model counterfactuals from T1's start
    state: (i) T1's sent setpoints, (ii) the reference's p and v (B0-like), (iii) the reference's p, v plus its
    acceleration as PX4's feed-forward (B1-like, a_cmd += a_ff), each against the reference.
Gap shares: per seed, the T1 - B1 difference in summed squared error split into t < 5 s and t >= 5 s.
READING (fixed in the handoff, section 4) is applied in the reply, from the numbers written here.

    nice -n 19 /usr/bin/python3 -s app/x500/d_model_error.py     -> ~/nmpc_sim/logs/x500_sitl/d_model_error.json, d4_start.png
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_s2 as A2  # noqa: E402
import analyze_s5b as A5  # noqa: E402
import planner_cl as PC  # noqa: E402
import px4cl_model as M  # noqa: E402
import references as REF  # noqa: E402

LOGS = A5.LOGS
NH, NU, TS = 25, 3, 0.05
STAGES = (0, 1, 5, 10, 25)
DU_MAX = np.array([12.5, 12.5, 16.6666667])
H = 0.01
T_TRANSIENT = 5.0


def frame(ref: str, t: float, yaw_mode: str):
    r = REF.ref_at(ref, t, yaw_mode)
    sp = np.linalg.norm(r.v[:2])
    tang = np.r_[r.v[:2] / sp, 0.0] if sp > 1e-9 else np.array([1.0, 0.0, 0.0])
    norm = np.array([-tang[1], tang[0], 0.0])
    return r, tang, norm


def project(e, tang, norm):
    return np.array([e @ tang, e @ norm, e[2]])


def sim(x0, t0, t_sp, p_sp, v_sp, n_steps, P=None, delay=0.0, a_ff=None):
    """RK4 of the solver form from x0 at t0; setpoints piecewise constant at t_sp + delay; p_sp state follows p_sp.
    a_ff (optional, per setpoint) is added to the commanded acceleration (PX4's feed-forward). States at t0 + k H."""
    P = M.SOLVER if P is None else P
    x = np.asarray(x0, float).copy()
    out = [x.copy()]
    ts = np.asarray(t_sp) + delay

    def der(xx, j):
        u = np.nan_to_num(v_sp[j]) / M.U_SCALE
        d = M.derivative_solver(xx, u, P)
        if a_ff is not None:
            d[6:8] += np.nan_to_num(a_ff[j][:2]) / P.tau_xy        # a_cmd_xy += a_ff (first-order lag)
            d[5] += np.nan_to_num(a_ff[j][2])                       # z: algebraic in the solver form
        return d
    for k in range(n_steps):
        t = t0 + k * H
        j = int(np.clip(np.searchsorted(ts, t, side="right") - 1, 0, len(ts) - 1))
        x[9:12] = p_sp[j]
        k1 = der(x, j)
        k2 = der(x + H / 2 * k1, j)
        k3 = der(x + H / 2 * k2, j)
        k4 = der(x + H * k3, j)
        x = x + H / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        out.append(x.copy())
    return np.array(out)


def load(run: Path) -> dict:
    d = A2.load(run)
    info = d["info"]
    tg, Xg = A2.gt_states(d["gt"])
    st = d["stream"]
    raw = np.load(run / "solves.npz")["a"] if (run / "solves.npz").exists() else np.zeros(0)
    S = A5.unpack_solves(raw, NU) if raw.ndim == 2 and len(raw) else None          # B1 runs log no solves
    t0, t1 = A2.active_window(info)
    return {"run": run.name, "info": info, "tg": tg, "Xg": Xg, "st": st, "S": S, "t0": t0, "t1": t1,
            "ref": info["ref"], "yaw": info["yaw_mode"]}


def truth_at(d, t):
    i = np.searchsorted(d["tg"], t)
    i = min(max(i, 1), len(d["tg"]) - 1)
    w = (t - d["tg"][i - 1]) / max(d["tg"][i] - d["tg"][i - 1], 1e-9)
    return (1 - w) * d["Xg"][i - 1] + w * d["Xg"][i]


def setpoints(d, t_a, back=0.2, ahead=NH * TS + 0.1):
    st = d["st"]
    w = (st[:, 0] >= t_a - back) & (st[:, 0] <= t_a + ahead)
    return st[w, 0], st[w, 4:7], st[w, 7:10]


def ticks(d, every=2):
    S = d["S"]
    t_a = S["t_apply"][:, 0]
    ok = (t_a >= d["t0"]) & (t_a + NH * TS <= d["t1"] - 0.05)
    return [j for j in np.nonzero(ok)[0][::every]]


def d1_d2(d, every=2) -> list[dict]:
    S, rows = d["S"], []
    for j in ticks(d, every):
        t_a = float(S["t_apply"][j, 0])
        tsp, psp, vsp = setpoints(d, t_a)
        if tsp.size < 5:
            continue
        xs = sim(S["x_pred"][j], t_a, tsp, psp, vsp, int(round(NH * TS / H)))
        u0, uc = S["useq"][j][0], S["u_curr"][j]
        vs_now = vsp[np.searchsorted(tsp, t_a, side="right") - 1]
        rec = {"t_rel": t_a - d["t0"], "bound": bool(np.any(np.abs(np.abs(u0[:2] - uc[:2]) - DU_MAX[:2]) < 1e-3)),
               "beyond_v_valid": bool(math.hypot(vs_now[0], vs_now[1]) > PC.V_VALID_XY or abs(vs_now[2]) > PC.V_VALID_Z)}
        for i in STAGES:
            t = t_a + i * TS
            tr = truth_at(d, t)
            r, tang, norm = frame(d["ref"], t - d["t0"], d["yaw"])
            xm = xs[int(round(i * TS / H))]
            rec[f"p{i}"] = project(xm[0:3] - tr[0:3], tang, norm).tolist()
            rec[f"v{i}"] = project(xm[3:6] - tr[6:9], tang, norm).tolist()
            if i in (1, 5, 10):
                pe = A2_path(d, t, S["plan_xyz"][j][i])
                re = A2_path(d, t, tr[0:3])
                rec[f"plan_err{i}"], rec[f"real_err{i}"] = pe, re
        # model counterfactual from the same input state: the reference's own p, v (B0-like) and p, v + a_ff (B1-like)
        tt = t_a + np.arange(0, 10 * TS + 1e-9, 0.02)
        refs = [REF.ref_at(d["ref"], t - d["t0"], d["yaw"]) for t in tt]
        rp, rv, ra = (np.array([getattr(r, k) for r in refs]) for k in ("p", "v", "a"))
        for name, aff in (("b0like", None), ("b1like", ra)):
            xs_c = sim(S["x_pred"][j], t_a, tt, rp, rv, int(round(10 * TS / H)), a_ff=aff)
            for i in (1, 5, 10):
                rec[f"{name}_err{i}"] = A2_path(d, t_a + i * TS, xs_c[int(round(i * TS / H)), 0:3])
        rows.append(rec)
    return rows


def A2_path(d, t, p):
    e = REF.path_errors(d["ref"], t - d["t0"], p, d["yaw"])
    return [e["along"], e["cross"], e["e3d"]]


def stats(rows, key, comp, sel=None) -> dict:
    v = np.array([r[key][comp] for r in rows if sel is None or sel(r)])
    if not v.size:
        return {"n": 0}
    m = float(v.mean())
    return {"n": int(v.size), "mean_m": m, "rms_m": float(np.sqrt(np.mean(v ** 2))), "median_m": float(np.median(v)),
            "p90_abs_m": float(np.percentile(np.abs(v), 90)), "same_sign_share": float(np.mean(np.sign(v) == np.sign(m)))}


def summarize_d1(rows) -> dict:
    splits = {"all": None, "transient": lambda r: r["t_rel"] < T_TRANSIENT, "steady": lambda r: r["t_rel"] >= T_TRANSIENT,
              "steady_at_bound": lambda r: r["t_rel"] >= T_TRANSIENT and r["bound"],
              "steady_not_bound": lambda r: r["t_rel"] >= T_TRANSIENT and not r["bound"],
              "beyond_v_valid": lambda r: r["beyond_v_valid"], "within_v_valid": lambda r: not r["beyond_v_valid"]}
    out = {}
    for name, f in splits.items():
        o = {"n": sum(1 for r in rows if f is None or f(r))}
        for i in STAGES:
            o[f"pos_{i}"] = {c: stats(rows, f"p{i}", k, f) for k, c in enumerate(("along", "cross", "z"))}
        for i in (1, 5):
            o[f"vel_{i}"] = {c: stats(rows, f"v{i}", k, f) for k, c in enumerate(("along", "cross", "z"))}
        out[name] = o
    return out


def summarize_d2(rows) -> dict:
    out = {}
    for name, f in (("transient", lambda r: r["t_rel"] < T_TRANSIENT), ("steady", lambda r: r["t_rel"] >= T_TRANSIENT)):
        o = {}
        for i in (1, 5, 10):
            pe = np.array([r[f"plan_err{i}"] for r in rows if f(r)])
            re = np.array([r[f"real_err{i}"] for r in rows if f(r)])
            if not len(pe):
                continue
            b0 = np.array([r[f"b0like_err{i}"] for r in rows if f(r)])
            b1 = np.array([r[f"b1like_err{i}"] for r in rows if f(r)])
            g = re - pe
            o[f"stage_{i}"] = {"predicted_median": {"along": float(np.median(pe[:, 0])), "cross": float(np.median(pe[:, 1])),
                                                    "e3d": float(np.median(pe[:, 2]))},
                               "realized_median": {"along": float(np.median(re[:, 0])), "cross": float(np.median(re[:, 1])),
                                                   "e3d": float(np.median(re[:, 2]))},
                               "gap_median": {"along": float(np.median(g[:, 0])), "cross": float(np.median(g[:, 1])),
                                              "e3d": float(np.median(g[:, 2]))},
                               "model_b0like_median": {"along": float(np.median(b0[:, 0])), "cross": float(np.median(b0[:, 1])),
                                                       "e3d": float(np.median(b0[:, 2]))},
                               "model_b1like_median": {"along": float(np.median(b1[:, 0])), "cross": float(np.median(b1[:, 1])),
                                                       "e3d": float(np.median(b1[:, 2]))},
                               "predicted_rms_e3d": float(np.sqrt(np.mean(pe[:, 2] ** 2))),
                               "realized_rms_e3d": float(np.sqrt(np.mean(re[:, 2] ** 2)))}
        out[name] = o
    return out


def d3(datasets, every=4) -> dict:
    cases = []
    for d in datasets:
        for j in ticks(d, every):
            t_a = float(d["S"]["t_apply"][j, 0])
            tsp, psp, vsp = setpoints(d, t_a)
            if tsp.size >= 5:
                cases.append((d, j, t_a, tsp, psp, vsp, truth_at(d, t_a + 5 * TS)[0:2]))

    def err(delay, P=None):
        e = [sim(d["S"]["x_pred"][j], t_a, tsp, psp, vsp, int(round(5 * TS / H)), P, delay)[-1, 0:2] - tr
             for d, j, t_a, tsp, psp, vsp, tr in cases]
        return float(np.mean(np.sum(np.array(e) ** 2, axis=1)))
    grid = [round(0.005 * k, 3) for k in range(21)]
    ed = {g: err(g) for g in grid}
    dbest = min(ed, key=ed.get)
    taus = [round(0.05 + 0.025 * k, 3) for k in range(23)]
    base = M.SOLVER
    et = {}
    for tau in taus:
        P = M.Params(tau_xy=tau, tau_z=0.0, a_xy_max=base.a_xy_max, a_z_up=base.a_z_up, a_z_dn=base.a_z_dn,
                     Kp_xy=base.Kp_xy, Kv_xy=base.Kv_xy, Kd_xy=base.Kd_xy, Kp_z=base.Kp_z, Kv_z=base.Kv_z, Kd_z=base.Kd_z)
        et[tau] = err(dbest, P)
    tbest = min(et, key=et.get)
    return {"n_ticks": len(cases), "mse_by_delay_m2": ed, "best_delay_s": dbest,
            "rms_at_0_ms_m": math.sqrt(ed[0.0]), "rms_at_best_m": math.sqrt(ed[dbest]),
            "mse_by_tau_at_best_delay_m2": et, "best_tau_xy_s": tbest, "rms_at_best_tau_m": math.sqrt(et[tbest]),
            "identified_tau_xy_s": base.tau_xy, "model_delay_assumed_s": 0.0}


def gap_shares(t1_runs, b1_runs) -> list[dict]:
    out = []
    for (s, a), b in zip(t1_runs, b1_runs):
        res = []
        for d in (a, b):
            w = (d["tg"] >= d["t0"]) & (d["tg"] <= d["t1"])
            ta = d["tg"][w] - d["t0"]
            e = np.array([REF.path_errors(d["ref"], t, d["Xg"][i, 0:3], d["yaw"])["e3d"] for i, t in zip(np.nonzero(w)[0], ta)])
            dt = np.r_[np.diff(ta), 0]
            res.append((np.sum(e[ta < T_TRANSIENT] ** 2 * dt[ta < T_TRANSIENT]), np.sum(e[ta >= T_TRANSIENT] ** 2 * dt[ta >= T_TRANSIENT]),
                        float(ta[-1])))
        (tr_a, ss_a, T), (tr_b, ss_b, _) = res
        gap = (tr_a + ss_a) - (tr_b + ss_b)
        out.append({"seed": s, "ref": a["ref"], "transient_share_of_sq_gap": float((tr_a - tr_b) / gap) if gap else None,
                    "steady_share_of_sq_gap": float((ss_a - ss_b) / gap) if gap else None,
                    "rmse_t1_m": math.sqrt((tr_a + ss_a) / T), "rmse_b1_m": math.sqrt((tr_b + ss_b) / T)})
    return out


def d4(t1: dict, b1: dict, png: Path) -> dict:
    out = {}
    for name, d in (("T1", t1), ("B1", b1)):
        w = (d["tg"] >= d["t0"]) & (d["tg"] <= d["t0"] + 2.0)
        ta = d["tg"][w] - d["t0"]
        e = np.array([REF.path_errors(d["ref"], t, d["Xg"][i, 0:3], d["yaw"]) for i, t in zip(np.nonzero(w)[0], ta)])
        e3 = np.array([x["e3d"] for x in e])
        al = np.array([x["along"] for x in e])
        st = d["st"]
        ws = (st[:, 0] >= d["t0"]) & (st[:, 0] <= d["t0"] + 2.0)
        sp = np.hypot(st[ws, 7], st[ws, 8])
        ref_sp = np.array([np.linalg.norm(REF.ref_at(d["ref"], t - d["t0"], d["yaw"]).v[:2]) for t in st[ws, 0]])
        reach = st[ws, 0][np.nonzero(sp >= 0.95 * ref_sp)[0]]
        out[name] = {"peak_m": float(e3.max()), "peak_t_s": float(ta[np.argmax(e3)]), "along_at_peak_m": float(al[np.argmax(e3)]),
                     "sent_speed_reaches_95pct_ref_at_s": float(reach[0] - d["t0"]) if reach.size else None,
                     "ta": ta, "e3": e3, "al": al, "st_t": st[ws, 0] - d["t0"], "sp": sp, "ref_sp": ref_sp}
    S = t1["S"]
    j0 = int(np.argmin(S["t_apply"][:, 0]))
    out["T1"]["first_t_apply_s"] = float(S["t_apply"][j0, 0] - t1["t0"])
    first = [j for j in range(len(S["k"])) if S["t_apply"][j, 0] - t1["t0"] < 1.0]
    out["T1"]["first_1s_ticks_at_rate_bound_share"] = float(np.mean(
        [np.any(np.abs(np.abs(S["useq"][j][0][:2] - S["u_curr"][j][:2]) - DU_MAX[:2]) < 1e-3) for j in first]))
    # the first plan's own predicted speed ramp (stages until |v_sp| reaches the reference speed)
    v_plan = np.hypot(S["useq"][j0][:, 0], S["useq"][j0][:, 1]) * M.U_SCALE[0]
    out["T1"]["first_plan_stages_to_ref_speed"] = int(np.argmax(v_plan >= 0.95 * out["T1"]["ref_sp"].max())) \
        if np.any(v_plan >= 0.95 * out["T1"]["ref_sp"].max()) else None
    # model counterfactuals from T1's start state over the first 2 s
    t_a = float(S["t_apply"][j0, 0])
    x0 = S["x_pred"][j0]
    tt = t_a + np.arange(0, 2.0 + 1e-9, 0.02)
    refs = [REF.ref_at(t1["ref"], t - t1["t0"], t1["yaw"]) for t in tt]
    rp, rv, ra = (np.array([getattr(r, k) for r in refs]) for k in ("p", "v", "a"))
    tsp, psp, vsp = setpoints(t1, t_a, back=0.05, ahead=2.05)
    cf = {"T1_sent": sim(x0, t_a, tsp, psp, vsp, 200),
          "ref_p_v (B0-like)": sim(x0, t_a, tt, rp, rv, 200),
          "ref_p_v_a_ff (B1-like)": sim(x0, t_a, tt, rp, rv, 200, a_ff=ra)}
    out["model_counterfactual_peak_m"] = {}
    for k, xs in cf.items():
        e = [np.linalg.norm(xs[i, 0:3] - REF.ref_at(t1["ref"], t_a + i * H - t1["t0"], t1["yaw"]).p) for i in range(len(xs))]
        out["model_counterfactual_peak_m"][k] = {"peak_m": float(max(e)), "peak_t_s": float(t_a - t1["t0"] + H * int(np.argmax(e)))}
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
        for name, c in (("T1", "C0"), ("B1", "C1")):
            ax[0].plot(out[name]["ta"], 1e3 * out[name]["e3"], c, label=f"{name} truth 3-D error")
            ax[0].plot(out[name]["ta"], 1e3 * out[name]["al"], c + "--", label=f"{name} along-track")
            ax[1].plot(out[name]["st_t"], out[name]["sp"], c, label=f"{name} sent |v_sp,xy|")
        ax[1].plot(out["T1"]["st_t"], out["T1"]["ref_sp"], "k:", label="reference speed")
        ax[0].set_ylabel("error (mm)")
        ax[1].set_ylabel("m/s")
        ax[1].set_xlabel("time since active start (s)")
        for a in ax:
            a.legend(fontsize=7)
            a.grid(alpha=0.3)
        fig.suptitle("D4 start transient, R1 seed 1 (SIL)")
        fig.tight_layout()
        fig.savefig(png, dpi=120)
    except Exception as exc:                                     # the numbers do not depend on the figure
        out["figure_error"] = repr(exc)
    for name in ("T1", "B1"):
        for k in ("ta", "e3", "al", "st_t", "sp", "ref_sp"):
            out[name].pop(k)
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--every", type=int, default=2)
    ap.add_argument("--out", default=str(LOGS / "d_model_error.json"))
    a = ap.parse_args(argv)
    PC.use_point("x500_est_h0")
    sets = {"T1": "o2_eval_T1_{ref}_seed{s}_*", "H0_W3": "h0_sil_w3_{ref}_seed{s}_*", "B1": "o2_b1_{ref}_seed{s}_*"}
    runs = {k: [(s, ref, A5.A3.latest(v.format(ref=ref, s=s))) for ref in REF.NAMES for s in (1, 2, 3, 4, 5)]
            for k, v in sets.items()}
    data = {k: [(s, ref, load(r)) for s, ref, r in v if r] for k, v in runs.items()}
    res = {"label": "SIL analysis (diagnostic, n = 5 per reference): PX4CL solver form at x500_est_h0 vs Gazebo truth",
           "runs": {k: [d["run"] for _, _, d in v] for k, v in data.items()}}
    for k in ("T1", "H0_W3"):
        rows = [r for _, _, d in data[k] for r in d1_d2(d, a.every)]
        res[f"D1_{k}"] = summarize_d1(rows)
        res[f"D2_{k}"] = summarize_d2(rows)
        print(k, "D1/D2 done,", len(rows), "ticks", flush=True)
    res["D3_T1"] = d3([d for _, _, d in data["T1"]])
    print("D3 done", flush=True)
    t1 = {(s, ref): d for s, ref, d in data["T1"]}
    b1 = {(s, ref): d for s, ref, d in data["B1"]}
    keys = [k for k in t1 if k in b1]
    res["gap_shares_T1_vs_B1"] = gap_shares([(k[0], t1[k]) for k in keys], [b1[k] for k in keys])
    res["D4"] = d4(t1[(1, "R1")], b1[(1, "R1")], LOGS / "d4_start.png")
    Path(a.out).write_text(json.dumps(res, indent=1, default=float))
    print("wrote", a.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
