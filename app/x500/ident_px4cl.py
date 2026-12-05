"""S5a: identification and validation of the PX4 closed-loop model (px4cl_model.py). OFFLINE (never during a Gazebo
run). SITL; mockup sniff-drone constants and PX4 tuning.

Data, kept apart (STOP S3 review, S5a item 3):
  identification  the S5a excitation runs (s5a_excite_*, seeds 201-203) and the S1 step logs (s1_final_*)
  validation      the S2 B0 logs, R1 and R2, seeds 1-5 (never used for fitting)
Windows: every 10th 50 ms tick (0.5 s apart), horizon 1.25 s. Initial state: PX4's estimate (p, v; a from a smoothed
difference of v); p_sp = the logged position setpoint. Inputs: the logged velocity setpoints.
Fit: tau_xy, tau_z, a_xy_max minimise the mean squared 3-D position error at the horizon end over the identification
windows (bounded Nelder-Mead from a grid start).
VALIDATION RULE (fixed in the STOP S3 review, before any S5a data): run the model with the logged setpoints from the
logged state at every 10th tick over the 1.25 s horizon; the 3-D position error at the horizon end must have median
<= 5 cm AND 90th percentile <= 10 cm, on R1 AND on R2. If it fails: report and stop, do not loosen it.

    /usr/bin/python3 app/x500/ident_px4cl.py [--fit-only]

H0 (2026-12-04, x500_est; the same rule, pre-registered in .copilot/chats/2026-12-04-claude-x500-hil-h0-plan.md):
    /usr/bin/python3 app/x500/ident_px4cl.py --h0
  = --gains px4_stock --ident-glob 'h0_excite_hi_seed20[123]_*' --s1-glob 'e1b_est_full_*'
    --val-fmt 'e2_est_b0_{ref}_seed{s}_2*' --speed-holdout 'h0_excite_hi_seed204_*' --write-point x500_est_h0
Speed check (H0): the held-out excitation run's windows are binned by the largest commanded |v_xy| in the window
(SPEED_BINS); the validated speed is the upper edge of the last bin of an unbroken run of passing bins from the
lowest (each bin needs >= MIN_BIN windows and the same median/p90 rule), capped at the excitation's 1.2 m/s. The
written point bounds |v_sp_xy| by construction: per-axis box = v_valid_xy / sqrt(2). STOP if the box < 0.70 m/s
(it could not follow the 0.63 m/s references with any margin) or the E2 B0 validation fails.
"""

from __future__ import annotations

import argparse
import glob
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import px4cl_model as M  # noqa: E402
import state_bridge as B  # noqa: E402

LOGS = Path.home() / "nmpc_sim/logs/x500_sitl"
HORIZON = 1.25
WINDOW_EVERY = 0.5
RULE = {"median_m": 0.05, "p90_m": 0.10}
GAIN_SETS = {"mockup_s1": None,                                   # px4cl_model.GAINS (airframe 4099/4098 S1)
             "px4_stock": {"Kp_xy": 0.95, "Kv_xy": 1.8, "Kd_xy": 0.2, "Kp_z": 1.0, "Kv_z": 4.0, "Kd_z": 0.0}}
GAIN_SOURCES = {"px4_stock": "PX4 v1.17.0 defaults (multicopter_position_control_gain_params.c): MPC_XY_P 0.95, "
                "MPC_XY_VEL_P_ACC 1.8, MPC_XY_VEL_I_ACC 0.4 (not modelled), MPC_XY_VEL_D_ACC 0.2, MPC_Z_P 1.0, "
                "MPC_Z_VEL_P_ACC 4.0, MPC_Z_VEL_I_ACC 2.0 (not modelled), MPC_Z_VEL_D_ACC 0; x500_est's airframe "
                "4096/4097 sets none of them (params_effective.txt: MPC_XY_P 0.95, MPC_XY_VEL_P_ACC 1.8)"}
SPEED_BINS = (0.0, 0.4, 0.7, 0.9, 1.1, 1.3)
MIN_BIN = 15
V_EXC_MAX = 1.2
BOX_MIN = 0.70


def smooth_diff(t, v, half_window=0.04):
    """Central difference of v over +-half_window (robust acceleration from the 100 Hz estimate)."""
    a = np.zeros_like(v)
    n = max(1, int(round(half_window / np.median(np.diff(t)))))     # symmetric in samples (float search can skew it)
    for i in range(len(t)):
        j0, j1 = max(0, i - n), min(len(t) - 1, i + n)
        if t[j1] > t[j0]:
            a[i] = (v[j1] - v[j0]) / (t[j1] - t[j0])
    return a


def load_arena(run: Path, phase_active_only=True) -> dict:
    """S2/S5a arena run: odom (bridge states, ENU) and stream (p_sp, v_sp, ENU), sim-time seconds."""
    info = json.loads((run / "arena.json").read_text())
    od = np.load(run / "odom.npz")["a"]
    st = np.load(run / "stream.npz")["a"]
    ok = od[:, 4] > 0.5
    t = od[ok, 3]                       # PX4 sample time (= sim time)
    X = od[ok, 5:17]
    keep = np.r_[True, np.diff(t) > 1e-9]
    t, X = t[keep], X[keep]
    t0 = info["active_t0"]
    stops = [e["t_sim"] for e in info["events"] if e["event"].startswith("supervisor") or e["event"] == "phase land"]
    t1 = min([t0 + info["active_s"], *stops]) if phase_active_only else stops[0] if stops else t[-1]
    w = (st[:, 0] >= t0 - 1.0) & (st[:, 0] <= t1)
    return {"name": run.name, "t": t, "p": X[:, 0:3], "v": X[:, 6:9], "a": smooth_diff(t, X[:, 6:9]),
            "t_sp": st[w, 0], "p_sp": st[w, 4:7], "v_sp": st[w, 7:10], "t0": t0, "t1": t1, "p_sp_given": False}


def load_s1(run: Path) -> dict:
    """S1 flight-test run (test world): px4_odometry (NED) and setpoints (NED), PX4 time in us -> ENU, s."""
    od = np.load(run / "px4_odometry.npz")["a"]
    sp = np.load(run / "setpoints.npz")["a"]
    t = od[:, 0] * 1e-6
    keep = np.r_[True, np.diff(t) > 1e-9]
    od, t = od[keep], t[keep]
    p = od[:, 1:4] @ B.T.T
    v = od[:, 4:7] @ B.T.T
    pos = sp[sp[:, 1] == 0]                       # position-mode setpoints only (steps, circle, holds)
    other = sp[sp[:, 1] != 0, 0] * 1e-6           # body-rate / velocity-only phases: no window may overlap them
    tsp = pos[:, 0] * 1e-6
    psp = pos[:, 2:5] @ B.T.T
    vsp = np.nan_to_num(pos[:, 5:8]) @ B.T.T
    return {"name": run.name, "t": t, "p": p, "v": v, "a": smooth_diff(t, v), "t_sp": tsp, "p_sp": psp, "v_sp": vsp,
            "t0": tsp[0], "t1": tsp[-1], "p_sp_given": True, "excluded_t": other}


def windows(d: dict) -> list[float]:
    """Window starts every 0.5 s; a window is dropped if it overlaps an excluded phase (S1: body-rate and
    velocity-only setpoints, which the position-setpoint model does not describe) or a setpoint gap > 0.1 s."""
    ts = np.arange(d["t0"] + 0.5, d["t1"] - HORIZON, WINDOW_EVERY)
    exc = d.get("excluded_t", np.zeros(0))
    out = []
    for w in ts:
        if exc.size and np.any((exc >= w - 0.5) & (exc <= w + HORIZON)):
            continue
        sel = d["t_sp"][(d["t_sp"] >= w - 0.05) & (d["t_sp"] <= w + HORIZON)]
        if sel.size < 2 or np.max(np.diff(sel)) > 0.1 or sel[0] > w + 0.05:
            continue
        out.append(float(w))
    return out


def horizon_error(d: dict, t_start: float, P: M.Params) -> float:
    i = np.searchsorted(d["t"], t_start)
    j = max(0, np.searchsorted(d["t_sp"], t_start, side="right") - 1)
    x0 = np.concatenate([d["p"][i], d["v"][i], d["a"][i], d["p_sp"][j]])
    sel = (d["t_sp"] >= d["t_sp"][j]) & (d["t_sp"] <= t_start + HORIZON + 0.05)
    tsp = d["t_sp"][sel].copy()
    tsp[0] = d["t"][i]
    ts, xs = M.simulate(x0, tsp, d["v_sp"][sel], HORIZON, P, h=0.01,
                        p_sp=d["p_sp"][sel] if d["p_sp_given"] else None)
    k = np.searchsorted(d["t"], d["t"][i] + HORIZON)
    if k >= len(d["t"]):
        return float("nan")
    return float(np.linalg.norm(xs[-1, 0:3] - d["p"][k]))


def evaluate(datasets: list[dict], P: M.Params) -> np.ndarray:
    return np.array([e for d in datasets for w in windows(d) for e in [horizon_error(d, w, P)] if np.isfinite(e)])


def fit(ident: list[dict], P0: M.Params) -> tuple[M.Params, dict]:
    from scipy.optimize import minimize
    grid = [(txy, tz) for txy in (0.1, 0.2, 0.3, 0.5, 0.8) for tz in (0.05, 0.1, 0.2)]
    best = None
    for txy, tz in grid:
        P = M.Params(**{**P0.as_dict(), "tau_xy": txy, "tau_z": tz})
        c = float(np.mean(evaluate(ident, P) ** 2))
        if best is None or c < best[0]:
            best = (c, txy, tz)

    def cost(z):
        txy, tz, amax = z
        if not (0.02 <= txy <= 3 and 0.02 <= tz <= 2 and 0.5 <= amax <= 20):
            return 1e3
        P = M.Params(**{**P0.as_dict(), "tau_xy": txy, "tau_z": tz, "a_xy_max": amax})
        return float(np.mean(evaluate(ident, P) ** 2))

    r = minimize(cost, [best[1], best[2], P0.a_xy_max], method="Nelder-Mead",
                 options={"xatol": 1e-3, "fatol": 1e-7, "maxiter": 120})
    txy, tz, amax = r.x
    P = M.Params(**{**P0.as_dict(), "tau_xy": float(txy), "tau_z": float(tz), "a_xy_max": float(amax)})
    return P, {"grid_best": best, "nm_success": bool(r.success), "nm_iter": int(r.nit), "cost": float(r.fun)}


def window_speed(d: dict, t_start: float) -> float:
    """The largest commanded horizontal speed |v_sp_xy| over [t_start, t_start + HORIZON]."""
    sel = (d["t_sp"] >= t_start - 0.05) & (d["t_sp"] <= t_start + HORIZON)
    v = d["v_sp"][sel]
    return float(np.hypot(v[:, 0], v[:, 1]).max()) if len(v) else float("nan")


def speed_check(datasets: list[dict], P: M.Params) -> dict:
    rows = [(window_speed(d, w), horizon_error(d, w, P)) for d in datasets for w in windows(d)]
    rows = [(v, e) for v, e in rows if np.isfinite(v) and np.isfinite(e)]
    bins, v_valid = [], 0.0
    unbroken = True
    for lo, hi in zip(SPEED_BINS[:-1], SPEED_BINS[1:]):
        e = np.array([x for v, x in rows if lo < v <= hi] if lo > 0 else [x for v, x in rows if v <= hi])
        b = {"bin_m_s": [lo, hi], "n": int(len(e))}
        if len(e):
            b.update(median_m=float(np.median(e)), p90_m=float(np.percentile(e, 90)))
        b["pass"] = bool(len(e) >= MIN_BIN and b["median_m"] <= RULE["median_m"] and b["p90_m"] <= RULE["p90_m"])
        if unbroken and b["pass"]:
            v_valid = min(hi, V_EXC_MAX)
        else:
            unbroken = False
        bins.append(b)
    return {"bins": bins, "v_valid_xy": v_valid, "min_bin": MIN_BIN, "rule": RULE}


def summarize(e: np.ndarray) -> dict:
    return {"n": int(len(e)), "median_m": float(np.median(e)), "p90_m": float(np.percentile(e, 90)),
            "max_m": float(e.max()), "pass": bool(np.median(e) <= RULE["median_m"] and np.percentile(e, 90) <= RULE["p90_m"])}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fit-only", action="store_true")
    ap.add_argument("--out", default=None)
    ap.add_argument("--h0", action="store_true", help="the H0 (x500_est) data sets, gains and point (see above)")
    ap.add_argument("--gains", default="mockup_s1", choices=sorted(GAIN_SETS))
    ap.add_argument("--ident-glob", default="s5a_excite_*")
    ap.add_argument("--s1-glob", default="s1_final_*")
    ap.add_argument("--val-fmt", default="s2_b0_{ref}_seed{s}_2*")
    ap.add_argument("--speed-holdout", default=None, help="glob of held-out excitation runs for the speed check")
    ap.add_argument("--write-point", default=None, help="write params/px4cl_points/NAME.json if every check passes")
    a = ap.parse_args(argv)
    if a.h0:
        a.gains, a.ident_glob, a.s1_glob = "px4_stock", "h0_excite_hi_seed20[123]_*", "e1b_est_full_*"
        a.val_fmt, a.speed_holdout, a.write_point = "e2_est_b0_{ref}_seed{s}_2*", "h0_excite_hi_seed204_*", "x500_est_h0"
    out = Path(a.out or (LOGS / ("h0_ident.json" if a.h0 else "s5a_ident.json")))

    def complete(r):     # only completed excitation runs with no supervisor failure (first attempts: stale trips)
        f = Path(r) / "arena.json"
        if not f.exists():
            return False
        i = json.loads(f.read_text())
        return (i.get("result") or {}).get("outcome") == "complete" and not i["supervisor"]["failed"]
    ident_runs = [r for r in sorted(glob.glob(str(LOGS / a.ident_glob))) if complete(r)]
    s1 = sorted(glob.glob(str(LOGS / a.s1_glob)))
    if a.h0 and (len(ident_runs) < 3 or not s1):
        raise SystemExit(f"H0: need the three completed excitation runs and the E1 log ({len(ident_runs)}, {len(s1)})")
    ident = [load_arena(Path(r)) for r in ident_runs if (Path(r) / "arena.json").exists()] + [load_s1(Path(r)) for r in s1]
    g = GAIN_SETS[a.gains]
    P0 = M.Params(**g) if g else M.Params()
    P, info = fit(ident, P0)
    label = ("SITL, x500_est (mass 2.1 kg, MDPI inertia scaled, PX4 gz x500 propulsion), PX4 stock position gains; "
             "H0 closed-loop model" if a.h0 else "SITL, mockup sniff-drone constants and PX4 tuning; S5a closed-loop model")
    res = {"label": label, "params": P.as_dict(), "gains": a.gains,
           "gains_sources": GAIN_SOURCES.get(a.gains, M.GAINS), "fit": info, "ident_runs": [d["name"] for d in ident],
           "ident_error": summarize(evaluate(ident, P)), "rule": RULE}
    if not a.fit_only:
        res["validation"] = {}
        for ref in ("R1", "R2"):
            runs = [Path(sorted(glob.glob(str(LOGS / a.val_fmt.format(ref=ref, s=s))))[-1]) for s in range(1, 6)]
            e = evaluate([load_arena(r) for r in runs], P)
            res["validation"][ref] = {**summarize(e), "runs": [r.name for r in runs]}
        res["pass"] = all(v["pass"] for v in res["validation"].values())
        if a.speed_holdout:
            ho = [r for r in sorted(glob.glob(str(LOGS / a.speed_holdout))) if complete(r)]
            if not ho:
                raise SystemExit("speed check: no completed held-out excitation run")
            res["speed_check"] = {**speed_check([load_arena(Path(r)) for r in ho], P), "runs": [Path(r).name for r in ho]}
            box = res["speed_check"]["v_valid_xy"] / np.sqrt(2.0)
            res["speed_check"]["v_xy_box"] = float(box)
            res["speed_check"]["box_ok"] = bool(box >= BOX_MIN)
            res["pass"] = bool(res["pass"] and box >= BOX_MIN)
        if a.write_point and res["pass"]:
            sc = res.get("speed_check", {})
            pt = {"name": a.write_point, "label": label, "gains": {k: getattr(P, k) for k in
                                                                ("Kp_xy", "Kv_xy", "Kd_xy", "Kp_z", "Kv_z", "Kd_z")},
                  "gains_source": GAIN_SOURCES.get(a.gains, "px4cl_model.GAINS"), "tau_xy": round(P.tau_xy, 4),
                  "tau_source": f"identified ({out.name}); tau_z {P.tau_z:.3f} s and a_xy_max {P.a_xy_max:.2f} "
                                "m/s^2 identified but the solver form uses tau_z -> 0 and the physical 9.81",
                  "v_xy_box": round(float(sc.get("v_xy_box", 0.8)), 4), "v_z_box": 0.3, "a_xy_max": 9.81,
                  "a_z_up": 4.0, "a_z_dn": 3.0, "v_valid_xy": float(sc.get("v_valid_xy", 0.63)), "v_valid_z": 0.2}
            (M.POINTS_DIR / f"{a.write_point}.json").write_text(json.dumps(pt, indent=1) + "\n")
            res["point_written"] = a.write_point
    out.write_text(json.dumps(res, indent=1, default=float))
    print(json.dumps({k: v for k, v in res.items() if k not in ("gains_sources",)}, indent=1, default=float))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
