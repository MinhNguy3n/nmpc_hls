"""Offline analysis of S3 (run AFTER Gazebo has stopped; never alongside a run).
Label: SITL, mockup constants and tuning, float solver surrogate (board timing charged).
"NMPC-generated trajectory setpoints, tracked by PX4" vs B0 "the analytic reference, tracked by PX4".

    /usr/bin/python3 app/x500/analyze_s3.py sweep   [--logs DIR]     lead-sweep table and the selection
    /usr/bin/python3 app/x500/analyze_s3.py eval    [--logs DIR]     paired evaluation vs B0 and the decision

Per run (truth-scored, as B0): 3-D RMSE, along/cross-track, max error, min fence margin, max tilt, Offboard losses,
supervisor failures (geofence, tilt > 10 deg, stale, deadline). NMPC diagnostics: missed deadlines and overruns,
solves with a rotor thrust outside [0, f_max] and the mean stage fraction, predicted states over 10 deg (count; the
plan time they cover; ticks affected), plan error (predicted positions vs the reference over the horizon), estimator
error, PX4 tracking error, and the model error (B.3): from sampled solves, the chosen sequence rolled out over all 25
stages with the solver's model and with the exact rigid body (same per-rotor thrusts), divergence at the horizon end.

Lead selection rule (fixed in the STOP S2 review, before the sweep): the lowest median 3-D RMSE over the three tuning
runs, among leads with no safety or validity failure in any of them; ties within 1 cm -> the shorter lead; if no
lead passes: stop, no evaluation.
Decision rule (amendments F, delta fixed at STOP S2: 1 cm for R1 and R2): per reference, "no worse" if the median
paired difference (S3 - B0) in 3-D RMSE <= delta and no S3 trial has a safety or validity failure; "better" if the
median < -delta with all five pairs negative and no failures; otherwise "worse or inconclusive". n = 5: exploratory.
"""

from __future__ import annotations

import argparse
import glob
import json
import math
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_s2 as A2  # noqa: E402
import planner as PL  # noqa: E402
import references as REF  # noqa: E402
import rigid_body as RB  # noqa: E402

LOGS = Path.home() / "nmpc_sim/logs/x500_sitl"
LABEL = "SITL, mockup constants and tuning, float solver surrogate (board timing charged)"
DELTA = {"R1": 0.01, "R2": 0.01}
LEADS = (1, 2, 4, 8, 12, 16, 20)
TUNE_SEEDS = (101, 102, 103)
EVAL_SEEDS = (1, 2, 3, 4, 5)
NX, NU, NH = 12, 4, 25


def unpack_solves(s: np.ndarray) -> dict:
    i = 0
    out = {}
    for name, n in (("k", 1), ("t_apply", 1), ("x_pred", NX), ("u_curr", NU), ("warm", NH * NU), ("useq", NH * NU),
                    ("xref", NH * NX), ("plan_xyz", (NH + 1) * 3), ("J", 1)):
        out[name] = s[:, i:i + n]
        i += n
    out["warm"] = out["warm"].reshape(-1, NH, NU)
    out["useq"] = out["useq"].reshape(-1, NH, NU)
    out["xref"] = out["xref"].reshape(-1, NH, NX)
    out["plan_xyz"] = out["plan_xyz"].reshape(-1, NH + 1, 3)
    return out


def horizon_model_error(x0, useq, h=0.005) -> tuple[float, float]:
    """Divergence (m, deg) at the end of the horizon: solver model vs exact rigid body, same per-rotor thrusts."""
    w = PL.rotor_thrusts(useq)
    xa, xb = np.asarray(x0, float).copy(), np.asarray(x0, float).copy()
    n = int(round(PL.TS / h))
    for i in range(NH):
        for _ in range(n):
            xa = RB.rk4(RB.solver_derivative_w, xa, w[i], h)
            xb = RB.rk4(RB.rigid_derivative_w, xb, w[i], h)
    return float(np.linalg.norm(xa[0:3] - xb[0:3])), float(math.degrees(np.abs(xa[3:6] - xb[3:6]).max()))


def analyze_run(run: Path, model_samples: int = 20) -> dict:
    d = A2.load(run)
    info = d["info"]
    res = {"run": str(run), "mode": info["mode"], "ref": info["ref"], "seed": info["seed"], "lead_s": info["lead"],
           **A2.analyze_b0(d)}
    if info["mode"] != "nmpc":
        return res
    tk = d["ticks"]
    sv = np.load(run / "solves.npz")["a"] if (run / "solves.npz").exists() else np.zeros((0, 1))
    res["nmpc"] = info["nmpc"]
    res["missed_deadlines"] = info["nmpc"]["missed_deadlines"]
    if tk.size > 1:
        res["ready_by_t_apply"] = f"{int(tk[:, 10].sum())}/{len(tk)}"
        res["infeasible_solves"] = int(np.sum(tk[:, 12] > 0))
        res["infeasible_solve_frac"] = float(np.mean(tk[:, 12] > 0))
        res["infeasible_stage_frac_mean"] = float(np.mean(tk[:, 12]))
        res["w_range_N"] = [float(tk[:, 13].min()), float(tk[:, 14].max())]
        res["pred_over_10deg_states"] = int(tk[:, 15].sum())
        res["pred_over_10deg_plan_time_s"] = float(tk[:, 15].sum() * PL.TS)
        res["pred_over_10deg_ticks"] = int(np.sum(tk[:, 15] > 0))
        res["pred_max_tilt_deg"] = float(tk[:, 16].max())
    if sv.size > 1:
        S = unpack_solves(sv)
        t0 = info["active_t0"]
        errs = []
        for j in range(len(S["k"])):
            ta = S["t_apply"][j, 0] - t0
            ref = np.array([REF.ref_at(info["ref"], ta + i * PL.TS, info["yaw_mode"]).p for i in range(NH + 1)])
            errs.append(np.sqrt(np.mean(np.sum((S["plan_xyz"][j] - ref) ** 2, axis=1))))
        res["plan_error_rms_m"] = {"median": float(np.median(errs)), "p95": float(np.percentile(errs, 95))}
        idx = np.linspace(0, len(S["k"]) - 1, min(model_samples, len(S["k"]))).astype(int)
        me = [horizon_model_error(S["x_pred"][j], S["useq"][j]) for j in idx]
        res["model_error_horizon_end"] = None if not me else {"n": len(me), "pos_m_median": float(np.median([m[0] for m in me])),
                                          "pos_m_max": float(np.max([m[0] for m in me])),
                                          "ang_deg_median": float(np.median([m[1] for m in me])),
                                          "ang_deg_max": float(np.max([m[1] for m in me]))}
    return res


def latest(pattern: str) -> Path | None:
    c = sorted(p for p in glob.glob(str(LOGS / pattern)) if (Path(p) / "arena.json").exists())
    return Path(c[-1]) if c else None


def sweep(logs: Path) -> dict:
    rows, table = [], []
    for L in LEADS:
        runs = []
        for s in TUNE_SEEDS:
            r = latest(f"s3_tune_R1_seed{s}_lead{L:02d}_*")
            if r is not None:
                runs.append(analyze_run(r, model_samples=0))
        rm = [x["rmse_3d_m"] for x in runs]
        ok = len(runs) == 3 and all(x["valid"] for x in runs)
        table.append({"lead_steps": L, "lead_s": L * PL.TS, "n": len(runs), "rmse_3d_m": rm,
                      "median_rmse_m": float(np.median(rm)) if rm else None, "all_valid": ok,
                      "failures": [x["supervisor"]["reasons"] for x in runs if not x["valid"]],
                      "missed_deadlines": [x.get("missed_deadlines") for x in runs]})
        rows += runs
    ok = [t for t in table if t["all_valid"]]
    if not ok:
        sel = {"lead_steps": None, "reason": "no lead passes: stop, no evaluation"}
    else:
        best = min(t["median_rmse_m"] for t in ok)
        tied = [t for t in ok if t["median_rmse_m"] <= best + 0.01]
        pick = min(tied, key=lambda t: t["lead_steps"])
        sel = {"lead_steps": pick["lead_steps"], "lead_s": pick["lead_s"], "median_rmse_m": pick["median_rmse_m"],
               "best_median_m": best, "tied_within_1cm": [t["lead_steps"] for t in tied]}
    return {"label": LABEL, "table": table, "selection": sel, "runs": rows}


def evaluate(logs: Path, lead_steps: int) -> dict:
    out = {"label": LABEL, "lead_steps": lead_steps, "delta_m": DELTA, "refs": {}}
    for ref in REF.NAMES:
        pairs = []
        for s in EVAL_SEEDS:
            b = latest(f"s2_b0_{ref}_seed{s}_2*")
            n = latest(f"s3_eval_{ref}_seed{s}_*")
            rb = analyze_run(b, 0) if b else None
            rn = analyze_run(n, 20) if n else None
            pairs.append({"seed": s, "b0": rb, "s3": rn,
                          "diff_rmse_m": (rn["rmse_3d_m"] - rb["rmse_3d_m"]) if rb and rn else None})
        diffs = [p["diff_rmse_m"] for p in pairs if p["diff_rmse_m"] is not None]
        fails = [p["seed"] for p in pairs if p["s3"] is None or not p["s3"]["valid"]]
        med = float(np.median(diffs)) if diffs else None
        dl = DELTA[ref]
        if len(diffs) < 5:
            verdict = "incomplete"
        elif med <= dl and not fails and med < -dl and all(x < 0 for x in diffs):
            verdict = "better"
        elif med <= dl and not fails:
            verdict = "no worse"
        else:
            verdict = "worse or inconclusive"
        out["refs"][ref] = {"pairs": pairs, "diffs_m": diffs, "median_diff_m": med,
                            "range_m": [float(min(diffs)), float(max(diffs))] if diffs else None,
                            "s3_failed_seeds": fails, "verdict": verdict, "n": len(diffs), "note": "n = 5: exploratory"}
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("sweep", "eval", "run"))
    ap.add_argument("--logs", default=str(LOGS))
    ap.add_argument("--lead-steps", type=int, default=None)
    ap.add_argument("--run", default=None)
    a = ap.parse_args(argv)
    if a.what == "sweep":
        res = sweep(Path(a.logs))
        (LOGS / "s3_sweep_summary.json").write_text(json.dumps(res, indent=1, default=float))
    elif a.what == "eval":
        res = evaluate(Path(a.logs), a.lead_steps)
        (LOGS / "s3_eval_summary.json").write_text(json.dumps(res, indent=1, default=float))
    else:
        res = analyze_run(Path(a.run))
    print(json.dumps(res, indent=1, default=float)[:30000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
