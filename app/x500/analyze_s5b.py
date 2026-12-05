"""Offline analysis of S5b (run AFTER Gazebo has stopped; never alongside a run).
Label: SITL, mockup constants and tuning, float solver surrogate (12-state board timing as a stand-in).
"PSO on the PX4 closed-loop model, its velocity setpoints (and their integral) tracked by PX4" vs B0 re-run.

    /usr/bin/python3 app/x500/analyze_s5b.py tune            weight-set table (R1, seeds 101-103) and the selection
    /usr/bin/python3 app/x500/analyze_s5b.py eval --w N      paired evaluation vs s5_b0rerun and the decision
    /usr/bin/python3 app/x500/analyze_s5b.py run --run DIR   one run

Per run: the S3 metrics (analyze_s2.analyze_b0: truth-scored 3-D RMSE, along/cross, max error, fence margin, tilt,
Offboard losses, supervisor failures), net contacts and the minimum safety margin, and the S5b diagnostics:
  - missed deadlines, ready-by-t_apply;
  - plan: stages above the validated speeds (0.63 / 0.2 m/s), predicted |a_xy| range, stages over 1.73 m/s^2;
  - plan error (the plan's positions vs the reference over the horizon);
  - extrapolation fraction: active-phase ticks whose APPLIED setpoint (stream, source 1 = plan) exceeds 0.63 m/s
    horizontal or 0.2 m/s vertical;
  - online model error: the validated S5a model (s5a_ident.json params) vs the actual response at the 1.25 s
    horizon end, the same windows and code as the S5a validation (ident_px4cl.evaluate), beside R1 4.69 / R2 4.54 cm.
Selection rule (STOP S5a review): the lowest median 3-D RMSE over the three tuning runs among sets with no safety or
validity failure; ties within 1 cm -> the simpler set (declared order W1, W2, W3, W4, W6, W5); none passes -> stop.
Decision rule: as S3 (delta 1 cm, R1 and R2; n = 5, exploratory).
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_s2 as A2  # noqa: E402
import analyze_s3 as A3  # noqa: E402
import ident_px4cl as ID  # noqa: E402
import planner_cl as PC  # noqa: E402
import px4cl_model as M  # noqa: E402
import references as REF  # noqa: E402

LOGS = A3.LOGS
LABEL = "SITL, mockup constants and tuning, float solver surrogate (12-state board timing as a stand-in)"
NOTE = "the S5a median passed with only 3-5 mm to spare"
SETS = (1, 2, 3, 4, 5, 6)
SIMPLICITY = (1, 2, 3, 4, 6, 5)                  # declared in the S5b reply before any tuning run
TUNE_SEEDS = A3.TUNE_SEEDS
EVAL_SEEDS = A3.EVAL_SEEDS
DELTA = A3.DELTA
NX, NH = 12, 25
S5A_VALIDATION_MEDIAN_M = {"R1": 0.0469, "R2": 0.0454}


def unpack_solves(s: np.ndarray, nu: int) -> dict:
    i, out = 0, {}
    for name, n in (("k", 1), ("t_apply", 1), ("x_pred", NX), ("u_curr", nu), ("warm", NH * nu), ("useq", NH * nu),
                    ("xref", NH * NX), ("plan_xyz", (NH + 1) * 3), ("J", 1)):
        out[name] = s[:, i:i + n]
        i += n
    if i != s.shape[1]:
        raise ValueError(f"solves row has {s.shape[1]} columns, expected {i} for nu = {nu}")
    out["useq"] = out["useq"].reshape(-1, NH, nu)
    out["plan_xyz"] = out["plan_xyz"].reshape(-1, NH + 1, 3)
    return out


def validated_params() -> M.Params:
    p = json.loads((LOGS / "s5a_ident.json").read_text())["params"]
    return M.Params(**{k: v for k, v in p.items() if k != "sources"})


def extrapolation(stream: np.ndarray, t0: float, t1: float, source: int = 1) -> dict:
    """source: 1 = plan setpoints (S5b); 0 = direct setpoints (B0, B1: the reference itself)."""
    w = (stream[:, 0] >= t0) & (stream[:, 0] <= t1) & (stream[:, 3] == source)
    v = stream[w, 7:10]
    over = (np.hypot(v[:, 0], v[:, 1]) > PC.V_VALID_XY) | (np.abs(v[:, 2]) > PC.V_VALID_Z)
    return {"n_ticks": int(w.sum()), "frac": float(over.mean()) if w.any() else None,
            "max_v_xy": float(np.hypot(v[:, 0], v[:, 1]).max()) if w.any() else None,
            "max_abs_v_z": float(np.abs(v[:, 2]).max()) if w.any() else None}


def analyze_run(run: Path, model_error: bool = True) -> dict:
    d = A2.load(run)
    info = d["info"]
    res = {"run": run.name, "mode": info["mode"], "ref": info["ref"], "seed": info["seed"],
           "weights": info.get("weights"), **A2.analyze_b0(d)}
    nc = info.get("net_contacts", {}).get("n_samples", 0)
    res["net_contacts"] = nc
    res["min_safety_margin_m"] = info["supervisor"].get("min_safety_margin")
    res["valid"] = bool(res["valid"] and nc == 0)
    if info["mode"] != "px4cl":
        return res
    t0, t1 = A2.active_window(info)
    tk = d["ticks"]
    res["missed_deadlines"] = info["nmpc"]["missed_deadlines"]
    if tk.size > 1:
        res["ready_by_t_apply"] = f"{int(tk[:, 10].sum())}/{len(tk)}"
        res["plan_stage_over_valid_speed_frac_mean"] = float(np.mean(tk[:, 12]))
        res["plan_a_xy_range"] = [float(tk[:, 13].min()), float(tk[:, 14].max())]
        res["plan_stages_over_1p73"] = int(tk[:, 15].sum())
        res["plan_ticks_over_1p73"] = int(np.sum(tk[:, 15] > 0))
        res["plan_max_tilt_deg"] = float(tk[:, 16].max())
    res["extrapolation"] = extrapolation(d["stream"], t0, t1)
    if (run / "solves.npz").exists():
        S = unpack_solves(np.load(run / "solves.npz")["a"], int(info.get("nu", 3)))
        errs = []
        for j in range(len(S["k"])):
            ta = S["t_apply"][j, 0] - info["active_t0"]
            ref = np.array([REF.ref_at(info["ref"], ta + i * PC.TS, info["yaw_mode"]).p for i in range(NH + 1)])
            errs.append(np.sqrt(np.mean(np.sum((S["plan_xyz"][j] - ref) ** 2, axis=1))))
        if errs:
            res["plan_error_rms_m"] = {"median": float(np.median(errs)), "p95": float(np.percentile(errs, 95))}
    if model_error:
        e = ID.evaluate([ID.load_arena(run)], validated_params())
        res["online_model_error"] = {**ID.summarize(e), "s5a_validation_median_m": S5A_VALIDATION_MEDIAN_M[info["ref"]]} \
            if e.size else None
    return res


def tune(logs: Path) -> dict:
    table, rows = [], []
    for w in SETS:
        runs = [analyze_run(r) for s in TUNE_SEEDS for r in [A3.latest(f"s5b_tune_R1_seed{s}_W{w}_*")] if r]
        rm = [x["rmse_3d_m"] for x in runs]
        ok = len(runs) == 3 and all(x["valid"] for x in runs)
        table.append({"set": w, "n": len(runs), "rmse_3d_m": rm, "median_rmse_m": float(np.median(rm)) if rm else None,
                      "all_valid": ok, "net_contacts": [x["net_contacts"] for x in runs],
                      "failures": [x["supervisor"]["reasons"] for x in runs if not x["valid"]],
                      "missed_deadlines": [x.get("missed_deadlines") for x in runs]})
        rows += runs
    ok = [t for t in table if t["all_valid"]]
    if not ok:
        sel = {"set": None, "reason": "no set passes: stop, no evaluation"}
    else:
        best = min(t["median_rmse_m"] for t in ok)
        tied = [t for t in ok if t["median_rmse_m"] <= best + 0.01]
        pick = min(tied, key=lambda t: SIMPLICITY.index(t["set"]))
        sel = {"set": pick["set"], "median_rmse_m": pick["median_rmse_m"], "best_median_m": best,
               "tied_within_1cm": [t["set"] for t in tied]}
    return {"label": LABEL, "note": NOTE, "table": table, "selection": sel, "runs": rows}


def decide(diffs: list[float], fails: list[int], dl: float) -> str:
    if len(diffs) < 5:
        return "incomplete"
    med = float(np.median(diffs))
    if med < -dl and all(x < 0 for x in diffs) and not fails:
        return "better"
    if med <= dl and not fails:
        return "no worse"
    return "worse or inconclusive"


def evaluate(logs: Path, w: int) -> dict:
    out = {"label": LABEL, "note": NOTE, "set": w, "delta_m": DELTA, "refs": {}}
    for ref in REF.NAMES:
        pairs = []
        for s in EVAL_SEEDS:
            b = A3.latest(f"s5_b0rerun_{ref}_seed{s}_2*")
            n = A3.latest(f"s5b_eval_{ref}_seed{s}_*")
            rb = analyze_run(b, False) if b else None
            rn = analyze_run(n) if n else None
            pairs.append({"seed": s, "b0": rb, "s5b": rn,
                          "diff_rmse_m": (rn["rmse_3d_m"] - rb["rmse_3d_m"]) if rb and rn else None})
        diffs = [p["diff_rmse_m"] for p in pairs if p["diff_rmse_m"] is not None]
        fails = [p["seed"] for p in pairs if p["s5b"] is None or not p["s5b"]["valid"]]
        out["refs"][ref] = {"pairs": pairs, "diffs_m": diffs,
                            "median_diff_m": float(np.median(diffs)) if diffs else None,
                            "range_m": [float(min(diffs)), float(max(diffs))] if diffs else None,
                            "s5b_failed_seeds": fails, "verdict": decide(diffs, fails, DELTA[ref]), "n": len(diffs),
                            "note": "n = 5: exploratory"}
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("tune", "eval", "run"))
    ap.add_argument("--logs", default=str(LOGS))
    ap.add_argument("--w", type=int, default=None)
    ap.add_argument("--run", default=None)
    a = ap.parse_args(argv)
    if a.what == "tune":
        res = tune(Path(a.logs))
        (LOGS / "s5b_tune_summary.json").write_text(json.dumps(res, indent=1, default=float))
    elif a.what == "eval":
        res = evaluate(Path(a.logs), a.w)
        (LOGS / "s5b_eval_summary.json").write_text(json.dumps(res, indent=1, default=float))
    else:
        res = analyze_run(Path(a.run))
    print(json.dumps(res, indent=1, default=float)[:30000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
