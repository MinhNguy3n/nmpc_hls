"""Offline analysis of the S6 block (run AFTER Gazebo has stopped; never alongside a run).
Label: SITL, mockup constants and tuning, float solver surrogate (12-state board timing as a stand-in).

One block, the current node, interleaved by seed (seeds 1-5, R1 then R2; B0, B1, S5b W3): s6_blk_{b0,b1,w3}_*.
Pairing only within the block, by seed and reference (S6 check-3 decision, 2026-11-24):
  Comparison A   B1 vs fresh B0           (the S3 rule, delta 1 cm)
  Comparison B   fresh S5b W3 vs B1       (the S3 rule, delta 1 cm; the main comparison)
Stops (fixed before the block): (1) any fresh B0 run differs from its S5a re-run by > 1 cm, or its S5a re-run is
missing (the check cannot be made; added 2026-11-24 after the block, no S6 run affected); (2) the fresh B0's or
B1's per-run RMSE range exceeds 1 cm on either reference -> report, no pairing.
Descriptive: fresh B0 vs S5a re-run per seed; fresh W3 vs the S5b evaluation runs per seed (PSO noise expected).
Diagnostics per run: the S5b set (analyze_s5b.analyze_run), plus for all arms: RMSE over t >= 5 s, the peak error and
its time, the extrapolation fraction of the applied setpoints and the online model error (for B0 and B1 these two are
diagnostics only: neither uses the model; the model has no acceleration feed-forward input).

    /usr/bin/python3 app/x500/analyze_s6.py
"""

from __future__ import annotations

import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_s2 as A2  # noqa: E402
import analyze_s5b as A5  # noqa: E402
import ident_px4cl as ID  # noqa: E402
import references as REF  # noqa: E402

LOGS = A5.LOGS
LABEL = A5.LABEL
ARMS = ("b0", "b1", "w3")
SEEDS = A5.EVAL_SEEDS
DELTA = A5.DELTA
T_LATE = 5.0
STOP_B0_REGRESSION_M = 0.01
STOP_RANGE_M = 0.01


def time_errors(d: dict) -> dict:
    info = d["info"]
    t0, t1 = A2.active_window(info)
    tg, Xg = A2.gt_states(d["gt"])
    w = (tg >= t0) & (tg <= t1)
    ta = tg[w] - t0
    e = np.array([REF.path_errors(info["ref"], t, Xg[i, 0:3], info["yaw_mode"])["e3d"]
                  for i, t in zip(np.where(w)[0], ta)])
    i = int(np.argmax(e))
    late = ta >= T_LATE
    return {"rmse_t5_m": float(np.sqrt(np.mean(e[late] ** 2))), "peak_m": float(e[i]), "peak_t_s": float(ta[i]),
            "peak_after_t5_m": float(e[late].max()), "peak_after_t5_t_s": float(ta[late][np.argmax(e[late])])}


def analyze_run(run: Path) -> dict:
    res = A5.analyze_run(run)
    d = A2.load(run)
    info = d["info"]
    res.update(time_errors(d))
    if info["mode"] != "px4cl":                  # B0, B1: diagnostics only (the reference's own setpoints)
        t0, t1 = A2.active_window(info)
        res["extrapolation"] = A5.extrapolation(d["stream"], t0, t1, source=0)
        e = ID.evaluate([ID.load_arena(run)], A5.validated_params())
        res["online_model_error"] = {**ID.summarize(e), "note": "diagnostic only: this arm does not use the model"} \
            if e.size else None
    return res


def block(logs: Path = LOGS) -> dict:
    runs = {}
    for ref in REF.NAMES:
        for s in SEEDS:
            for arm in ARMS:
                r = A5.A3.latest(f"s6_blk_{arm}_{ref}_seed{s}_*")
                runs[(arm, ref, s)] = analyze_run(r) if r else None
    out = {"label": LABEL, "delta_m": DELTA, "stops": {}, "regression": {}, "comparisons": {}, "runs": {}}
    for (arm, ref, s), r in runs.items():
        out["runs"][f"{arm}_{ref}_seed{s}"] = r
    # stop 1: fresh B0 vs its S5a re-run
    reg, reg_missing = [], []
    for ref in REF.NAMES:
        for s in SEEDS:
            old = A5.A3.latest(f"s5_b0rerun_{ref}_seed{s}_2*")
            new = runs[("b0", ref, s)]
            if not old:                          # the check cannot be made: a stop, not a skip (parked review)
                reg_missing.append({"ref": ref, "seed": s})
            if old and new:
                ro = A2.analyze_b0(A2.load(old))["rmse_3d_m"]
                reg.append({"ref": ref, "seed": s, "s5a_rerun_m": ro, "fresh_m": new["rmse_3d_m"],
                            "diff_m": new["rmse_3d_m"] - ro})
    out["regression"]["b0_vs_s5a_rerun"] = reg
    out["stops"]["b0_regression_over_1cm"] = [x for x in reg if abs(x["diff_m"]) > STOP_B0_REGRESSION_M]
    out["stops"]["b0_regression_missing_s5a_rerun"] = reg_missing
    w3d = []
    for ref in REF.NAMES:
        for s in SEEDS:
            old = A5.A3.latest(f"s5b_eval_{ref}_seed{s}_*")
            new = runs[("w3", ref, s)]
            if old and new:
                ro = A2.analyze_b0(A2.load(old))["rmse_3d_m"]
                w3d.append({"ref": ref, "seed": s, "s5b_eval_m": ro, "fresh_m": new["rmse_3d_m"],
                            "diff_m": new["rmse_3d_m"] - ro})
    out["regression"]["w3_vs_s5b_eval_descriptive"] = w3d
    # stop 2: per-run RMSE range of the baselines
    rng = {}
    for arm in ("b0", "b1"):
        for ref in REF.NAMES:
            v = [runs[(arm, ref, s)]["rmse_3d_m"] for s in SEEDS if runs[(arm, ref, s)]]
            rng[f"{arm}_{ref}"] = {"rmse_m": v, "range_m": float(max(v) - min(v)) if v else None, "n": len(v)}
    out["stops"]["baseline_ranges"] = rng
    out["stops"]["baseline_range_over_1cm"] = [k for k, v in rng.items() if v["range_m"] is not None
                                               and v["range_m"] > STOP_RANGE_M]
    complete = all(r is not None for r in runs.values())
    stop = bool(out["stops"]["b0_regression_over_1cm"] or out["stops"]["b0_regression_missing_s5a_rerun"]
                or out["stops"]["baseline_range_over_1cm"] or not complete)
    out["stopped_before_pairing"] = stop
    out["complete"] = complete
    if stop:
        return out
    for name, (a, b) in {"A_b1_vs_b0": ("b1", "b0"), "B_w3_vs_b1": ("w3", "b1")}.items():
        out["comparisons"][name] = {}
        for ref in REF.NAMES:
            pairs = [{"seed": s, a: runs[(a, ref, s)]["rmse_3d_m"], b: runs[(b, ref, s)]["rmse_3d_m"],
                      "diff_m": runs[(a, ref, s)]["rmse_3d_m"] - runs[(b, ref, s)]["rmse_3d_m"]} for s in SEEDS]
            diffs = [p["diff_m"] for p in pairs]
            fails = [s for s in SEEDS if not runs[(a, ref, s)]["valid"]]
            out["comparisons"][name][ref] = {"pairs": pairs, "median_diff_m": float(np.median(diffs)),
                                             "range_m": [float(min(diffs)), float(max(diffs))],
                                             "failed_seeds": fails, "verdict": A5.decide(diffs, fails, DELTA[ref]),
                                             "note": "n = 5: exploratory"}
    return out


def main() -> int:
    res = block()
    (LOGS / "s6_block_summary.json").write_text(json.dumps(res, indent=1, default=float))
    print(json.dumps({k: v for k, v in res.items() if k != "runs"}, indent=1, default=float)[:20000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
