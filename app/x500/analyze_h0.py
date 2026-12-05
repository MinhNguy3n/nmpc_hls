"""Offline analysis of the H0 SIL block (run AFTER Gazebo has stopped; never alongside a run). Written 2026-12-04,
before any H0 data; the rules are those pre-registered in .copilot/chats/2026-12-04-claude-x500-hil-h0-plan.md.
Label: SITL, x500_est, PX4 stock position gains; NMPC W3 on the PX4CL point x500_est_h0, float C model (SIL),
12-state board timing as the charged-delay stand-in (as S5b/S6).

One block, interleaved by seed (seeds 1-5, R1 and R2): h0_sil_w3_{ref}_seed{s} and h0_b1_{ref}_seed{s}.
  Stops (before any pairing): (1) a fresh B1 differs from its E2 run (e2_est_b1_*) by > 1 cm 3-D RMSE, or the E2
  run is missing; (2) the fresh B1's per-run RMSE range exceeds 1 cm on either reference; (3) the block is incomplete.
  Main comparison: SIL W3 vs fresh B1, paired by seed, per reference; analyze_s5b.decide with delta = 1 cm:
  "better" = median diff < -1 cm, all five diffs < 0 and no SIL failure; "no worse" = median <= +1 cm and no
  failure; otherwise "worse or inconclusive". n = 5 per reference: exploratory.
  Reported with it (descriptive): cross-/along-track RMS, RMSE over t >= 5 s, peak error, the share of applied
  setpoints beyond the point's validated speeds (v_valid_xy, v_valid_z), the online model error (the H0
  identification's params on the SIL run's own logs), missed deadlines, net contacts, max tilt; SIL vs E2 B0.
  H0 rule (handoff section 3): if SIL is not "better" than B1 on both references, report it and stop before H1.

    /usr/bin/python3 app/x500/analyze_h0.py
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
import analyze_s6 as AS6  # noqa: E402
import planner_cl as PC  # noqa: E402
import px4cl_model as M  # noqa: E402
import references as REF  # noqa: E402

LOGS = A5.LOGS
POINT = "x500_est_h0"
LABEL = ("SITL, x500_est (2.1 kg, MDPI inertia scaled, PX4 gz x500 propulsion), PX4 stock position gains; NMPC W3 "
         f"on PX4CL point {POINT}, float C model (SIL), 12-state board timing as the charged-delay stand-in")
SEEDS = (1, 2, 3, 4, 5)
DELTA_M = 0.01
STOP_B1_REGRESSION_M = 0.01
STOP_RANGE_M = 0.01


def h0_params() -> M.Params:
    p = json.loads((LOGS / "h0_ident.json").read_text())["params"]
    return M.Params(**{k: v for k, v in p.items() if k != "sources"})


def analyze(run: Path) -> dict:
    r = A5.analyze_run(run)                      # px4cl: extrapolation (PC.V_VALID_*), online model error
    r.update(AS6.time_errors(A2.load(run)))
    if r["mode"] != "px4cl":                     # B1: the reference's own setpoints against the same speeds
        t0, t1 = A2.active_window(A2.load(run).get("info"))
        r["extrapolation"] = A5.extrapolation(A2.load(run)["stream"], t0, t1, source=0)
    return r


def block(logs: Path = LOGS) -> dict:
    PC.use_point(POINT)
    A5.validated_params = h0_params              # the online model error uses the H0 identification
    runs = {}
    for ref in REF.NAMES:
        for s in SEEDS:
            for arm, pre in (("sil", f"h0_sil_w3_{ref}_seed{s}_*"), ("b1", f"h0_b1_{ref}_seed{s}_*")):
                r = A5.A3.latest(pre)
                runs[(arm, ref, s)] = analyze(r) if r else None
    out = {"label": LABEL, "point": POINT, "delta_m": DELTA_M, "stops": {}, "regression": {}, "comparison": {},
           "runs": {f"{a}_{r}_seed{s}": v for (a, r, s), v in runs.items()}}
    reg, missing = [], []
    for ref in REF.NAMES:
        for s in SEEDS:
            old = A5.A3.latest(f"e2_est_b1_{ref}_seed{s}_2*")
            new = runs[("b1", ref, s)]
            if not old:
                missing.append({"ref": ref, "seed": s})
            if old and new:
                ro = A2.analyze_b0(A2.load(old))["rmse_3d_m"]
                reg.append({"ref": ref, "seed": s, "e2_m": ro, "fresh_m": new["rmse_3d_m"], "diff_m": new["rmse_3d_m"] - ro})
    out["regression"]["b1_vs_e2"] = reg
    out["stops"]["b1_regression_over_1cm"] = [x for x in reg if abs(x["diff_m"]) > STOP_B1_REGRESSION_M]
    out["stops"]["b1_regression_missing_e2"] = missing
    rng = {}
    for ref in REF.NAMES:
        v = [runs[("b1", ref, s)]["rmse_3d_m"] for s in SEEDS if runs[("b1", ref, s)]]
        rng[ref] = {"rmse_m": v, "range_m": float(max(v) - min(v)) if v else None}
    out["stops"]["b1_ranges"] = rng
    out["stops"]["b1_range_over_1cm"] = [k for k, v in rng.items() if v["range_m"] is not None and v["range_m"] > STOP_RANGE_M]
    complete = all(v is not None for v in runs.values())
    out["complete"] = complete
    stop = bool(out["stops"]["b1_regression_over_1cm"] or missing or out["stops"]["b1_range_over_1cm"] or not complete)
    out["stopped_before_pairing"] = stop
    if stop:
        return out
    for ref in REF.NAMES:
        pairs = [{"seed": s, "sil_m": runs[("sil", ref, s)]["rmse_3d_m"], "b1_m": runs[("b1", ref, s)]["rmse_3d_m"],
                  "diff_m": runs[("sil", ref, s)]["rmse_3d_m"] - runs[("b1", ref, s)]["rmse_3d_m"],
                  "diff_cross_m": runs[("sil", ref, s)]["cross_rms_m"] - runs[("b1", ref, s)]["cross_rms_m"],
                  "diff_t5_m": runs[("sil", ref, s)]["rmse_t5_m"] - runs[("b1", ref, s)]["rmse_t5_m"]} for s in SEEDS]
        diffs = [p["diff_m"] for p in pairs]
        fails = [s for s in SEEDS if not runs[("sil", ref, s)]["valid"]]
        sil = [runs[("sil", ref, s)] for s in SEEDS]
        out["comparison"][ref] = {
            "pairs": pairs, "median_diff_m": float(np.median(diffs)), "range_m": [float(min(diffs)), float(max(diffs))],
            "failed_sil_seeds": fails, "verdict": A5.decide(diffs, fails, DELTA_M), "note": "n = 5: exploratory",
            "sil_extrapolation_frac": [x["extrapolation"]["frac"] for x in sil],
            "sil_online_model_error_median_m": [(x.get("online_model_error") or {}).get("median_m") for x in sil],
            "sil_missed_deadlines": [x.get("missed_deadlines") for x in sil],
            "sil_max_tilt_deg": [x["max_tilt_deg"] for x in sil], "b1_max_tilt_deg": [runs[("b1", ref, s)]["max_tilt_deg"] for s in SEEDS]}
        e2b0 = [A5.A3.latest(f"e2_est_b0_{ref}_seed{s}_2*") for s in SEEDS]
        out["comparison"][ref]["sil_minus_e2_b0_m"] = [runs[("sil", ref, s)]["rmse_3d_m"] - A2.analyze_b0(A2.load(r))["rmse_3d_m"]
                                                       for s, r in zip(SEEDS, e2b0) if r]
    out["h0_go_to_h1"] = all(out["comparison"][ref]["verdict"] == "better" for ref in REF.NAMES)
    return out


def main() -> int:
    res = block()
    (LOGS / "h0_block_summary.json").write_text(json.dumps(res, indent=1, default=float))
    print(json.dumps({k: v for k, v in res.items() if k != "runs"}, indent=1, default=float)[:20000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
