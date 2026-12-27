#!/usr/bin/env python3
"""NMPC 2027, EXPLORATORY (after the H1 verdict; deviations log 2026-12-27): the 10-run HIL block SQP-B-SPEED on R3
(stage nmpc27hilS, seeds 1-10) -> results/hil_speed_eval.json. H1's verdict (results/hil_eval.json) is unchanged by
anything here; no hypothesis test is claimed.

Written after the board replay's GO and before any run of this block. Reused unchanged: analyze_nmpc27.py's per-run
row, pair_cell (decide, delta = 0.01 m; reported as a description, not a verdict), result_ready_ms / timing_summary,
and analyze_hil_nmpc27.py's tick_arrays, run_checks and pooled.

Reported:
  - per run: validity (run_ok), tilt check, scheduling as planned, and the node binary (runner_cmd.json cpp_bin under
    build_sqp_ros_speed/, one sha256 across the block);
  - timing over the block (8000 ticks): result ready median / p99 / max, late ticks (> 42 ms), the margin to 42 ms
    (46 ms for context), ticks without a result-ready value, the split, QP iterations;
  - descriptive rows: HIL SQP-B-SPEED - SIL B1, - HIL SQP-B (BALANCE, block nmpc27hilB) and - SIL SQP-B, on R3.

    python3 app/x500/nmpc27/analyze_hil_speed.py          # -> results/hil_speed_eval.json
    python3 app/x500/nmpc27/analyze_hil_speed.py r12      # -> results/hil_speed_eval_r12.json

r12 (added 2026-12-27, before any R1/R2 SPEED run; deviations log): the 20-run SPEED block on R1 and R2, per reference
as above, plus: timing pooled over the 20 runs; every run's binary sha256 equal to the R3 block's (results/
hil_speed_eval.json); and the combined exploratory statement over the 30 SPEED runs, "0 late ticks on R1-R3 and better
than B1 on R1/R2", which holds only if all 30 runs are valid on the one binary with scheduling and tilt as planned,
0 ticks over 42 ms, and decide() gives "better" against SIL B1 on R1 and on R2.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_hil_nmpc27 as AH  # noqa: E402
import analyze_nmpc27 as AN  # noqa: E402

STAGE = "nmpc27hilS"
TAG = "sqpBspeed"
OUT = HERE / "results/hil_speed_eval.json"
OUT_R12 = HERE / "results/hil_speed_eval_r12.json"
SPEED_BUILD = "build_sqp_ros_speed"


def binary(run: Path) -> dict:
    f = run / "runner_cmd.json"
    d = json.loads(f.read_text()) if f.exists() else {}
    path = d.get("cpp_bin")
    return {"cpp_bin": path, "sha256": d.get("cpp_bin_sha256"),
            "is_speed_build": bool(path) and Path(path).parent.name == SPEED_BUILD}


def qp_iters(run: Path) -> np.ndarray:
    return np.load(run / "sqp.npz")["a"][:, AN.SQ["qp_iter"]] if (run / "sqp.npz").exists() else np.array([])


def evaluate(rows: dict, runs: dict, others: dict, ref: str = "R3") -> dict:
    """rows/runs: {seed: ...} of this block on ref; others: {'sil_b1'|'hil_balance'|'sil_sqpB': {seed: row}} on ref."""
    arrays = [runs[s]["arrays"] for s in AN.SEEDS if runs.get(s) and runs[s]["arrays"]]
    block = AH.pooled(arrays)
    t = block["result_ready_ms"]
    bins = {s: runs[s]["binary"] for s in AN.SEEDS if runs.get(s)}
    shas = sorted({b["sha256"] for b in bins.values() if b["sha256"]})
    valid = [s for s in AN.SEEDS if rows.get(s) and rows[s].get("valid")]
    checks = {s: runs[s]["checks"] for s in AN.SEEDS if runs.get(s)}
    all_ok = (len(valid) == len(AN.SEEDS) and all(b["is_speed_build"] for b in bins.values()) and len(bins) == 10
              and len(shas) == 1 and all(c["tilt_check_pass"] and c["scheduling_as_planned"] for c in checks.values()))
    qi = np.concatenate([runs[s]["qp_iter"] for s in AN.SEEDS if runs.get(s)]) if runs else np.array([])
    out = {"label": "EXPLORATORY, after the H1 verdict (H1 unchanged): HIL SQP-B with HPIPM SPEED on " + ref + "; "
                    "PX4 SITL + Gazebo on the PC, node on the KV260 A53, wired link; not a flight claim",
           "runs_complete_valid_speed_binary_scheduled": all_ok, "valid_runs": len(valid),
           "binary": {"sha256": shas, "all_speed_build": all(b["is_speed_build"] for b in bins.values()),
                      "per_seed": bins},
           "timing": block, "late_42": t.get("late_42"), "p99_ms": t.get("p99"), "max_ms": t.get("max"),
           "zero_late_and_p99_le_42": bool(t.get("pass")) and block["ticks_without_result_ready"] == 0,
           "qp_iter": AN.stats(qi) if qi.size else None,
           f"descriptive_rows_{ref}": {k: AN.pair_cell(rows, v) for k, v in others.items()},
           "per_run": {s: {"rmse_3d_m": rows[s] and rows[s].get("rmse_3d_m"), "checks": checks.get(s),
                           "late_42": ((rows[s] or {}).get("sqp") or {}).get("result_ready_ms", {}).get("late_42")}
                       for s in AN.SEEDS},
           "rows": rows}
    out[f"descriptive_rows_{ref}_note"] = ("pair_cell's decide() outcome is shown as a description of the paired "
                                       "differences, not as a hypothesis verdict")
    return out


def evaluate_r12(per_ref: dict, runs_r12: dict, r3: dict | None) -> dict:
    """per_ref: {'R1'|'R2': evaluate(...)}; runs_r12: {ref: {seed: run record}}; r3: results/hil_speed_eval.json."""
    arrays = [runs_r12[ref][s]["arrays"] for ref in ("R1", "R2") for s in AN.SEEDS
              if runs_r12[ref].get(s) and runs_r12[ref][s]["arrays"]]
    block = AH.pooled(arrays)
    t = block["result_ready_ms"]
    r3_sha = (r3 or {}).get("binary", {}).get("sha256") or []
    shas = sorted({e["binary"]["sha256"] for ref in ("R1", "R2") for e in runs_r12[ref].values() if e
                   and e["binary"]["sha256"]})
    same_binary = len(r3_sha) == 1 and shas == r3_sha
    r12_ok = all(per_ref[ref]["runs_complete_valid_speed_binary_scheduled"] for ref in ("R1", "R2")) and same_binary
    timing_ok = bool(t.get("pass")) and block["ticks_without_result_ready"] == 0 and t.get("late_42") == 0
    vs_b1 = {ref: per_ref[ref][f"descriptive_rows_{ref}"]["sil_b1"]["verdict"] for ref in ("R1", "R2")}
    r3_ok = bool(r3) and r3.get("runs_complete_valid_speed_binary_scheduled") and r3.get("late_42") == 0
    holds = bool(r12_ok and timing_ok and r3_ok and all(v == "better" for v in vs_b1.values()))
    return {"label": "EXPLORATORY, after the H1 verdict (H1 unchanged): HIL SQP-B with HPIPM SPEED on R1 and R2",
            "runs_complete_valid_speed_binary_scheduled": r12_ok, "same_binary_as_r3_block": same_binary,
            "binary_sha256": shas, "r3_block_sha256": r3_sha,
            "timing_r12": block, "late_42": t.get("late_42"), "p99_ms": t.get("p99"), "max_ms": t.get("max"),
            "zero_late_r12": timing_ok, "vs_sil_b1_decide": vs_b1,
            "combined_statement": {"text": "the SPEED configuration has 0 late ticks on R1-R3 and tracks better than "
                                           "B1 on R1/R2 (exploratory, 30 runs)", "holds": holds,
                                   "r3_block_ok_and_zero_late": bool(r3_ok)},
            "per_ref": per_ref}


def collect(ref: str, latest) -> tuple[dict, dict, dict]:
    rows, runs = {}, {}
    for s in AN.SEEDS:
        run = latest(f"{STAGE}_{TAG}_{ref}_seed{s}_*")
        rows[s] = AN.safe_per_run(run)
        runs[s] = None if run is None else {"arrays": AH.tick_arrays(run), "checks": AH.run_checks(run, rows[s]),
                                            "binary": binary(run), "qp_iter": qp_iters(run)}
    others = {"sil_b1": {s: AN.safe_per_run(latest(f"{AN.STAGE}_b1_{ref}_seed{s}_*")) for s in AN.SEEDS},
              "hil_balance": {s: AN.safe_per_run(latest(f"{AH.HIL_STAGE}_sqpB_{ref}_seed{s}_*")) for s in AN.SEEDS},
              "sil_sqpB": {s: AN.safe_per_run(latest(f"{AN.STAGE}_sqpB_{ref}_seed{s}_*")) for s in AN.SEEDS}}
    return rows, runs, others


def print_rows(res: dict, ref: str) -> None:
    for k, c in res[f"descriptive_rows_{ref}"].items():
        print(f"  {ref} HIL SPEED - {k}: median {c['median_diff_m'] if c['median_diff_m'] is None else round(1e3 * c['median_diff_m'], 1)} mm, "
              f"{c['negative_pairs']}/{c['n']} negative, decide: {c['verdict']} (description)")


def main(argv=None) -> int:
    a = sys.argv[1:] if argv is None else argv
    AN.HW.PC.use_point(AN.HW.AH0.POINT)
    AN.A5.validated_params = AN.HW.AH0.h0_params
    AN.HW.M.use_point(AN.HW.AH0.POINT)
    latest = AN.A5.A3.latest
    keys = ("runs_complete_valid_speed_binary_scheduled", "valid_runs", "late_42", "p99_ms", "max_ms",
            "zero_late_and_p99_le_42")
    if a[:1] == ["r12"]:
        per_ref, runs_r12 = {}, {}
        for ref in ("R1", "R2"):
            rows, runs, others = collect(ref, latest)
            per_ref[ref] = evaluate(rows, runs, others, ref)
            runs_r12[ref] = runs
        r3 = json.loads(OUT.read_text()) if OUT.exists() else None
        res = evaluate_r12(per_ref, runs_r12, r3)
        OUT_R12.write_text(json.dumps(res, indent=1, default=float) + "\n")
        print(json.dumps({k: res[k] for k in ("runs_complete_valid_speed_binary_scheduled", "same_binary_as_r3_block",
                                             "late_42", "p99_ms", "max_ms", "zero_late_r12", "vs_sil_b1_decide",
                                             "combined_statement")}, indent=1, default=float))
        for ref in ("R1", "R2"):
            print(ref, json.dumps({k: per_ref[ref][k] for k in keys}, default=float))
            print_rows(per_ref[ref], ref)
        return 0
    rows, runs, others = collect("R3", latest)
    res = evaluate(rows, runs, others)
    OUT.write_text(json.dumps(res, indent=1, default=float) + "\n")
    print(json.dumps({k: res[k] for k in keys}, indent=1, default=float))
    print_rows(res, "R3")
    return 0


if __name__ == "__main__":
    sys.exit(main())
