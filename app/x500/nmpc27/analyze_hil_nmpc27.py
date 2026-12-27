#!/usr/bin/env python3
"""NMPC 2027 plan Task 7, "Analyse H1": the HIL block (SQP-B on the KV260's A53, R1-R3 x seeds 1-10) against the
Task 6 SIL B1 runs -> results/hil_eval.json.

Written after the HIL block finished and before any of its numbers were looked at (deviations log 2026-12-27).
OFFLINE only (never during a Gazebo run). Label: HIL (PX4 SITL + Gazebo on the PC, the NMPC node on the KV260's A53
over the wired link); not a flight claim.

Reused unchanged: analyze_nmpc27.py's per-run row (safe_per_run: analyze_hil_w8's metrics and validity), pair_cell
(decide from analyze_s5b.py:142, dl = delta = 0.01 m; fails = the FIRST arm's failed seeds), result_ready_ms and
timing_summary (H1's timing half), and hil_smoke.py's per-tick split and scheduling check.

H1 (plan): HIL SQP-B - SIL B1 is "better" on R1 AND R2, AND 0 late ticks (result ready > 42 ms wall) over the HIL
block, AND p99 result ready <= 42 ms (smoke or block). The block's timing is pooled over all 30 runs, R3 included.
A tick with no result-ready value (no stages or sqp row) is counted and reported; H1's timing half needs it to be 0
or explained.

Context, no test:
  - the secondary row HIL SQP-B - SIL SQP-B per reference: "matches" when |median diff| <= delta (0.01 m), else
    "does not match" (reading fixed 2026-12-27 before the block's numbers were seen; deviations log);
  - per-run validity checks: run_ok, the tilt check (tilt_check.json pass), the scheduling record (as planned);
  - the HIL rows against B1 on R3, and the timing per reference.

    python3 app/x500/nmpc27/analyze_hil_nmpc27.py          # -> results/hil_eval.json
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_nmpc27 as AN  # noqa: E402
import hil_smoke as HS  # noqa: E402

HIL_STAGE = "nmpc27hilB"
OUT = HERE / "results/hil_eval.json"
SMOKE = HERE / "results/hil_smoke.json"
H1_REFS = ("R1", "R2")


def tick_arrays(run: Path) -> dict | None:
    """Per tick (ms): H1's result ready (over the ticks log, NaN where a tick has no stages/sqp row) and the split
    (over the requests with both rows). None if the run has no sqp log."""
    if not (run / "sqp.npz").exists():
        return None
    s = np.load(run / "sqp.npz")["a"]
    st = np.load(run / "stages.npz")
    rr = AN.result_ready_ms(AN.load_ticks(run), st[list(st.keys())[0]], np.load(run / "odom.npz")["a"], s)
    return {"result_ready": rr["result_ready"], "split": HS.split_arrays(run)}


def run_checks(run: Path, row: dict | None) -> dict:
    tc = run / "tilt_check.json"
    tilt = json.loads(tc.read_text()) if tc.exists() else None
    sp = HS.split_ms(run) if (run / "stages.npz").exists() and (run / "sqp.npz").exists() else {}
    sc = HS.sched_check(run, sp.get("first_tick0_mono"))
    bl = run / "board_load.json"
    return {"run": run.name, "valid": bool(row and row.get("valid")),
            "supervisor_reasons": row and row.get("supervisor_reasons"),
            "tilt_check_pass": tilt and tilt.get("pass"), "tilt_sp_max_deg": tilt and tilt.get("max_tilt_sp_deg"),
            "tilt_real_max_deg": tilt and tilt.get("max_tilt_real_deg"),
            "scheduling_as_planned": sc["settings_as_planned"], "scheduling": sc,
            "board_load": json.loads(bl.read_text()) if bl.exists() else None}


def pooled(arrays: list[dict]) -> dict:
    rr = np.concatenate([a["result_ready"] for a in arrays]) if arrays else np.array([])
    out = {"result_ready_ms": AN.timing_summary(rr), "ticks": int(rr.size),
           "ticks_without_result_ready": int(np.sum(~np.isfinite(rr)))}
    out["split_ms"] = {k: AN.stats(np.concatenate([a["split"][k] for a in arrays]))
                       for k in ("wait", "prep", "fb", "total", "other", "diag", "result_ready")} if arrays else {}
    return out


def matches(cell: dict) -> str | None:
    m = cell.get("median_diff_m")
    return None if m is None else ("matches" if abs(m) <= AN.DELTA_M else "does not match")


def evaluate(hil: dict, sil: dict, runs: dict) -> dict:
    out = {"label": "HIL (PX4 SITL + Gazebo on the PC, SQP-B node on the KV260 A53, wired link); not a flight claim",
           "delta_m": AN.DELTA_M, "late_ms": AN.LATE_MS, "charge_ms_context": AN.CHARGE_MS}
    cells = {ref: AN.pair_cell(hil[ref], sil["b1"][ref]) for ref in AN.REFS}
    arrays = {ref: [a for a in (runs[ref][s]["arrays"] for s in AN.SEEDS if runs[ref].get(s)) if a]
              for ref in AN.REFS}
    block = pooled([a for ref in AN.REFS for a in arrays[ref]])
    smoke = json.loads(SMOKE.read_text()) if SMOKE.exists() else None
    smoke_t = (smoke or {}).get("h1_timing") or {}
    v = {ref: cells[ref]["verdict"] for ref in H1_REFS}
    t = block["result_ready_ms"]
    timing_ok = bool(t.get("pass")) and block["ticks_without_result_ready"] == 0 and \
        (smoke_t.get("p99") is None or smoke_t["p99"] <= AN.LATE_MS)
    if any(x == "incomplete" for x in v.values()) or t.get("n", 0) == 0:
        overall = "incomplete"
    elif all(x == "better" for x in v.values()) and timing_ok:
        overall = "confirmed"
    else:
        overall = "refuted"
    out["H1"] = {"comparison": "HIL sqpB - SIL b1", "refs": list(H1_REFS), "verdicts": v,
                 "late_ticks_block": t.get("late_42"), "p99_block_ms": t.get("p99"), "max_block_ms": t.get("max"),
                 "p99_smoke_ms": smoke_t.get("p99"),
                 "ticks_without_result_ready": block["ticks_without_result_ready"],
                 "timing_half_pass": timing_ok, "overall": overall}
    out["cells_vs_b1"] = cells
    out["timing_block"] = block
    out["timing_per_ref"] = {ref: pooled(arrays[ref]) for ref in AN.REFS}
    out["timing_smoke"] = smoke_t or None
    sec = {ref: AN.pair_cell(hil[ref], sil["sqpB"][ref]) for ref in AN.REFS}
    out["secondary_hil_vs_sil_sqpB"] = {ref: {**sec[ref], "label": matches(sec[ref])} for ref in AN.REFS}
    out["per_ref"] = {}
    for ref in AN.REFS:
        rr = [r for r in hil[ref].values() if r]
        out["per_ref"][ref] = {
            "n": len(rr), "valid": sum(bool(r.get("valid")) for r in rr),
            **{k: AN.stats([r[k] for r in rr if r.get(k) is not None])
               for k in ("rmse_3d_m", "rmse_t_lt5_m", "rmse_t_ge5_m", "max_tilt_deg")},
            "requests": sum(r["sqp"]["requests"] for r in rr if r.get("sqp")),
            "accepted": sum(r["sqp"]["accepted"] for r in rr if r.get("sqp")),
            "nlp_status_other": sum(r["sqp"]["nlp_status_other"] for r in rr if r.get("sqp")),
            "nlp_status_2_iter_limit": sum(r["sqp"]["nlp_status_2_iter_limit"] for r in rr if r.get("sqp")),
            "qp_status_nonzero": sum(r["sqp"]["qp_status_nonzero"] for r in rr if r.get("sqp")),
            "node_late_total": sum(r["sqp"]["node_late_total"] for r in rr if r.get("sqp")),
            "state_wait_ms_context_median_of_runs": AN.stats(
                [r["sqp"]["state_wait_ms_context"]["median"] for r in rr if r.get("sqp")
                 and r["sqp"].get("state_wait_ms_context")]),
            "sil_b1_rmse_3d_m": AN.stats([r["rmse_3d_m"] for r in sil["b1"][ref].values()
                                          if r and r.get("rmse_3d_m") is not None]),
            "sil_sqpB_rmse_3d_m": AN.stats([r["rmse_3d_m"] for r in sil["sqpB"][ref].values()
                                            if r and r.get("rmse_3d_m") is not None])}
    out["run_checks"] = {ref: {s: runs[ref][s]["checks"] if runs[ref].get(s) else None for s in AN.SEEDS}
                         for ref in AN.REFS}
    out["rows"] = {ref: hil[ref] for ref in AN.REFS}
    return out


def main(argv=None) -> int:
    AN.HW.PC.use_point(AN.HW.AH0.POINT)
    AN.A5.validated_params = AN.HW.AH0.h0_params
    AN.HW.M.use_point(AN.HW.AH0.POINT)
    latest = AN.A5.A3.latest
    hil, runs = {}, {}
    for ref in AN.REFS:
        hil[ref], runs[ref] = {}, {}
        for s in AN.SEEDS:
            run = latest(f"{HIL_STAGE}_sqpB_{ref}_seed{s}_*")
            row = AN.safe_per_run(run)
            hil[ref][s] = row
            runs[ref][s] = None if run is None else {"arrays": tick_arrays(run), "checks": run_checks(run, row)}
    sil = {arm: {ref: {s: AN.safe_per_run(latest(f"{AN.STAGE}_{arm}_{ref}_seed{s}_*")) for s in AN.SEEDS}
                 for ref in AN.REFS} for arm in ("b1", "sqpB")}
    res = evaluate(hil, sil, runs)
    OUT.write_text(json.dumps(res, indent=1, default=float) + "\n")
    print(json.dumps({"H1": res["H1"],
                      "secondary": {r: c["label"] for r, c in res["secondary_hil_vs_sil_sqpB"].items()}}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
