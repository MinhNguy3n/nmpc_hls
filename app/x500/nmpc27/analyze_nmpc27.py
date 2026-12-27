"""NMPC 2027 plan Task 6 (and Task 7's timing): the SIL evaluation of H2-H4 and the per-arm table; H1's timing half.

Written before any evaluation run (plan Task 6). OFFLINE only (never during a Gazebo run). Label: SITL (Gazebo), not
a flight claim.

Reused unchanged: `decide` (analyze_s5b.py:142; dl = delta = 0.01 m) and the per-run metrics of analyze_hil_w8.py
(AC.safe_analyze for the 3-D RMSE and its parts, AC.split_rmse for t < 5 s / t >= 5 s, AO2.run_ok for validity, the
report row's fields). Added here: the SQP timing, iteration, slack and saturation-use columns from the node's `sqp`
log, the node's own late ticks, and H1's wall-time result-ready.

Pairs (plan): matched by seed 1-10, diff = first arm - second arm (3-D RMSE). As analyze_s5b.evaluate: a pair enters
`diffs` when both runs have metrics; `fails` = the seeds where the FIRST arm (the arm under test) is missing or not
valid (any supervisor stop, net contact, missed deadline or incomplete log: AO2.run_ok); seeds where only the second
arm failed are listed (`second_failed_seeds`) and their pair still enters `diffs` when both have metrics. Fewer than 5
pairs -> "incomplete" (decide).

Hypotheses (plan; deviations log 2026-12-26):
  H2  SIL SQP-B - SIL SQP-A on R3 (RTF 0.5): "better" or "no worse" confirms, with the claim fixed per outcome;
      secondary, descriptive: each arm's R3 RMSE over t < 5 s.
  H3  SIL SQP-B - SIL SQP-B-noN2b on R1 and R2 (RTF 0.5): "better" on both.
  H4  SIL SQP-B at r_c - SIL SQP-B-conv at r_c on R1, R2, R3: "no worse" on all three. decide returns "better" when
      the median is below -delta with every diff negative; that outcome also satisfies "median <= delta, no failed
      run", so it counts as "no worse" for H4.
  H1  (HIL, Task 7) the timing half here: per tick, result ready = wall time on the node's machine from the tick's
      start (stages m_tick0) to the plan ready (stages m_ready, stamped when the plan is stored) plus the SQP
      diagnostics (sqp t_diag_us, run on the solver thread after the plan is stored), as the charge and HIL-K define
      it (correction 2026-12-26). Late = result ready > 42 ms wall (the solve part of the 46 ms charge, as in HIL-K);
      p99 <= 42 ms; the 46 ms total is reported for context. Context only: the state's wait from its arrival (receive
      stamp of the odom row whose PX4 sample time equals the tick's t_meas) to the tick's start; in SITL/HIL at
      RTF < 1 the tick fires on the sim clock, so this wait is stretched by 1/RTF in wall time.

    python3 app/x500/nmpc27/analyze_nmpc27.py sil          # -> results/sil_eval.json
    python3 app/x500/nmpc27/analyze_nmpc27.py run RUN_DIR  # one run's row
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import analyze_hil_w8 as HW  # noqa: E402  (per-run metrics, unchanged)
import analyze_s5b as A5  # noqa: E402  (decide, unchanged)

decide = A5.decide
STAGE = "nmpc27"
SEEDS = tuple(range(1, 11))
REFS = ("R1", "R2", "R3")
DELTA_M = 0.01
LATE_MS = 42.0          # H1's gate: the solve part of the 46 ms charge (correction 2026-12-26)
CHARGE_MS = 46.0        # the total charge, context only
SLACK_ACTIVE = 1e-6     # a slack above this (dimensionless violation of a normalized constraint) counts as active
SAT_USE = 0.99          # ||a_cmd,xy|| / a_sat at stage 0 at or above this counts as saturation in use
ARMS = {"b1": "b1", "sqpB": "sqpB", "sqpA": "sqpA", "sqpBnoN2b": "sqpBnoN2b",   # RTF 0.5 blocks (nmpc27_r{1,2,3})
        "sqpBconv": "sqpBconv", "sqpBrc": "sqpBrc"}                             # r_c blocks (conv, sqpB_rc)
HYPS = {
    "H2": {"first": "sqpB", "second": "sqpA", "refs": ("R3",), "confirm": ("better", "no worse")},
    "H3": {"first": "sqpB", "second": "sqpBnoN2b", "refs": ("R1", "R2"), "confirm": ("better",)},
    "H4": {"first": "sqpBrc", "second": "sqpBconv", "refs": ("R1", "R2", "R3"), "confirm": ("better", "no worse")},
}
H2_CLAIMS = {"better": "constraints beat smoothed saturation where the limit binds",
             "no worse": "the constraint form costs nothing; the saturation treatment is immaterial at this operating "
                         "point (not reported as 'B is better')",
             "worse or inconclusive": "H2 refuted", "incomplete": "incomplete"}
OUT = HERE / "results/sil_eval.json"
# sqp log columns (sqp_link.hpp)
SQ = dict(k=0, accepted=1, cold=2, nlp_status=3, sqp_iter=4, qp_status=5, qp_iter=6, t_prep_us=7, t_fb_us=8,
          t_total_us=9, res_stat=10, res_eq=11, cost=12, slack_acc=13, slack_az=14, slack_v=15, a_ratio0=16,
          m_reply=17, t_diag_us=18)
# ticks log columns used (cpp_arena.py: k t_tick t_meas charge_solve charge t_apply wall_start wall_end sim_start
# sim_end ready ...); stages: k m_tick0 n2b_s m_tick1 m_job0 m_sent m_reply m_ready ...;
# odom.npz: t_recv_sim t_recv_wall t_px4 t_px4_sample valid x(12)
TK_K, TK_TMEAS, TK_W0, TK_W1, TK_READY = 0, 2, 6, 7, 10
ST_K, ST_TICK0, ST_JOB0, ST_READY = 0, 1, 4, 7
OD_WALL, OD_SAMPLE = 1, 3


# ---------------------------------------------------------------- timing (H1) and SQP columns
def stats(v) -> dict | None:
    v = np.asarray(v, float)
    v = v[np.isfinite(v)]
    if v.size == 0:
        return None
    return {"n": int(v.size), "median": float(np.median(v)), "p99": float(np.percentile(v, 99)), "max": float(v.max())}


def result_ready_ms(ticks: np.ndarray, stages: np.ndarray, odom: np.ndarray, sqp: np.ndarray) -> dict:
    """Per tick (ms, wall; rows of `ticks`): result ready = m_ready - m_tick0 + t_diag (H1); context: the state's
    wait from arrival to m_tick0, and the compute (m_ready - m_job0 + t_diag). NaN where the tick has no stages or
    sqp row (result ready, compute) or its state is not in the odom log (wait)."""
    stg = {int(r[ST_K]): r for r in stages}
    tick0 = np.array([stg[int(k)][ST_TICK0] if int(k) in stg else np.nan for k in ticks[:, TK_K]])
    job0 = np.array([stg[int(k)][ST_JOB0] if int(k) in stg else np.nan for k in ticks[:, TK_K]])
    ready = np.array([stg[int(k)][ST_READY] if int(k) in stg else np.nan for k in ticks[:, TK_K]])
    order = np.argsort(odom[:, OD_SAMPLE])
    samp, wall = odom[order, OD_SAMPLE], odom[order, OD_WALL]
    i = np.clip(np.searchsorted(samp, ticks[:, TK_TMEAS]), 0, len(samp) - 1)
    j = np.clip(i - 1, 0, len(samp) - 1)
    pick = np.where(np.abs(samp[j] - ticks[:, TK_TMEAS]) < np.abs(samp[i] - ticks[:, TK_TMEAS]), j, i)
    found = np.abs(samp[pick] - ticks[:, TK_TMEAS]) < 1e-6
    arrival = np.where(found, wall[pick], np.nan)
    diag = dict(zip(sqp[:, SQ["k"]].astype(int), sqp[:, SQ["t_diag_us"]] * 1e-6))
    t_diag = np.array([diag.get(int(k), np.nan) for k in ticks[:, TK_K]])
    return {"result_ready": 1e3 * (ready - tick0 + t_diag),
            "state_wait": 1e3 * (tick0 - arrival),
            "compute": 1e3 * (ready - job0 + t_diag),
            "unmatched": int(np.sum(~found))}


def timing_summary(rr_ms) -> dict:
    """H1's timing half on pooled per-tick result-ready (ms): late > 42 ms, p99 <= 42 ms; 46 ms for context."""
    v = np.asarray(rr_ms, float)
    v = v[np.isfinite(v)]
    s = stats(v)
    if s is None:
        return {"n": 0, "pass": None}
    return {**s, "late_42": int(np.sum(v > LATE_MS)), "late_46_context": int(np.sum(v > CHARGE_MS)),
            "margin_p99_to_42_ms": LATE_MS - s["p99"], "margin_max_to_42_ms": LATE_MS - s["max"],
            "margin_max_to_46_ms_context": CHARGE_MS - s["max"],
            "pass": bool(s["p99"] <= LATE_MS and int(np.sum(v > LATE_MS)) == 0)}


def load_ticks(run: Path) -> np.ndarray:
    z = np.load(run / "ticks.npz")
    return z[list(z.keys())[0]]


def sqp_columns(run: Path) -> dict | None:
    """The SQP node's columns: timing, iterations, statuses, slack activity, saturation use, node late ticks,
    wall-time result-ready. None for a run without an sqp log (B1)."""
    if not (run / "sqp.npz").exists():
        return None
    s = np.load(run / "sqp.npz")["a"]
    tk = load_ticks(run)
    a = HW.info(run)
    od = np.load(run / "odom.npz")["a"]
    st = np.load(run / "stages.npz")
    rr = result_ready_ms(tk, st[list(st.keys())[0]], od, s)
    sl = s[:, [SQ["slack_acc"], SQ["slack_az"], SQ["slack_v"]]]
    ratio = s[:, SQ["a_ratio0"]]
    nm = a.get("nmpc") or {}
    late_node = int(np.sum(tk[:, TK_READY] == 0))
    return {
        "requests": int(len(s)), "accepted": int(s[:, SQ["accepted"]].sum()),
        "rejected": int(np.sum(s[:, SQ["accepted"]] == 0)), "cold_starts": int(s[:, SQ["cold"]].sum()),
        "nlp_status_0": int(np.sum(s[:, SQ["nlp_status"]] == 0)),
        "nlp_status_2_iter_limit": int(np.sum(s[:, SQ["nlp_status"]] == 2)),
        "nlp_status_other": int(np.sum(~np.isin(s[:, SQ["nlp_status"]], (0, 2)))),
        "qp_status_nonzero": int(np.sum(s[:, SQ["qp_status"]] != 0)),
        "iterations": stats(s[:, SQ["sqp_iter"]]),
        "t_prep_ms": stats(s[:, SQ["t_prep_us"]] * 1e-3), "t_fb_ms": stats(s[:, SQ["t_fb_us"]] * 1e-3),
        "t_total_ms": stats(s[:, SQ["t_total_us"]] * 1e-3), "t_diag_ms": stats(s[:, SQ["t_diag_us"]] * 1e-3),
        "slack_max": {"acc": float(sl[:, 0].max()), "az": float(sl[:, 1].max()), "v": float(sl[:, 2].max())},
        "slack_active_frac": {"acc": float(np.mean(sl[:, 0] > SLACK_ACTIVE)),
                              "az": float(np.mean(sl[:, 1] > SLACK_ACTIVE)),
                              "v": float(np.mean(sl[:, 2] > SLACK_ACTIVE)),
                              "any": float(np.mean(np.any(sl > SLACK_ACTIVE, axis=1)))},
        "a_ratio0": stats(ratio), "sat_use_frac": float(np.mean(ratio >= SAT_USE)),
        "node_late": late_node, "overruns_skipped": int(nm.get("overruns_skipped") or 0),
        "node_late_total": late_node + int(nm.get("overruns_skipped") or 0),
        "result_ready_ms": timing_summary(rr["result_ready"]), "compute_ms": stats(rr["compute"]),
        "state_wait_ms_context": stats(rr["state_wait"]), "state_unmatched_context": rr["unmatched"],
    }


# ---------------------------------------------------------------- per run (analyze_hil_w8's report row + columns)
def per_run(run: Path) -> dict:
    r = HW.AC.safe_analyze(run)
    lo, hi = HW.AC.split_rmse(HW.D.load(run))
    a = HW.info(run)
    row = {k: r.get(k) for k in ("rmse_3d_m", "cross_rms_m", "along_rms_m", "peak_m", "peak_t_s", "max_tilt_deg",
                                  "missed_deadlines")}
    row.update({"run": run.name, "valid": bool(HW.AO2.run_ok(r)), "rmse_t_lt5_m": lo, "rmse_t_ge5_m": hi,
                "tilt_margin_deg": 10.0 - r["max_tilt_deg"],
                "min_fence_margin_m": a["supervisor"]["min_fence_margin"],
                "beyond_v_valid_frac": (r.get("extrapolation") or {}).get("frac"),
                "supervisor_reasons": a["supervisor"]["reasons"], "net_contacts": r.get("net_contacts"),
                "world": (run / "world.txt").read_text().strip() if (run / "world.txt").exists() else None,
                "state_est_ticks": a.get("state_est_ticks"), "sqp": sqp_columns(run)})
    return row


def safe_per_run(run: Path | None) -> dict | None:
    if run is None or not (run / "arena.json").exists():
        return None
    try:
        return per_run(run)
    except Exception as e:  # an incomplete log: no metrics -> the arm's failure (plan)
        return {"run": run.name, "valid": False, "error": f"{type(e).__name__}: {e}", "rmse_3d_m": None}


# ---------------------------------------------------------------- pairing and verdicts
def pair_cell(first: dict, second: dict) -> dict:
    """first/second: {seed: row or None}. diffs where both have an RMSE; fails = first arm missing or invalid."""
    pairs, diffs, fails, second_failed = [], [], [], []
    for s in SEEDS:
        f, g = first.get(s), second.get(s)
        d = None
        if f and g and f.get("rmse_3d_m") is not None and g.get("rmse_3d_m") is not None:
            d = f["rmse_3d_m"] - g["rmse_3d_m"]
            diffs.append(d)
        if not f or not f.get("valid"):
            fails.append(s)
        if not g or not g.get("valid"):
            second_failed.append(s)
        pairs.append({"seed": s, "diff_m": d, "first": f and f.get("run"), "second": g and g.get("run")})
    return {"pairs": pairs, "diffs_m": diffs, "n": len(diffs), "fails_first_arm": fails,
            "second_failed_seeds": second_failed,
            "median_diff_m": float(np.median(diffs)) if diffs else None,
            "range_m": [float(min(diffs)), float(max(diffs))] if diffs else None,
            "negative_pairs": int(np.sum(np.array(diffs) < 0)) if diffs else 0,
            "verdict": decide(diffs, fails, DELTA_M)}


def hypothesis(name: str, cells: dict) -> dict:
    h = HYPS[name]
    v = {ref: cells[ref]["verdict"] for ref in h["refs"]}
    if any(x == "incomplete" for x in v.values()):
        overall = "incomplete"
    elif all(x in h["confirm"] for x in v.values()):
        overall = "confirmed"
    else:
        overall = "refuted"
    out = {"comparison": f"{h['first']} - {h['second']}", "refs": list(h["refs"]), "verdicts": v, "overall": overall}
    if name == "H2":
        out["claim"] = H2_CLAIMS[v["R3"]]
    return out


def collect(logs_latest=A5.A3.latest) -> dict:
    """{arm: {ref: {seed: row or None}}} for every arm, reference and seed."""
    return {arm: {ref: {s: safe_per_run(logs_latest(f"{STAGE}_{tag}_{ref}_seed{s}_*")) for s in SEEDS}
                  for ref in REFS} for arm, tag in ARMS.items()}


def evaluate_sil(rows: dict) -> dict:
    out = {"label": "SITL (Gazebo), NMPC 2027 SIL blocks; not a flight claim", "delta_m": DELTA_M,
           "hypotheses": {}, "cells": {}, "per_arm": {}}
    for name, h in HYPS.items():
        cells = {ref: pair_cell(rows[h["first"]][ref], rows[h["second"]][ref]) for ref in h["refs"]}
        out["cells"][name] = cells
        out["hypotheses"][name] = hypothesis(name, cells)
    out["H2_secondary_R3_rmse_t_lt5_m"] = {
        arm: stats([r["rmse_t_lt5_m"] for r in rows[arm]["R3"].values() if r and r.get("rmse_t_lt5_m") is not None])
        for arm in ("sqpB", "sqpA")}
    out["sil_rows_vs_b1"] = {ref: pair_cell(rows["sqpB"][ref], rows["b1"][ref]) for ref in REFS}  # descriptive
    for arm in ARMS:
        for ref in REFS:
            rr = [r for r in rows[arm][ref].values() if r]
            if not rr:
                continue
            out["per_arm"][f"{arm}_{ref}"] = {
                "n": len(rr), "valid": sum(bool(r.get("valid")) for r in rr),
                **{k: stats([r[k] for r in rr if r.get(k) is not None])
                   for k in ("rmse_3d_m", "rmse_t_lt5_m", "rmse_t_ge5_m", "cross_rms_m", "along_rms_m",
                             "max_tilt_deg", "beyond_v_valid_frac")},
                "iterations_median": stats([r["sqp"]["iterations"]["median"] for r in rr if r.get("sqp")]),
                "iter_limit_ticks": sum(r["sqp"]["nlp_status_2_iter_limit"] for r in rr if r.get("sqp")),
                "slack_active_any_frac": stats([r["sqp"]["slack_active_frac"]["any"] for r in rr if r.get("sqp")]),
                "sat_use_frac": stats([r["sqp"]["sat_use_frac"] for r in rr if r.get("sqp")]),
                "node_late_total": sum(r["sqp"]["node_late_total"] for r in rr if r.get("sqp")),
                "runs": rr}
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("what", choices=("sil", "run"))
    ap.add_argument("run", nargs="?")
    a = ap.parse_args(argv)
    HW.PC.use_point(HW.AH0.POINT)
    A5.validated_params = HW.AH0.h0_params
    HW.M.use_point(HW.AH0.POINT)
    if a.what == "run":
        print(json.dumps(per_run(Path(a.run)), indent=1, default=float))
        return 0
    res = evaluate_sil(collect())
    OUT.write_text(json.dumps(res, indent=1, default=float) + "\n")
    print(json.dumps({"hypotheses": res["hypotheses"]}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
