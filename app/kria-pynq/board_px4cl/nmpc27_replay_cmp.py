#!/usr/bin/env python3
"""NMPC 2027 (plan Task 7, board check): compare the KV260's x500_sqp_replay output with the PC's, case by case.

    python3 nmpc27_replay_cmp.py BOARD_DIR REF_DIR OUT.json [key=value ...]

BOARD_DIR and REF_DIR hold one <case>.txt per replay case, in x500_sqp_replay's format (sqp_replay_main.cpp):
    k accepted nlp_status u0_x u0_y u0_z t_prep_us t_fb_us t_total_us sqp_iter qp_status res_stat a_ratio0 t_diag_us [cost]
The 15th column (cost) is compared when both files have it, as description only. The PC reference (SQP-B RTI W8m) is
the PC build of the same sources at default flags, whose non-timing columns are text-identical to the evaluation
build's own x500_sqp_replay (~/nmpc_sim/x500_cpp/build_jazzy_sqp) on all 11,543 requests (checked 2026-12-26).

Criteria (plan Task 7, with the user's reading fixed 2026-12-26 before any board data):
  strict: the same requests and acceptance in every case, and max |v_sp(board) - v_sp(PC)| <= 1e-6 m/s (as written);
  band:   the same requests and acceptance; NLP and QP status identical on every request; >= 97 % of requests within
          1e-6 m/s; max <= 1e-2 m/s; median <= 1e-9 m/s; and in every case the last request's difference <= 1e-6 m/s
          (no drift). The band comes from the PC rebuilt with FMA (-march=native): 98.1 % within 1e-6, max 2.05e-3.
  outcome: strict passes -> "pass"; strict fails and band passes -> "band pass" (report both, go on to the HIL smoke);
           band fails -> "fail" (stop and diagnose the board build before any HIL run).
Also reported (engineering, not H1's gate; H1's result-ready is m_tick0 -> m_ready + t_diag in the HIL node):
the board's preparation / feedback / total / diagnostics times and total + diagnostics, as median, p99 and max, over all
requests and without each case's first (cold) request, plus the count over 42 ms. key=value pairs (the CPU, the
governor, the scheduling policy) are stored as given. Needs numpy only.
"""
import json
import sys
from pathlib import Path

import numpy as np

TOL = 1e-6        # m/s, strict (plan)
BAND_FRAC, BAND_MAX, BAND_MEDIAN = 0.97, 1e-2, 1e-9   # band (user, 2026-12-26, pre-data)
GATE_MS = 42.0    # H1's solve budget, for context only


def read(path):
    a = np.loadtxt(path, ndmin=2)
    if a.shape[1] < 14:
        raise SystemExit(f"{path}: {a.shape[1]} columns, expected 14")
    return a


def stats(x):
    x = np.asarray(x, float)
    return {"n": int(x.size), "median": float(np.median(x)), "p99": float(np.percentile(x, 99)), "max": float(x.max()),
            "over_42ms": int((x > GATE_MS).sum())}


def main():
    if len(sys.argv) < 4:
        raise SystemExit(__doc__)
    board, ref, out = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
    meta = dict(kv.split("=", 1) for kv in sys.argv[4:])
    cases = sorted(p.stem for p in ref.glob("*.txt"))
    per_case, worst, rows, warm, errs, dcost = {}, 0.0, [], [], [], []
    ok, status_same, last_ok, same_all = True, True, True, True
    for c in cases:
        bp = board / f"{c}.txt"
        if not bp.exists():
            per_case[c] = {"error": "missing on the board"}
            ok = same_all = False
            continue
        b, r = read(bp), read(ref / f"{c}.txt")
        same = b.shape[0] == r.shape[0] and np.array_equal(b[:, 0], r[:, 0]) and np.array_equal(b[:, 1], r[:, 1])
        same_all &= same
        if same:
            e = np.abs(b[:, 3:6] - r[:, 3:6]).max(axis=1)
            errs.append(e)
            d, last = float(e.max()), float(e[-1])
            st = bool(np.array_equal(b[:, 2], r[:, 2]) and np.array_equal(b[:, 10], r[:, 10]))
            if b.shape[1] >= 15 and r.shape[1] >= 15:
                dcost.append(b[:, 14] - r[:, 14])
        else:
            d, last, st = float("nan"), float("nan"), False
        worst = max(worst, d) if same else worst
        status_same &= st
        last_ok &= bool(same and last <= TOL)
        case_ok = same and d <= TOL
        ok &= case_ok
        per_case[c] = {"requests": int(b.shape[0]), "same_requests_and_acceptance": bool(same),
                       "max_abs_dv_sp": d, "last_request_abs_dv_sp": last, "status_identical": st,
                       "n_over_1e-6": int((e > TOL).sum()) if same else None,
                       "rejected": int((b[:, 1] == 0).sum()), "pass_strict": bool(case_ok)}
        rows.append(b)
        warm.append(b[1:])
    A, W = np.vstack(rows), np.vstack(warm)

    def timing(M):
        return {"t_prep_ms": stats(M[:, 6] / 1e3), "t_fb_ms": stats(M[:, 7] / 1e3), "t_total_ms": stats(M[:, 8] / 1e3),
                "t_diag_ms": stats(M[:, 13] / 1e3), "t_total_plus_diag_ms": stats((M[:, 8] + M[:, 13]) / 1e3)}

    E = np.concatenate(errs) if errs else np.array([np.inf])
    frac = float(np.mean(E <= TOL))
    med = float(np.median(E))
    band = {"same_requests_and_acceptance": bool(same_all), "nlp_qp_status_identical": bool(status_same),
            "frac_within_1e-6": frac, "frac_ok": frac >= BAND_FRAC, "max_abs_dv_sp": worst, "max_ok": worst <= BAND_MAX,
            "median_abs_dv_sp": med, "median_ok": med <= BAND_MEDIAN, "last_request_within_1e-6_every_case": bool(last_ok)}
    band_pass = bool(same_all and status_same and frac >= BAND_FRAC and worst <= BAND_MAX and med <= BAND_MEDIAN and last_ok)
    outcome = "pass" if ok else ("band pass" if band_pass else "fail")
    cost = None
    if dcost:
        C = np.concatenate(dcost)
        cost = {"description_only": True, "median_abs": float(np.median(np.abs(C))), "p99_abs": float(np.percentile(np.abs(C), 99)),
                "max_abs": float(np.abs(C).max()), "median_signed_board_minus_pc": float(np.median(C))}
    res = {"check": "nmpc27 board replay (plan Task 7)", "tolerance_m_s": TOL, "cases": len(cases),
           "requests": int(A.shape[0]), "max_abs_dv_sp": worst, "pass_strict": bool(ok), "band": band,
           "pass_band": band_pass, "outcome": outcome, "cost_difference": cost, "meta": meta,
           "timing_all": timing(A), "timing_without_cold_start": timing(W),
           "nlp_status_nonzero": int((A[:, 2] != 0).sum()), "qp_status_nonzero": int((A[:, 10] != 0).sum()),
           "per_case": per_case}
    out.write_text(json.dumps(res, indent=1))
    t = res["timing_all"]
    print(f"{len(cases)} cases, {A.shape[0]} requests: max |dv_sp| = {worst:.2e} m/s; strict (1e-6): {'PASS' if ok else 'FAIL'}")
    print(f"  band: within 1e-6 {100*frac:.2f} % (>= 97), max {worst:.2e} (<= 1e-2), median {med:.1e} (<= 1e-9), "
          f"status identical {status_same}, last request <= 1e-6 in every case {last_ok}: {'PASS' if band_pass else 'FAIL'}")
    print(f"  OUTCOME: {outcome}" + {"pass": "", "band pass": " (report both; go on to the HIL smoke)",
                                      "fail": " (STOP: diagnose the board build before any HIL run)"}[outcome])
    if cost:
        print(f"  cost board - PC (description only): median |d| {cost['median_abs']:.2e}, max |d| {cost['max_abs']:.2e}")
    for k in ("t_prep_ms", "t_fb_ms", "t_total_ms", "t_diag_ms", "t_total_plus_diag_ms"):
        s = t[k]
        print(f"  {k:22s} median {s['median']:7.3f}  p99 {s['p99']:7.3f}  max {s['max']:7.3f}  > 42 ms: {s['over_42ms']}")
    print(f"written {out}")
    return {"pass": 0, "band pass": 0, "fail": 1}[outcome]


if __name__ == "__main__":
    sys.exit(main())
