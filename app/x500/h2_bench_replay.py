"""H2 bench (X500 HIL, handoff 2026-12-04 section 2.H2.2): replay the H1 arithmetic check's 100 H0 records through
the board (px4cl_server.py --backend overlay on the KV260) and compare the board's plans with the float and half C
models. Label: bench (KV260 PL, overlay-px4cl; inputs from the H0 SIL records, SITL, x500_est). No closed loop.

Inputs: arith_check_px4cl.sample_inputs(100, pattern="h0_sil_w3_*") (RNG seed 2026), i.e. exactly the records of
h1_arith_check_px4cl.json, which already holds per record a half solve (PSO seed s), a float solve (seed s) and a
float solve (seed s + 1000). Their order and (run, k) are checked against that file before anything is sent.

Per record the board solves once (its PL random generator is free-running, so no seed applies and no element-wise
match with any C solve is expected). Metrics, as in the S6/H1 rule, on the board plan b:
  cost      |J_common(b) - J_common(float)|, J_common = the float binary's `cost` of a sequence (one evaluator)
  setpoint  |v_sp,0(b) - v_sp,0(float)| (m/s), the first stage's velocity setpoint
and the same against the half solve. The PSO-noise floor is float-vs-float (seed s vs s + 1000) from the H1 file.
RULE (pre-registered, unchanged from S6): the board is "within PSO noise" of the float model if, for both metrics,
the median and the p90 of board-vs-float are no larger than those of float-vs-float; otherwise "not within PSO
noise", with the numbers. Board-vs-half is reported against the same floor (the half model is the board's own
arithmetic, so it is the closer reference).
Also reported, not part of the rule:
  implementation consistency  |J_hw - J_half(b)|: the PL's own final bestfitness against the half C model's `cost`
                              of the board's plan (validate_hw_run.py check (a)); flagged above 1 % (relative)
  bounds                      max |u| (normalized; the box is +-100)
  timing                      RTT, server compute and PL run time of these solves (a few hundred: use hil_rtt.py
                              for the >= 10^4 timing run)

    /usr/bin/python3 -s app/x500/h2_bench_replay.py --host 10.42.0.29 [--port 5760] [--n 100]

--w8 (2026-12-05, handoff 2026-12-05-claude-to-claude-x500-go-n2-n1-w8.md section 4, "Bench"): the same replay
and rule on overlay-px4cl-w8: 100 records (RNG seed 2026) from C3's (c) evaluation runs (c_eval_C3_*), the W8
binaries, reference w8_arith_check_px4cl.json (arith_check_px4cl.py --w8), output w8_bench_replay.json. The server
must report model=px4cl_x500_est_h0_W8_axis (the overlay's manifest), or nothing is sent.

Consistency (2026-12-06): every record saves the board plan u, and the consistency check is scored by bench_flags.py
under rule v2 ("consistency_edge_rule": within / edge flips / flags; passes if no flag; go-rule-v2-real-link section
2). The original 1 % summary ("implementation_consistency") is kept as before.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import arith_check as AC  # noqa: E402
import arith_check_px4cl as AP  # noqa: E402
import bench_flags as BF  # noqa: E402
import build_px4cl as BP  # noqa: E402
import hil_link as HL  # noqa: E402
import px4cl_model as M  # noqa: E402

LOGS = AP.LOGS
NH, NU = 25, 3
POINT, CLAMP = "x500_est_h0", "axis"
REL_FLAG = 0.01
VARIANTS = {   # w, reference file, record pattern, output, the overlay's manifest model name, label
    "h2": (3, "h1_arith_check_px4cl.json", "h0_sil_w3_*", "h2_bench_replay.json", None,
           "bench (KV260 PL, overlay-px4cl, W3, x500_est_h0, per-axis clamp); inputs: H0 SIL records "
           "(SITL, x500_est); no closed loop"),
    "w8": (8, "w8_arith_check_px4cl.json", "c_eval_C3_*", "w8_bench_replay.json", "px4cl_x500_est_h0_W8_axis",
           "bench (KV260 PL, overlay-px4cl-w8, W8, x500_est_h0, per-axis clamp); inputs: C3's (c) evaluation "
           "records (SITL, x500_est, W8 + ref start); no closed loop"),
}


def pct(x, q) -> float:
    return float(np.percentile(np.asarray(x, float), q))


def rule(board: list[float], floor: list[float]) -> dict:
    return {"board_median": float(np.median(board)), "board_p90": pct(board, 90), "board_max": float(np.max(board)),
            "ff_median": float(np.median(floor)), "ff_p90": pct(floor, 90), "ff_max": float(np.max(floor)),
            "pass": bool(np.median(board) <= np.median(floor) and pct(board, 90) <= pct(floor, 90))}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", required=True)
    ap.add_argument("--port", type=int, default=5760)
    ap.add_argument("--n", type=int, default=100)
    ap.add_argument("--timeout", type=float, default=1.0, help="s per board solve (bench: not the 50 ms deadline)")
    ap.add_argument("--w8", action="store_true", help="the W8 bench on overlay-px4cl-w8 (see the docstring)")
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    w, ref_name, pattern, out_name, model, label = VARIANTS["w8" if a.w8 else "h2"]
    ref_file = LOGS / ref_name
    a.out = a.out or str(LOGS / out_name)
    M.use_point(POINT)
    half, flt = BP.binary(w, half=True, point=POINT, clamp=CLAMP), BP.binary(w, point=POINT, clamp=CLAMP)
    for b in (half, flt):
        if not b.exists():
            raise SystemExit(f"missing {b}: build_px4cl.py --w {w} --point {POINT} --clamp {CLAMP} [--half]")
    h1 = json.loads(ref_file.read_text())["records"]
    samples = AP.sample_inputs(100, pattern=pattern)[:a.n]      # the reference sample (a smaller --n: its first n)
    if [(s["run"], s["k"]) for s in samples] != [(r["run"], r["k"]) for r in h1[:len(samples)]]:
        raise SystemExit(f"the sampled records differ from {ref_file.name}: not the same inputs")

    box = BP.O2_SETS[w][4] if w in BP.O2_SETS else 1.2233   # the a_x/a_y box of the build's weights
    bins = BF.binaries(w, POINT, CLAMP)                      # rule v2: the bench half binary and its box-shifted copies
    rs = HL.RemoteSolver(a.host, a.port, seed=1, timeout_s=a.timeout)
    print(f"server backend {rs.backend}, model {rs.model}, config {rs.config}; {len(samples)} records", flush=True)
    if model and rs.model != model:
        rs.close()
        raise SystemExit(f"the server reports model={rs.model}, not {model}: wrong overlay (or an old server); "
                         "nothing sent")
    if rs.backend != "overlay":
        print(f"WARNING: backend {rs.backend}, not the board's overlay: this is not a board replay", flush=True)
    recs, t0 = [], time.time()
    for i, (s, r1) in enumerate(zip(samples, h1)):
        warm = np.asarray(s["warm"]).reshape(NH, NU)
        xref = np.asarray(s["xref"]).reshape(NH, 12)
        u, J_hw = rs.solve(s["x"], xref, s["u_curr"], warm)
        seq = [*s["x"], *xref.ravel(), *u.ravel()]
        jc = AC.run_tool(flt, ["cost"], seq)["J"][0]
        jh = AC.run_tool(half, ["cost"], seq)["J"][0]
        v0 = u[0] * M.U_SCALE
        p25 = M.solver_rollout(s["x"], u)[-1, 0:3]
        d = lambda tag, key, val: float(np.linalg.norm(np.subtract(val, r1[tag][key])))  # noqa: E731
        rec = {"run": s["run"], "k": s["k"], "J_hw": J_hw, "J_half_of_board": jh, "J_common": jc,
               "v0": v0.tolist(), "p25": p25.tolist(), "max_abs_u": float(np.abs(u).max()),
               "rtt_s": rs.timing[-1][0], "t_compute_s": rs.timing[-1][1], "t_hw_s": rs.timing[-1][2],
               "d_cost_bf": abs(jc - r1["float"]["J_common"]), "d_cost_bh": abs(jc - r1["half"]["J_common"]),
               "d_cost_ff": r1["d_cost_ff"],
               "d_sp_bf": d("float", "v0", v0), "d_sp_bh": d("half", "v0", v0), "d_sp_ff": r1["d_sp_ff"],
               "d_p25_bf": d("float", "p25", p25), "d_p25_ff": r1["d_p25_ff"],
               "impl_abs": abs(J_hw - jh), "impl_rel": abs(J_hw - jh) / max(abs(jh), 1e-9),
               "u": np.asarray(u).ravel().tolist(),
               "edge_rule": BF.check_plan(bins, s["x"], xref, u, J_hw, box, J_half=jh)}
        recs.append(rec)
        print(f"{i + 1}/{len(samples)} {time.time() - t0:.0f} s  J_hw {J_hw:.4f} J_half(b) {jh:.4f}  d_cost bf "
              f"{rec['d_cost_bf']:.4f} ff {rec['d_cost_ff']:.4f}  d_v0 bf {1e3 * rec['d_sp_bf']:.1f} ff "
              f"{1e3 * rec['d_sp_ff']:.1f} mm/s", flush=True)
    rs.close()
    col = lambda k: [r[k] for r in recs]  # noqa: E731
    vs_float = {"cost": rule(col("d_cost_bf"), col("d_cost_ff")), "sp": rule(col("d_sp_bf"), col("d_sp_ff"))}
    vs_half = {"cost": rule(col("d_cost_bh"), col("d_cost_ff")), "sp": rule(col("d_sp_bh"), col("d_sp_ff"))}
    flagged = [(r["run"], r["k"], r["impl_rel"]) for r in recs if r["impl_rel"] > REL_FLAG]
    def ms(k):
        v = np.asarray(col(k), float)
        v = v[np.isfinite(v)]
        return {"median_ms": 1e3 * float(np.median(v)), "max_ms": 1e3 * float(v.max())} if v.size else None
    timing = {k: ms(k) for k in ("rtt_s", "t_compute_s", "t_hw_s")}
    res = {"label": label, "weights": w,
           "server": {"host": a.host, "port": a.port, "backend": rs.backend, "model": rs.model, "config": rs.config},
           "n": len(recs), "binaries": [str(half), str(flt)], "h1_file": str(ref_file),
           "rule": "for both metrics (cost, first-stage v_sp): median and p90 of board-vs-float <= float-vs-float",
           "vs_float": vs_float, "within_pso_noise_vs_float": all(v["pass"] for v in vs_float.values()),
           "vs_half": vs_half, "within_pso_noise_vs_half": all(v["pass"] for v in vs_half.values()),
           "diagnostic_p25_vs_float": rule(col("d_p25_bf"), col("d_p25_ff")),
           "implementation_consistency": {"median_abs": float(np.median(col("impl_abs"))),
                                          "max_abs": float(np.max(col("impl_abs"))),
                                          "median_rel": float(np.median(col("impl_rel"))),
                                          "max_rel": float(np.max(col("impl_rel"))),
                                          "flag_rel": REL_FLAG, "flagged": flagged},
           "consistency_edge_rule": {**BF.summary(col("edge_rule")), "box": box},
           "max_abs_u": float(np.max(col("max_abs_u"))), "timing_these_solves": timing,
           "wall_s": time.time() - t0, "records": recs}
    Path(a.out).write_text(json.dumps(res, indent=1, default=float))
    print(json.dumps({k: res[k] for k in ("n", "server", "vs_float", "within_pso_noise_vs_float", "vs_half",
                                          "within_pso_noise_vs_half", "implementation_consistency",
                                          "consistency_edge_rule", "max_abs_u",
                                          "timing_these_solves")}, indent=1, default=float))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
