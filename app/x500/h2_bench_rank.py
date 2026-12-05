"""H2 bench diagnostic (2026-12-05; NOT part of the pre-registered rule, which h2_bench_replay.py applied): where
does the board's plan cost fall among N float C-model solves of the same input? Per record of
h2_bench_replay.json: J_common(board) (float `cost`, already stored) against J_common of N float solves (PSO seeds
5001..5000+N). Reports the rank percentile (0 = better than all, 1 = worse than all; ties count half), the signed
difference to the float median, and the same for the half model's own solve from h1_arith_check_px4cl.json as a
reference. Label: bench diagnostic (offline C models + the board's recorded plans).
    /usr/bin/python3 -s app/x500/h2_bench_rank.py [--seeds 20]
--w8 (2026-12-05): the same on the W8 bench (w8_bench_replay.json, w8_arith_check_px4cl.json, C3's (c) records, the
W8 float binary); output w8_bench_rank.json. Expected board rank 0.65 +- 0.05 (G3b), stated before the run.
"""
from __future__ import annotations
import argparse, json, sys, time
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import arith_check as AC  # noqa: E402
import arith_check_px4cl as AP  # noqa: E402
import build_px4cl as BP  # noqa: E402

LOGS = AP.LOGS


def rank(v, ref):
    ref = np.asarray(ref)
    return float((np.sum(ref < v) + 0.5 * np.sum(ref == v)) / len(ref))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--w8", action="store_true", help="the W8 bench (see the docstring)")
    a = ap.parse_args(argv)
    w, pre, ref, pattern = (8, "w8", "w8_arith_check_px4cl.json", "c_eval_C3_*") if a.w8 else \
        (3, "h2", "h1_arith_check_px4cl.json", "h0_sil_w3_*")
    bench = json.loads((LOGS / f"{pre}_bench_replay.json").read_text())["records"]
    h1 = json.loads((LOGS / ref).read_text())["records"]
    flt = BP.binary(w, point="x500_est_h0", clamp="axis")
    samples = AP.sample_inputs(100, pattern=pattern)[:len(bench)]
    out, t0 = [], time.time()
    for s, b, h in zip(samples, bench, h1):
        assert (s["run"], s["k"]) == (b["run"], b["k"]) == (h["run"], h["k"])
        base = [*s["x"], *np.ravel(s["xref"]), *s["u_curr"], *np.ravel(s["warm"])]
        J = []
        for sd in range(5001, 5001 + a.seeds):
            u = AC.run_tool(flt, ["solve", str(sd)], base)["u"]
            J.append(AC.run_tool(flt, ["cost"], [*s["x"], *np.ravel(s["xref"]), *u])["J"][0])
        med = float(np.median(J))
        out.append({"run": s["run"], "k": s["k"], "J_float_median": med, "J_float_min": float(min(J)),
                    "board_rank": rank(b["J_common"], J), "half_rank": rank(h["half"]["J_common"], J),
                    "board_minus_median": b["J_common"] - med, "half_minus_median": h["half"]["J_common"] - med})
    col = lambda k: np.array([r[k] for r in out])  # noqa: E731
    q = lambda x: {"median": float(np.median(x)), "p10": float(np.percentile(x, 10)), "p90": float(np.percentile(x, 90)),  # noqa: E731
                   "mean": float(np.mean(x))}
    res = {"label": "bench diagnostic (not the pre-registered rule): board plan cost ranked among float C solves",
           "n": len(out), "weights": w, "float_seeds": a.seeds,
           "expected_board_rank": "0.65 +- 0.05 (G3b)" if a.w8 else None,
           "board_rank": q(col("board_rank")), "half_rank": q(col("half_rank")),
           "board_worse_than_all_float": int(np.sum(col("board_rank") == 1.0)),
           "half_worse_than_all_float": int(np.sum(col("half_rank") == 1.0)),
           "board_minus_float_median": q(col("board_minus_median")),
           "half_minus_float_median": q(col("half_minus_median")),
           "wall_s": time.time() - t0, "records": out}
    (LOGS / f"{pre}_bench_rank.json").write_text(json.dumps(res, indent=1))
    print(json.dumps({k: v for k, v in res.items() if k != "records"}, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
