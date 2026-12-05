"""G2 (X500 HIL, handoff 2026-12-05-claude-to-claude-x500-hil-go-option2.md section 2): the swap test. OFFLINE.

The half C model (10 x 40, W3, x500_est_h0, per-axis clamp) with the PL's random stream in place of C rand()
(build_px4cl.py --rng hw: bit-identical values, consumed in the PL order, g_rng.py), on the 100 H2 bench records.
20 starting offsets per record: offset c (0..19) is one serve process starting at GRNG_SKIP = 100 c solves x 60 750
draws, so record r is solved at solve count 100 c + r since programming. Each plan's float cost (the float `cost`, as
in h2_bench_rank.py) is ranked among the SAME 20 float solves (C rand(), seeds 5001-5020), recomputed here and
checked against h2_bench_rank.json. Also the H2 bench rule (offset 0: one plan per record, as the board had).
Control (same budget, not in the handoff's rule): the half C model with C rand(), 20 seeds per record (7001 +
100 c + r), ranked the same way; it shows how far one-seed noise moves the H1 value 0.65.
DECISION RULE (handoff, fixed 2026-12-05): G2 median rank within +-0.05 of 0.79 (board) -> the generator explains the
gap; within +-0.05 of 0.65 (half, H1) -> the generator is cleared; in between -> both contribute.

    nice -n 19 /usr/bin/python3 -s app/x500/g2_swap.py [--jobs 4] [--offsets 20] [--no-control]
"""

from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import arith_check as AC  # noqa: E402
import arith_check_px4cl as AP  # noqa: E402
import build_px4cl as BP  # noqa: E402
import g_rng as G  # noqa: E402
import px4cl_model as M  # noqa: E402

LOGS = AP.LOGS
NH, NU = 25, 3
KW = {"point": "x500_est_h0", "clamp": "axis"}
BOARD_RANK, HALF_RANK, BAND = 0.79, 0.65, 0.05


def serve(binary: Path, recs: list[dict], seeds: list[int], skip: int) -> list[np.ndarray]:
    lines = []
    for s, sd in zip(recs, seeds):
        lines.append(" ".join(repr(float(v)) for v in [sd, *s["x"], *np.ravel(s["xref"]), *s["u_curr"],
                                                         *np.ravel(s["warm"])]))
    env = dict(os.environ, GRNG_SKIP=str(skip))
    out = subprocess.run([str(binary), "serve"], input="\n".join(lines) + "\n", capture_output=True, text=True,
                         env=env, check=True).stdout.splitlines()
    plans = [np.array([float(v) for v in ln.split()[1:]]).reshape(NH, NU) for ln in out if ln.startswith("u ")]
    if len(plans) != len(recs):
        raise RuntimeError(f"{binary.name}: {len(plans)} plans for {len(recs)} records")
    return plans


def rank(v, ref) -> float:
    ref = np.asarray(ref)
    return float((np.sum(ref < v) + 0.5 * np.sum(ref == v)) / len(ref))


def q(x) -> dict:
    x = np.asarray(x, float)
    return {"median": float(np.median(x)), "p10": float(np.percentile(x, 10)), "p90": float(np.percentile(x, 90)),
            "mean": float(x.mean())}


def rule(board, floor) -> dict:
    b, f = np.asarray(board), np.asarray(floor)
    return {"median": float(np.median(b)), "p90": float(np.percentile(b, 90)), "ff_median": float(np.median(f)),
            "ff_p90": float(np.percentile(f, 90)),
            "pass": bool(np.median(b) <= np.median(f) and np.percentile(b, 90) <= np.percentile(f, 90))}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--offsets", type=int, default=20)
    ap.add_argument("--no-control", action="store_true")
    ap.add_argument("--n", type=int, default=100, help="records (a smaller n only for a smoke test)")
    ap.add_argument("--out", default=str(LOGS / "g2_swap.json"))
    a = ap.parse_args(argv)
    M.use_point(KW["point"])
    half_hw, half_c = BP.binary(3, half=True, rng="hw", **KW), BP.binary(3, half=True, **KW)
    flt = BP.binary(3, **KW)
    for b in (half_hw, half_c, flt):
        if not b.exists():
            raise SystemExit(f"missing {b}")
    recs = AP.sample_inputs(100, pattern="h0_sil_w3_*")[:a.n]
    h1 = json.loads((LOGS / "h1_arith_check_px4cl.json").read_text())["records"][:a.n]
    br = json.loads((LOGS / "h2_bench_rank.json").read_text())["records"][:a.n]
    assert [(s["run"], s["k"]) for s in recs] == [(r["run"], r["k"]) for r in h1] == [(r["run"], r["k"]) for r in br]
    t0 = time.time()

    def cost(s, u):
        return AC.run_tool(flt, ["cost"], [*s["x"], *np.ravel(s["xref"]), *np.ravel(u)])["J"][0]

    # the same 20 float solves as h2_bench_rank.py (seeds 5001-5020)
    def float_set(i):
        s = recs[i]
        base = [*s["x"], *np.ravel(s["xref"]), *s["u_curr"], *np.ravel(s["warm"])]
        return [cost(s, AC.run_tool(flt, ["solve", str(sd)], base)["u"]) for sd in range(5001, 5021)]
    with ThreadPoolExecutor(a.jobs) as ex:
        fsets = list(ex.map(float_set, range(len(recs))))
    for J, r in zip(fsets, br):
        if abs(float(np.median(J)) - r["J_float_median"]) > 1e-9:
            raise SystemExit("the float reference set differs from h2_bench_rank.json")
    print(f"float reference set reproduced ({time.time() - t0:.0f} s)", flush=True)

    jobs = [("hw", c) for c in range(a.offsets)] + ([] if a.no_control else [("crand", c) for c in range(a.offsets)])

    def run(job):
        kind, c = job
        t = time.time()
        if kind == "hw":
            plans = serve(half_hw, recs, [0] * len(recs), 100 * c * G.SOLVE_DRAWS)
        else:
            plans = serve(half_c, recs, [7001 + 100 * c + r for r in range(len(recs))], 0)
        print(f"  {kind} offset {c}: {time.time() - t:.0f} s", flush=True)
        return kind, c, plans
    with ThreadPoolExecutor(a.jobs) as ex:
        results = list(ex.map(run, jobs))
    out = {"hw": {}, "crand": {}}
    for kind, c, plans in results:
        out[kind][c] = plans

    res = {"label": "G2 swap test (offline C models): half C model with the PL generator vs C rand(); ranks among "
                    "the H2 rank diagnostic's 20 float solves", "n_records": len(recs), "offsets": a.offsets,
           "decision_rule": {"board_rank": BOARD_RANK, "half_rank_h1": HALF_RANK, "band": BAND}}
    for kind in out:
        if not out[kind]:
            continue
        ranks = np.array([[rank(cost(recs[r], out[kind][c][r]), fsets[r]) for r in range(len(recs))]
                          for c in range(a.offsets)])                          # (offsets, records)
        per_offset_median = np.median(ranks, axis=1)
        d = {"rank_all": q(ranks.ravel()), "rank_median_per_offset": q(per_offset_median),
             "worse_than_all_20_frac": float(np.mean(ranks == 1.0)),
             "rank_offset0": q(ranks[0]), "worse_than_all_20_offset0": int(np.sum(ranks[0] == 1.0)),
             "per_offset_medians": per_offset_median.tolist(), "ranks": ranks.tolist()}
        jc0 = [cost(recs[r], out[kind][0][r]) for r in range(len(recs))]
        v0 = [out[kind][0][r][0] * M.U_SCALE for r in range(len(recs))]
        d["bench_rule_offset0"] = {
            "cost": rule([abs(j - h["float"]["J_common"]) for j, h in zip(jc0, h1)], [h["d_cost_ff"] for h in h1]),
            "sp": rule([float(np.linalg.norm(v - np.array(h["float"]["v0"]))) for v, h in zip(v0, h1)],
                       [h["d_sp_ff"] for h in h1])}
        res[kind] = d
    # how unusual is the board's one-plan-per-record median? bootstrap: medians of 100 ranks, one random offset per
    # record, from this arm's (offsets x records) matrix (diagnostic, not part of the decision rule)
    rng = np.random.default_rng(2026)
    for kind in ("hw", "crand"):
        if kind in res:
            R = np.array(res[kind]["ranks"])
            boot = np.median(R[rng.integers(R.shape[0], size=(20000, R.shape[1])), np.arange(R.shape[1])], axis=1)
            res[kind]["bootstrap_one_plan_median"] = {"p50": float(np.median(boot)), "p95": float(np.percentile(boot, 95)),
                                                      "p99": float(np.percentile(boot, 99)), "max": float(boot.max()),
                                                      "frac_ge_board": float(np.mean(boot >= BOARD_RANK - 1e-9))}
    m = res["hw"]["rank_all"]["median"]
    res["verdict"] = ("generator explains the gap" if abs(m - BOARD_RANK) <= BAND else
                      "generator cleared" if abs(m - HALF_RANK) <= BAND else
                      "both contribute" if HALF_RANK + BAND < m < BOARD_RANK - BAND else
                      f"outside both bands ({'below the half value' if m < HALF_RANK else 'above the board value'})")
    res["wall_s"] = time.time() - t0
    Path(a.out).write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
