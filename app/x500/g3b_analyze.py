"""G3b (X500 HIL, handoff 2026-12-05-claude-to-claude-x500-go-option2-g3.md section 3): the board repeat with
convergence dumps, against the half C model with the PL stream. Label: bench (KV260 PL + offline C models).

  --c-side      run the half C model (--rng hw --dump) on the 100 H2 records x 5 offsets (offset c = serve process
                starting at 100 c solves x 60 750 draws, as G2), keep plans and per-iteration global best
                -> ~/nmpc_sim/logs/x500_sitl/g3b_cside.npz
  --board NPZ   the board's logs/g3b_<time>.npz (board_px4cl/g3b_bench.sh) -> the report g3b.json

Report (handoff section 3): board median rank over 500 plans among the SAME 20 float solves per record (seeds
5001-5020, from G2 / h2_bench_rank), bootstrap 95 % interval resampling records, share worse than all 20; the same for
the C side; convergence (global best per iteration normalized by the record's float median cost: median and p90 per
iteration; the iteration of the last improvement; the share of solves whose global best never improves on the
iteration-0 value); the warm-start share (first stage equal to the warm start's first stage) and, for reading it,
the share of first stages at the rate-window bound u_curr +- du_max.
READING (fixed in the handoff): board median rank <= 0.70 -> the H2 0.79 was a fluctuation (gap not confirmed);
>= 0.75 -> gap confirmed, G3a runs; in between -> report, G3a runs. Convergence curves: diagnostic, no pass rule.

    nice -n 19 /usr/bin/python3 -s app/x500/g3b_analyze.py --c-side [--jobs 8]
    /usr/bin/python3 -s app/x500/g3b_analyze.py --board ~/nmpc_sim/logs/x500_sitl/g3b_board.npz
"""

from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import arith_check as AC  # noqa: E402
import arith_check_px4cl as AP  # noqa: E402
import build_px4cl as BP  # noqa: E402
import g_rng as G  # noqa: E402

LOGS = AP.LOGS
NH, NU, K = 25, 3, 40
KW = {"point": "x500_est_h0", "clamp": "axis"}
DU_MAX = np.array([12.5, 12.5, 16.6666667])
CSIDE = LOGS / "g3b_cside.npz"


def records():
    return AP.sample_inputs(100, pattern="h0_sil_w3_*")


def c_side(jobs: int, offsets: int = 5) -> None:
    b = BP.binary(3, half=True, rng="hw", dump=True, **KW)
    if not b.exists():
        raise SystemExit(f"missing {b}: build_px4cl.py --w 3 --point x500_est_h0 --clamp axis --half --rng hw --dump")
    recs = records()
    inp = "\n".join(" ".join(repr(float(v)) for v in [0, *s["x"], *np.ravel(s["xref"]), *s["u_curr"],
                                                       *np.ravel(s["warm"])]) for s in recs) + "\n"

    def run(c):
        env = dict(os.environ, GRNG_SKIP=str(100 * c * G.SOLVE_DRAWS))
        r = subprocess.run([str(b), "serve"], input=inp, capture_output=True, text=True, env=env, check=True)
        plans = [np.array([float(v) for v in ln.split()[1:]]).reshape(NH, NU) for ln in r.stdout.splitlines()
                 if ln.startswith("u ")]
        f = [float(ln.split()[2]) for ln in r.stderr.splitlines() if ln.startswith("F ")]
        if len(plans) != len(recs) or len(f) != K * len(recs):
            raise RuntimeError(f"offset {c}: {len(plans)} plans, {len(f)} fitness values")
        return c, np.array(plans), np.array(f).reshape(len(recs), K)
    with ThreadPoolExecutor(jobs) as ex:
        res = sorted(ex.map(run, range(offsets)))
    # pass-major order, as the board: solve index = c * 100 + record
    np.savez_compressed(CSIDE, plans=np.concatenate([r[1] for r in res]), fitness=np.concatenate([r[2] for r in res]),
                        idx=np.array([(c, i) for c in range(offsets) for i in range(len(recs))]),
                        runs=np.array([s["run"] for s in recs]), ks=np.array([s["k"] for s in recs]))
    print("saved", CSIDE)


def float_sets(recs, jobs):
    flt = BP.binary(3, **KW)

    def one(s):
        base = [*s["x"], *np.ravel(s["xref"]), *s["u_curr"], *np.ravel(s["warm"])]
        J = []
        for sd in range(5001, 5021):
            u = AC.run_tool(flt, ["solve", str(sd)], base)["u"]
            J.append(AC.run_tool(flt, ["cost"], [*s["x"], *np.ravel(s["xref"]), *u])["J"][0])
        return J
    with ThreadPoolExecutor(jobs) as ex:
        return [np.array(j) for j in ex.map(one, recs)]


def summarize(plans, fitness, idx, recs, fsets, flt, jobs):
    n = len(plans)
    rec_i = idx[:, 1]

    def cost(t):
        s, u = recs[rec_i[t]], plans[t]
        return AC.run_tool(flt, ["cost"], [*s["x"], *np.ravel(s["xref"]), *np.ravel(u)])["J"][0]
    with ThreadPoolExecutor(jobs) as ex:
        jc = np.array(list(ex.map(cost, range(n))))
    ranks = np.array([(np.sum(fsets[rec_i[t]] < jc[t]) + 0.5 * np.sum(fsets[rec_i[t]] == jc[t])) / 20 for t in range(n)])
    rng = np.random.default_rng(2026)
    nrec = len(recs)
    by_rec = [np.nonzero(rec_i == r)[0] for r in range(nrec)]
    boot = []
    for _ in range(5000):
        pick = rng.integers(nrec, size=nrec)
        boot.append(np.median(np.concatenate([ranks[by_rec[r]] for r in pick])))
    fmed = np.array([np.median(fsets[r]) for r in rec_i])
    norm = fitness / fmed[:, None]
    last_impr = np.array([int(np.max(np.nonzero(np.diff(f) < 0)[0]) + 1) if np.any(np.diff(f) < 0) else 0
                          for f in fitness])
    never = float(np.mean(np.all(fitness == fitness[:, :1], axis=1)))
    warm0 = np.array([np.asarray(recs[r]["warm"]).reshape(NH, NU)[0] for r in rec_i])
    ucur = np.array([np.asarray(recs[r]["u_curr"]) for r in rec_i])
    first = plans[:, 0, :]
    eq_warm = np.all(np.abs(first - warm0) < 1e-3, axis=1)
    at_bound = np.all((np.abs(np.abs(first - ucur) - DU_MAX) < 1e-3) | (np.abs(np.abs(first) - 100) < 1e-3), axis=1)
    whole_warm = np.all(np.abs(plans - np.array([np.asarray(recs[r]["warm"]).reshape(NH, NU) for r in rec_i])) < 1e-3,
                        axis=(1, 2))
    return {
        "n_plans": int(n), "median_rank": float(np.median(ranks)),
        "median_rank_ci95_records": [float(np.percentile(boot, 2.5)), float(np.percentile(boot, 97.5))],
        "worse_than_all_20": float(np.mean(ranks == 1.0)),
        "rank_per_pass": [float(np.median(ranks[idx[:, 0] == p])) for p in sorted(set(idx[:, 0].tolist()))],
        "convergence_norm": {"median_per_iter": np.median(norm, axis=0).tolist(),
                             "p90_per_iter": np.percentile(norm, 90, axis=0).tolist()},
        "last_improvement_iter": {"median": float(np.median(last_impr)), "p10": float(np.percentile(last_impr, 10)),
                                  "p90": float(np.percentile(last_impr, 90)),
                                  "share_by_iter_10": float(np.mean(last_impr <= 10)),
                                  "share_after_30": float(np.mean(last_impr > 30))},
        "never_improves_share": never,
        "final_plan_equals_warm_start_share": float(np.mean(whole_warm)),
        "first_stage_equals_warm_first_stage_share": float(np.mean(eq_warm)),
        "first_stage_at_rate_or_box_bound_share": float(np.mean(at_bound)),
        "ranks": ranks.tolist(),
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--c-side", action="store_true")
    ap.add_argument("--board", default=None)
    ap.add_argument("--jobs", type=int, default=8)
    a = ap.parse_args(argv)
    if a.c_side:
        c_side(a.jobs)
    if not a.board:
        return 0
    recs = records()
    fsets = float_sets(recs, a.jobs)
    br = json.loads((LOGS / "h2_bench_rank.json").read_text())["records"]
    if any(abs(float(np.median(J)) - r["J_float_median"]) > 1e-9 for J, r in zip(fsets, br)):
        raise SystemExit("float reference set differs from h2_bench_rank.json")
    flt = BP.binary(3, **KW)
    out = {"label": "G3b bench: KV260 PL (overlay-px4cl) vs half C model with the PL stream; 100 H2 records x 5",
           "reading": "board median rank <= 0.70: H2 gap not confirmed; >= 0.75: confirmed (G3a runs); between: G3a runs"}
    for name, path in (("board", Path(a.board)), ("c_pl_stream", CSIDE)):
        d = np.load(path)
        if [str(x) for x in d["runs"]] != [s["run"] for s in recs] or list(d["ks"]) != [s["k"] for s in recs]:
            raise SystemExit(f"{path}: not the H2 records")
        out[name] = summarize(d["plans"], d["fitness"], d["idx"], recs, fsets, flt, a.jobs)
        if "t_hw" in d:
            out[name]["t_hw_ms_median"] = 1e3 * float(np.median(d["t_hw"]))
    m = out["board"]["median_rank"]
    out["reading_outcome"] = ("not confirmed (fluctuation)" if m <= 0.70 else "confirmed" if m >= 0.75 else "in between")
    (LOGS / "g3b.json").write_text(json.dumps(out, indent=1))
    show = {k: {kk: vv for kk, vv in v.items() if kk not in ("ranks", "convergence_norm")} if isinstance(v, dict) else v
            for k, v in out.items()}
    print(json.dumps(show, indent=1))
    for name in ("board", "c_pl_stream"):
        c = out[name]["convergence_norm"]
        print(name, "median norm best at iter 0,5,10,20,30,39:",
              [round(c["median_per_iter"][i], 3) for i in (0, 5, 10, 20, 30, 39)])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
