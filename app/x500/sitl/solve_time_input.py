#!/usr/bin/env python3
"""go-step4-readiness 3.2: the solve time does not depend on the input, so a --dry run that solves from the fixed
hover state (no valid position on the bench) measures the same solve time as one with a real state.

Two pieces of evidence:
1. Structure (hw/hls/source/src/hls_pso.cpp, read only): the PSO runs `while (k < _pso_maxiter)` with no early exit;
   the swarm, horizon and integration loops have compile-time trip counts. The PL's work per solve is fixed.
2. Measurement on the PC (this tool): the C model of the same solver (planner_cl.Solver, the serve binary the SIL node
   and the cmodel link server run), timed per solve on three request sets, interleaved request by request so that
   drift in the PC's state affects all three alike:
     real    the committed identity slice's requests (R1 seed 6, 60 ticks of a SIL run), cycled;
     fixed   the same requests with x = the dry node's fixed hover state (node_core.cpp tick_dry: p = p_sp = p_start,
             v = a = 0; p_start of R1 = (2.0, 0.0, 1.5) ENU);
     extreme the same requests with x drawn far from the reference (position +-3 m, velocity +-2 m/s, acceleration
             +-5 m/s^2; fixed seed).
   Optional (--pl-runs): the PL run time the board measured (hil.npz column 7) in HIL-K runs, whose states vary over
   the whole flight: the spread of the real PL.
Label: SIL tooling (PC) for the C model; HIL in SITL for the PL times read from earlier runs.

    python3 solve_time_input.py [--passes 10] [--weights 8] [--point x500_est_h0] [--pl-runs GLOB] [--out JSON]
"""
from __future__ import annotations

import argparse
import glob
import json
from pathlib import Path
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parent
APP = HERE.parent
sys.path.insert(0, str(APP))
sys.path.insert(0, str(HERE))
import planner_cl as PC  # noqa: E402
from cmodel_server_check import REF, parse  # noqa: E402

P_START_R1 = np.array([2.0, 0.0, 1.5])


def stats(t_s: np.ndarray) -> dict:
    t = 1e3 * np.asarray(t_s, float)
    return {"n": int(t.size), "median_ms": float(np.median(t)), "p1_ms": float(np.percentile(t, 1)),
            "p99_ms": float(np.percentile(t, 99)), "max_ms": float(t.max()), "std_ms": float(t.std())}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--passes", type=int, default=10)
    ap.add_argument("--weights", type=int, default=8)
    ap.add_argument("--point", default="x500_est_h0")
    ap.add_argument("--pl-runs", default=None, help="glob of HIL-K run folders with hil.npz (column 7: the PL run)")
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    PC.use_point(a.point)
    reqs = [parse(str(r)) for r in np.load(REF)["req"]]
    fixed_x = np.concatenate([P_START_R1, np.zeros(6), P_START_R1])
    rng = np.random.default_rng(20261210)
    solver = PC.Solver(PC.solver_binary(a.weights), reqs[0][0])
    times = {"real": [], "fixed": [], "extreme": []}
    try:
        solver.solve(*reqs[0][1:])                                   # warm-up (first call carries the seed)
        for _ in range(a.passes):
            for _, x, xref, u, warm in reqs:
                ext = x.copy()
                ext[0:3] = xref[0, 0:3] + rng.uniform(-3, 3, 3)
                ext[3:6] = rng.uniform(-2, 2, 3)
                ext[6:9] = np.r_[rng.uniform(-5, 5, 2), 0.0]
                for kind, xx in (("real", x), ("fixed", fixed_x), ("extreme", ext)):
                    t0 = time.perf_counter()
                    solver.solve(xx, xref, u, warm)
                    times[kind].append(time.perf_counter() - t0)
    finally:
        solver.close()
    out = {"label": "SIL tooling (PC): C model solve time by input", "weights": a.weights, "point": a.point,
           "passes": a.passes, "c_model": {k: stats(np.array(v)) for k, v in times.items()}}
    med = {k: v["median_ms"] for k, v in out["c_model"].items()}
    out["c_model_median_spread_ms"] = max(med.values()) - min(med.values())
    if a.pl_runs:
        per_run, allv = {}, []
        for d in sorted(glob.glob(a.pl_runs)):
            f = Path(d) / "hil.npz"
            if not f.exists():
                continue
            h = np.load(f)["a"]
            if h.ndim == 2 and h.shape[1] > 7 and len(h):
                v = h[:, 7][np.isfinite(h[:, 7])]
                if len(v):
                    per_run[Path(d).name] = stats(v)
                    allv.append(v)
        if allv:
            out["pl_run_hilk"] = {"runs": len(per_run), "all": stats(np.concatenate(allv)), "per_run": per_run,
                                  "label": "HIL in SITL: the board's PL run time, states over whole flights"}
    print(json.dumps({k: v for k, v in out.items() if k != "pl_run_hilk"}, indent=1))
    if "pl_run_hilk" in out:
        print("PL (board, HIL-K):", json.dumps({"runs": out["pl_run_hilk"]["runs"], **out["pl_run_hilk"]["all"]}))
    if a.out:
        Path(a.out).write_text(json.dumps(out, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
