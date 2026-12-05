"""S6 PX4CL arithmetic check (rule: S6 reply section 6, accepted 2026-11-24). OFFLINE; only when no Gazebo run and
no ARC cosim/Vivado job is running; one process, low priority. SITL inputs, mockup.

Sample: N = 100 solver inputs (x_pred, u_curr, warm start, reference window) drawn at random (RNG seed 2026) from the
solves logs of the 10 S5b W3 evaluation runs (s5b_eval_*, n_U 3). Each is solved three ways with the validation
tool's `solve <seed>` mode:
  (a) half  (bit-accurate half C model, PX4CL_CONFIG, W3), PSO seed s
  (b) float, PSO seed s
  (c) float, PSO seed s + 1000                 (the PSO-noise floor)
Metrics per input, for (a)-(b) and (b)-(c):
  cost      |J_common(a) - J_common(b)|, J_common = the FLOAT binary's `cost` of each sequence (one evaluator)
  setpoint  |v_sp,0(a) - v_sp,0(b)| (m/s): the first stage's velocity setpoint (what PX4 receives during the plan's
            first 50 ms; p_sp at t_apply is the initial state, identical in all three)
Diagnostics (not in the rule): each model's own J; |p_25(a) - p_25(b)|, the predicted position at the horizon end
(double solver-form rollout).
RULE: "within PSO noise" if, for BOTH metrics, the median and the 90th percentile of half-vs-float are no larger than
those of float-vs-float; otherwise "not within PSO noise", with the numbers.

    nice -n 19 /usr/bin/python3 -B app/x500/arith_check_px4cl.py [--n 100]

--h1 (2026-12-04, X500 HIL H1): the same rule on the board's configuration: inputs from the 10 H0 SIL runs
(h0_sil_w3_*), model point x500_est_h0, the hardware clamp (build_px4cl.py --clamp axis) in both binaries; output
h1_arith_check_px4cl.json. Build first: build_px4cl.py --w 3 --point x500_est_h0 --clamp axis [--half].

--w8 (2026-12-05, N1 W8 bench): the same three solves per record as the reference for the W8 board bench
(h2_bench_replay.py --w8): 100 records (RNG seed 2026) from C3's 10 (c) evaluation runs (c_eval_C3_*), W8,
x500_est_h0, the axis clamp; output w8_arith_check_px4cl.json.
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
sys.path.insert(0, str(HERE))
import analyze_s5b as A5  # noqa: E402
import arith_check as AC  # noqa: E402
import build_px4cl as BP  # noqa: E402
import px4cl_model as M  # noqa: E402

LOGS = A5.LOGS
W = 3
NH, NU = 25, 3


def sample_inputs(n: int, seed: int = 2026, pattern: str = "s5b_eval_*") -> list[dict]:
    rows = []
    for run in sorted(glob.glob(str(LOGS / pattern))):
        f = Path(run) / "solves.npz"
        if f.exists():
            S = A5.unpack_solves(np.load(f)["a"], NU)
            for j in range(len(S["k"])):
                rows.append({"run": Path(run).name, "k": int(S["k"][j, 0]), "x": S["x_pred"][j],
                             "u_curr": S["u_curr"][j], "warm": S["warm"][j], "xref": S["xref"][j]})
    rng = np.random.default_rng(seed)
    idx = rng.choice(len(rows), size=min(n, len(rows)), replace=False)
    return [rows[i] for i in sorted(idx)]


def stats(recs: list[dict], m: str) -> dict:
    hf = np.array([r[f"d_{m}_hf"] for r in recs])
    ff = np.array([r[f"d_{m}_ff"] for r in recs])
    return {"hf_median": float(np.median(hf)), "hf_p90": float(np.percentile(hf, 90)), "hf_max": float(hf.max()),
            "ff_median": float(np.median(ff)), "ff_p90": float(np.percentile(ff, 90)), "ff_max": float(ff.max()),
            "pass": bool(np.median(hf) <= np.median(ff) and np.percentile(hf, 90) <= np.percentile(ff, 90))}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--n", type=int, default=100)
    ap.add_argument("--out", default=None)
    ap.add_argument("--h1", action="store_true", help="H0 records, point x500_est_h0, the hardware (axis) clamp")
    ap.add_argument("--w8", action="store_true",
                    help="N1 W8 bench reference: C3's (c) evaluation records, W8, x500_est_h0, the axis clamp")
    a = ap.parse_args(argv)
    w = 8 if a.w8 else W
    if a.w8:
        M.use_point("x500_est_h0")
        kw, pattern, out = {"point": "x500_est_h0", "clamp": "axis"}, "c_eval_C3_*", "w8_arith_check_px4cl.json"
    elif a.h1:
        M.use_point("x500_est_h0")
        kw, pattern, out = {"point": "x500_est_h0", "clamp": "axis"}, "h0_sil_w3_*", "h1_arith_check_px4cl.json"
    else:
        kw, pattern, out = {}, "s5b_eval_*", "s6_arith_check_px4cl.json"
    a.out = a.out or str(LOGS / out)
    half, flt = BP.binary(w, half=True, **kw), BP.binary(w, **kw)
    for b in (half, flt):
        if not b.exists():
            raise SystemExit(f"missing {b}: build it first (build_px4cl.py --w {w} [--half] ...)")
    samples = sample_inputs(a.n, pattern=pattern)
    recs, t0 = [], time.time()
    for i, s in enumerate(samples):
        seed = 1 + i
        base = [*s["x"], *s["xref"].ravel(), *s["u_curr"], *s["warm"].ravel()]
        sol = {}
        for tag, b, sd in (("half", half, seed), ("float", flt, seed), ("float2", flt, seed + 1000)):
            r = AC.run_tool(b, ["solve", str(sd)], base)
            u = np.asarray(r["u"]).reshape(NH, NU)
            jc = AC.run_tool(flt, ["cost"], [*s["x"], *s["xref"].ravel(), *u.ravel()])["J"][0]
            sol[tag] = {"J_own": r["Jrecomputed"][0], "J_common": jc, "v0": (u[0] * M.U_SCALE).tolist(),
                        "p25": M.solver_rollout(s["x"], u)[-1, 0:3].tolist()}
        d = lambda p, q, k: float(np.linalg.norm(np.subtract(sol[p][k], sol[q][k])))  # noqa: E731
        recs.append({"run": s["run"], "k": s["k"], "seed": seed, **sol,
                     "d_cost_hf": abs(sol["half"]["J_common"] - sol["float"]["J_common"]),
                     "d_cost_ff": abs(sol["float"]["J_common"] - sol["float2"]["J_common"]),
                     "d_sp_hf": d("half", "float", "v0"), "d_sp_ff": d("float", "float2", "v0"),
                     "d_p25_hf": d("half", "float", "p25"), "d_p25_ff": d("float", "float2", "p25")})
        print(f"{i + 1}/{len(samples)} {time.time() - t0:.0f} s  d_cost hf {recs[-1]['d_cost_hf']:.3f} ff "
              f"{recs[-1]['d_cost_ff']:.3f}  d_v0 hf {recs[-1]['d_sp_hf'] * 1e3:.1f} ff {recs[-1]['d_sp_ff'] * 1e3:.1f} mm/s",
              flush=True)
    st = {m: stats(recs, m) for m in ("cost", "sp")}
    label = ("bench (offline C models); inputs from the H0 SIL records (SITL, x500_est); PX4CL point x500_est_h0, "
             "per-axis clamp" if a.h1 else
             "bench (offline C models); inputs from C3's (c) evaluation records (SITL, x500_est, W8 + ref start); "
             "PX4CL point x500_est_h0, W8, per-axis clamp" if a.w8 else A5.LABEL + "; PX4CL arithmetic check (offline)")
    res = {"label": label, "n": len(recs), "weights": w, "binaries": [str(half), str(flt)], "inputs": pattern,
           "rule": "for both metrics (cost, first-stage v_sp): median and p90 of half-vs-float <= those of float-vs-float",
           "stats": st, "within_pso_noise": all(v["pass"] for v in st.values()),
           "diagnostic_p25": stats(recs, "p25"), "wall_s": time.time() - t0, "records": recs}
    Path(a.out).write_text(json.dumps(res, indent=1, default=float))
    print(json.dumps({k: res[k] for k in ("n", "stats", "within_pso_noise", "diagnostic_p25", "wall_s")}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
