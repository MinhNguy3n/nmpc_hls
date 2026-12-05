"""S3 arithmetic check (STOP S2 review, decision 1): is the float surrogate's solution within PSO noise of the
bit-accurate half C model? OFFLINE; never during a Gazebo run; one process, low priority. SITL inputs, mockup.

Sample: N solver inputs (state x_pred, u_curr, warm start, reference window) drawn at random (fixed RNG seed) from the
S3 evaluation runs' solves logs. Each is solved three ways with the validation tool's `solve <seed>` mode (srand(seed)
once, one solve):
  (a) half  (bit-accurate board arithmetic), PSO seed s
  (b) float, PSO seed s
  (c) float, PSO seed s + 1000                 (the PSO-noise floor)
Metrics per sample, for (a)-(b) and (b)-(c):
  cost      |J_common(a) - J_common(b)|, J_common = the FLOAT binary's `cost` of each sequence (one evaluator for all)
  setpoint  |p(a) - p(b)|, p = the plan position at t_apply + frozen lead (planner.rollout of the sequence from x_pred,
            double), i.e. the setpoint PX4 would receive at the start of the plan's validity
Also reported: each model's own recomputed J.
RULE (pre-registered in the S3 reply before the run): the arithmetic is "within PSO noise" if, for BOTH metrics, the
median and the 90th percentile of the half-vs-float differences are no larger than those of float-vs-float.

    nice -n 19 /usr/bin/python3 -B app/x500/arith_check.py --lead-steps L [--n 100] [--out FILE]
"""

from __future__ import annotations

import argparse
import glob
import json
from pathlib import Path
import subprocess
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_s3 as A3  # noqa: E402
import planner as PL  # noqa: E402

LOGS = Path.home() / "nmpc_sim/logs/x500_sitl"


def run_tool(binary: Path, args: list[str], values) -> dict:
    r = subprocess.run([str(binary), *args], input=" ".join(f"{v:.9g}" for v in values), capture_output=True,
                       text=True, check=True)
    out = {}
    for ln in r.stdout.splitlines():
        k, *v = ln.split() or [""]
        if k in ("J", "Jrecomputed", "u"):
            out[k] = [float(x) for x in v]
    return out


def sample_inputs(n: int, seed: int = 2026) -> list[dict]:
    rows = []
    for run in sorted(glob.glob(str(LOGS / "s3_eval_*"))):
        f = Path(run) / "solves.npz"
        if f.exists():
            S = A3.unpack_solves(np.load(f)["a"])
            for j in range(len(S["k"])):
                rows.append({"run": Path(run).name, "k": int(S["k"][j, 0]), "x": S["x_pred"][j], "u_curr": S["u_curr"][j],
                             "warm": S["warm"][j], "xref": S["xref"][j]})
    rng = np.random.default_rng(seed)
    idx = rng.choice(len(rows), size=min(n, len(rows)), replace=False)
    return [rows[i] for i in sorted(idx)]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--lead-steps", type=int, required=True)
    ap.add_argument("--n", type=int, default=100)
    ap.add_argument("--out", default=str(LOGS / "s3_arith_check.json"))
    a = ap.parse_args(argv)
    half, flt = PL.solver_binary("half"), PL.solver_binary("float")
    samples = sample_inputs(a.n)
    lead = a.lead_steps * PL.TS
    recs = []
    t0 = time.time()
    for i, s in enumerate(samples):
        seed = 1 + i
        base = [*s["x"], *s["xref"].ravel(), *s["u_curr"], *s["warm"].ravel()]
        sol = {}
        for tag, b, sd in (("half", half, seed), ("float", flt, seed), ("float2", flt, seed + 1000)):
            r = run_tool(b, ["solve", str(sd)], base)
            u = np.asarray(r["u"]).reshape(PL.NH, 4)
            jc = run_tool(flt, ["cost"], [*s["x"], *s["xref"].ravel(), *u.ravel()])["J"][0]
            p = PL.Plan(0, 0.0, PL.rollout(s["x"], u), u, 0.0).setpoint(lead)[0]
            sol[tag] = {"J_own": r["Jrecomputed"][0], "J_common": jc, "p": p.tolist()}
        recs.append({"run": s["run"], "k": s["k"], "seed": seed, **sol,
                     "d_cost_hf": abs(sol["half"]["J_common"] - sol["float"]["J_common"]),
                     "d_cost_ff": abs(sol["float"]["J_common"] - sol["float2"]["J_common"]),
                     "d_sp_hf": float(np.linalg.norm(np.subtract(sol["half"]["p"], sol["float"]["p"]))),
                     "d_sp_ff": float(np.linalg.norm(np.subtract(sol["float"]["p"], sol["float2"]["p"])))})
        print(f"{i + 1}/{len(samples)} {time.time() - t0:.0f} s  d_cost hf {recs[-1]['d_cost_hf']:.3f} ff "
              f"{recs[-1]['d_cost_ff']:.3f}  d_sp hf {recs[-1]['d_sp_hf'] * 1e3:.1f} ff {recs[-1]['d_sp_ff'] * 1e3:.1f} mm",
              flush=True)
    stats = {}
    for m in ("cost", "sp"):
        hf = np.array([r[f"d_{m}_hf"] for r in recs])
        ff = np.array([r[f"d_{m}_ff"] for r in recs])
        stats[m] = {"hf_median": float(np.median(hf)), "hf_p90": float(np.percentile(hf, 90)),
                    "ff_median": float(np.median(ff)), "ff_p90": float(np.percentile(ff, 90)),
                    "pass": bool(np.median(hf) <= np.median(ff) and np.percentile(hf, 90) <= np.percentile(ff, 90))}
    res = {"label": A3.LABEL + "; arithmetic check (offline)", "n": len(recs), "lead_steps": a.lead_steps,
           "rule": "for both metrics: median and p90 of half-vs-float <= those of float-vs-float",
           "stats": stats, "within_pso_noise": all(v["pass"] for v in stats.values()),
           "wall_s": time.time() - t0, "records": recs}
    Path(a.out).write_text(json.dumps(res, indent=1, default=float))
    print(json.dumps({k: res[k] for k in ("n", "stats", "within_pso_noise", "wall_s")}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
