"""W8 bench diagnostic (2026-12-05; NOT part of the pre-registered rule): the records that w8_bench_replay.json
flags in the implementation-consistency check (|J_hw - J_half(board plan)| > 1 %). On those records the PL's own
final fitness J_hw is small (~0.2-0.7) while the half C model's `cost` of the returned plan is ~9 507, the a_x/a_y
box penalty (W8: the 8 deg box, 0.9749 per axis); the half C model is consistent with itself on all 100 records
(its own solve's J against `cost` of its own plan). Question: an epsilon-level flip at the box's step penalty
(the plan sits on the box edge, and the PL and the C model land on different sides) or a mismatch between the plan
and the fitness the PL reports?

Board part (the user's server on overlay-px4cl-w8): each flagged input is solved --repeat times; the full plan u
and J_hw are saved. Offline part, per board plan: `cost` in
  half_deployed  the half C model with the deployed evaluator (the consistency check's reference)
  half_engine    the half C model with the board engine's evaluator (eval_multi.cpp, the costF IP's source)
  float          the float C model (deployed evaluator)
  half_inward    half_deployed of the plan scaled by (1 - 1e-3) (moves the plan off the box edge)
and the largest |a_x|, |a_y| of the plan's double rollout against the box.
Reading, fixed before the run: "edge flip" if every flagged board plan has half_inward within 1 % of J_hw (or
below it) and a rollout |a| within 1 % of the box; otherwise "not explained by the box edge", with the numbers.
Label: bench diagnostic (KV260 PL, overlay-px4cl-w8; inputs from C3's (c) SITL records; offline C models).

    /usr/bin/python3 -s app/x500/w8_flag_diag.py --host 10.42.0.29 [--repeat 10]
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
import build_px4cl as BP  # noqa: E402
import hil_link as HL  # noqa: E402
import px4cl_model as M  # noqa: E402

LOGS = AP.LOGS
POINT, CLAMP, W, BOX = "x500_est_h0", "axis", 8, 0.9749
MODEL = "px4cl_x500_est_h0_W8_axis"
NH, NU = 25, 3


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", required=True)
    ap.add_argument("--port", type=int, default=5760)
    ap.add_argument("--repeat", type=int, default=10)
    ap.add_argument("--out", default=str(LOGS / "w8_flag_diag.json"))
    a = ap.parse_args(argv)
    M.use_point(POINT)
    bins = {"half_deployed": BP.binary(W, half=True, point=POINT, clamp=CLAMP),
            "half_engine": BP.binary(W, half=True, point=POINT, clamp=CLAMP, evaluator="engine"),
            "float": BP.binary(W, point=POINT, clamp=CLAMP)}
    bench = json.loads((LOGS / "w8_bench_replay.json").read_text())
    flagged = {(r, k) for r, k, _ in bench["implementation_consistency"]["flagged"]}
    samples = [s for s in AP.sample_inputs(100, pattern="c_eval_C3_*") if (s["run"], s["k"]) in flagged]
    assert len(samples) == len(flagged), "flagged records not found in the W8 sample"

    rs = HL.RemoteSolver(a.host, a.port, seed=1, timeout_s=1.0)
    if rs.model != MODEL:
        rs.close()
        raise SystemExit(f"the server reports model={rs.model}, not {MODEL}: nothing sent")
    plans = []
    for s in samples:
        xref = np.asarray(s["xref"]).reshape(NH, 12)
        warm = np.asarray(s["warm"]).reshape(NH, NU)
        for j in range(a.repeat):
            u, J_hw = rs.solve(s["x"], xref, s["u_curr"], warm)
            plans.append((s, j, np.asarray(u).reshape(NH, NU), float(J_hw)))
    rs.close()

    recs = []
    for s, j, u, J_hw in plans:
        xref = np.asarray(s["xref"]).reshape(NH, 12)
        seq = lambda uu: [*s["x"], *xref.ravel(), *uu.ravel()]  # noqa: E731
        J = {t: AC.run_tool(b, ["cost"], seq(u))["J"][0] for t, b in bins.items()}
        J["half_inward"] = AC.run_tool(bins["half_deployed"], ["cost"], seq(u * (1 - 1e-3)))["J"][0]
        roll = M.solver_rollout(s["x"], u)
        a_max = float(np.abs(roll[:, 6:8]).max())
        rel = abs(J_hw - J["half_deployed"]) / max(abs(J["half_deployed"]), 1e-9)
        recs.append({"run": s["run"], "k": s["k"], "repeat": j, "J_hw": J_hw, **{f"J_{t}": v for t, v in J.items()},
                     "impl_rel": rel, "flagged": rel > 0.01, "max_abs_u": float(np.abs(u).max()),
                     "rollout_max_abs_axy": a_max, "axy_over_box": a_max / BOX, "u": u.ravel().tolist()})
        print(f"{s['run'][7:22]} k {s['k']} #{j}: J_hw {J_hw:.4f}  half {J['half_deployed']:.4f} engine "
              f"{J['half_engine']:.4f} float {J['float']:.4f} inward {J['half_inward']:.4f}  |a|max/box "
              f"{a_max / BOX:.5f}  max|u| {np.abs(u).max():.2f}", flush=True)
    fl = [r for r in recs if r["flagged"]]
    edge = bool(fl) and all((r["J_half_inward"] <= 1.01 * r["J_hw"] or
                             abs(r["J_half_inward"] - r["J_hw"]) <= 0.01 * abs(r["J_hw"]))
                            and abs(r["axy_over_box"] - 1) <= 0.01 for r in fl)
    res = {"label": "bench diagnostic (not the rule): KV260 PL, overlay-px4cl-w8; inputs from C3's (c) SITL records; "
                    "offline C models",
           "server": {"host": a.host, "model": rs.model, "backend": rs.backend},
           "records": len(samples), "repeat": a.repeat, "solves": len(recs), "flagged": len(fl),
           "engine_equals_deployed_on_all": all(r["J_half_engine"] == r["J_half_deployed"] for r in recs),
           "reading": ("edge flip" if edge else "no flagged plan in the repeats" if not fl
                       else "not explained by the box edge"),
           "plans": recs}
    Path(a.out).write_text(json.dumps(res, indent=1))
    print(json.dumps({k: v for k, v in res.items() if k != "plans"}, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
