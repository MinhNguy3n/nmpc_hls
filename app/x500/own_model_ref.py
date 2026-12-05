"""Own-model reference point (STOP S3 review, "before S5", item 3). DIAGNOSTIC, NOT A COMPARISON.
Offline: the 12-state solver (float C model, 10 x 40, serve mode) in closed loop on ITS OWN MODEL (quadrotor.py, RK4,
Ts = 0.05) as the plant: no PX4, no Gazebo, no delay, no estimator. R1 and R2, seeds 1-5, the full 40 s, from rest at
the reference's start point. Each step applies the plan's first control (as the board loop does), warm start =
the shifted plan. Reported per run: 3-D RMSE, along/cross-track RMS, max error, max tilt, the share of applied controls
with a rotor thrust outside [0, f_max].
Label: offline diagnostic; mockup constants; float solver surrogate.

    nice -n 19 /usr/bin/python3 -B app/x500/own_model_ref.py [--out FILE]
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "kria-pynq"))
import planner as PL  # noqa: E402
import quadrotor as Q  # noqa: E402
import references as REF  # noqa: E402

LOGS = Path.home() / "nmpc_sim/logs/x500_sitl"


def run(ref: str, seed: int) -> dict:
    s = PL.Solver(PL.solver_binary("float"), seed)
    seq = PL.PlanSequencer()
    r0 = REF.ref_at(ref, 0.0)
    x = np.zeros(12)
    x[0:3] = r0.p
    x[5] = r0.yaw
    e3, al, cr, tilt, infeas = [], [], [], [], []
    n = int(round(REF.DURATION / PL.TS))
    try:
        for k in range(n):
            t = k * PL.TS
            xref = REF.solver_xref(ref, t, PL.NH, PL.TS)
            u, J = s.solve(x, xref, seq.u_curr, seq.warm)
            seq.update(u)
            w = PL.rotor_thrusts(u[:1])
            infeas.append(bool(np.any((w < 0) | (w > PL.F_MAX))))
            x = Q.quadrotor_step(x, u[0], PL.TS, method="rk4")
            e = REF.path_errors(ref, t + PL.TS, x[0:3])
            e3.append(e["e3d"]); al.append(e["along"]); cr.append(e["cross"])
            tilt.append(math.degrees(math.acos(max(-1, min(1, math.cos(x[3]) * math.cos(x[4]))))))
    finally:
        s.close()
    e3, al, cr = np.array(e3), np.array(al), np.array(cr)
    return {"ref": ref, "seed": seed, "rmse_3d_m": float(np.sqrt(np.mean(e3 ** 2))),
            "along_rms_m": float(np.sqrt(np.mean(al ** 2))), "cross_rms_m": float(np.sqrt(np.mean(cr ** 2))),
            "max_error_m": float(e3.max()), "max_tilt_deg": float(max(tilt)),
            "applied_infeasible_share": float(np.mean(infeas))}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=str(LOGS / "s3_own_model_reference.json"))
    a = ap.parse_args(argv)
    rows = []
    for ref in REF.NAMES:
        for seed in (1, 2, 3, 4, 5):
            r = run(ref, seed)
            rows.append(r)
            print(json.dumps({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()}), flush=True)
    summ = {ref: {"rmse_3d_m": [r["rmse_3d_m"] for r in rows if r["ref"] == ref],
                  "median_rmse_m": float(np.median([r["rmse_3d_m"] for r in rows if r["ref"] == ref]))}
            for ref in REF.NAMES}
    Path(a.out).write_text(json.dumps({"label": "offline DIAGNOSTIC (not a comparison): solver in closed loop on its "
                                                "own model; mockup constants; float solver surrogate",
                                       "runs": rows, "summary": summ}, indent=1))
    print(json.dumps(summ, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
