"""NMPC 2027 plan Task 5: the RTF check (deviation 2026-12-26: the standard speed is RTF 0.5).

r_c = the largest RTF in {0.5, 0.25, 0.1, 0.05} at which SQP-B-conv on R1 seed 6 has 0 late ticks (the node's own
deadline: plan arrival <= t_apply = now + 46 ms on the ROS clock; overrun-skipped ticks count as late too). Then
SQP-B on R1 seed 6 at 0.5 and at r_c: |dRMSE| <= 1 mm (3-D RMSE, analyze_h0.analyze, the tuning's metric), else stop
and report to the user. Reads the runs nmpc27_rtf<x>_{conv,sqpB}_R1_seed6_*; writes results/rtf_check.json.
Offline only (never during a Gazebo run).

    python3 app/x500/nmpc27/rtf_check.py
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import analyze_h0 as AH0  # noqa: E402
import analyze_o2 as AO2  # noqa: E402
import analyze_s5b as A5  # noqa: E402
import planner_cl as PC  # noqa: E402

RTFS = (("0p5", 0.5), ("0p25", 0.25), ("0p1", 0.1), ("0p05", 0.05))
TOL_M = 0.001
OUT = HERE / "results/rtf_check.json"


def timing(run: Path) -> dict:
    a = json.loads((run / "arena.json").read_text())
    tk = np.load(run / "ticks.npz")
    tk = tk[list(tk.keys())[0]]
    s = np.load(run / "sqp.npz")["a"]
    late = int((tk[:, 10] == 0).sum())                 # ready flag: plan arrival (sim) <= t_apply
    over = int(a["nmpc"]["overruns_skipped"])
    rate = float((tk[-1, 8] - tk[0, 8]) / (tk[-1, 6] - tk[0, 6]))
    return {"run": run.name, "world": (run / "world.txt").read_text().strip(), "realised_rtf": round(rate, 4),
            "ticks": int(a["nmpc"]["ticks"]), "solves": int(a["nmpc"]["solves"]), "late": late,
            "overruns_skipped": over, "late_total": late + over,
            "nlp_status_0": int((s[:, 3] == 0).sum()), "nlp_status_2": int((s[:, 3] == 2).sum()),
            "nlp_status_other": int(((s[:, 3] != 0) & (s[:, 3] != 2)).sum()),
            "solve_total_ms_median_p99_max_pc": [round(float(np.median(s[:, 9])) / 1e3, 3),
                                                 round(float(np.percentile(s[:, 9], 99)) / 1e3, 3),
                                                 round(float(s[:, 9].max()) / 1e3, 3)],
            "outcome": a["result"]["outcome"], "supervisor_failed": a["supervisor"]["failed"]}


def main() -> int:
    PC.use_point(AH0.POINT)
    A5.validated_params = AH0.h0_params
    steps, r_c = [], None
    for tag, rtf in RTFS:
        run = A5.A3.latest(f"nmpc27_rtf{tag}_conv_R1_seed6_*")
        if run is None:
            break
        t = timing(run)
        t["rtf"] = rtf
        steps.append(t)
        if t["late_total"] == 0 and t["outcome"] == "complete" and not t["supervisor_failed"]:
            r_c = rtf
            break
    out = {"label": "NMPC 2027 Task 5 RTF check (SITL, R1 seed 6)", "rule": __doc__.split("\n\n")[1].strip(),
           "conv_steps": steps, "r_c": r_c}
    if r_c is not None:
        tag_c = dict((v, k) for k, v in RTFS)[r_c]
        eq = {}
        for tag in ("0p5", tag_c):
            run = A5.A3.latest(f"nmpc27_rtf{tag}_sqpB_R1_seed6_*")
            res = AH0.analyze(run) if run else None
            eq[tag] = None if res is None else {"run": run.name, "rmse_3d_m": res["rmse_3d_m"],
                                               "valid": AO2.run_ok(res), **{k: v for k, v in timing(run).items()
                                                                           if k in ("world", "realised_rtf", "late_total")}}
        if eq.get("0p5") and eq.get(tag_c):
            d = eq[tag_c]["rmse_3d_m"] - eq["0p5"]["rmse_3d_m"]
            eq["d_rmse_m"] = d
            eq["pass"] = bool(abs(d) <= TOL_M and eq["0p5"]["valid"] and eq[tag_c]["valid"])
        out["equivalence"] = eq
    OUT.write_text(json.dumps(out, indent=1) + "\n")
    print(json.dumps(out, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
