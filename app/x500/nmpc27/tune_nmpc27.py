"""NMPC 2027 plan Task 5: the weight selection (frozen rule, pre-registered plan + deviations log 2026-12-25).

SQP-B on R1, tuning seeds 101-103, candidates W8m, W8m-r1/2, W8m-r2, no solver regularisation in any arm (the
registered form; deviation 2026-12-26 withdraws the removal of W8m and the regularisation). A candidate is selectable only if all
three runs are valid (no supervisor stop, no net contact, no missed deadline: analyze_o2.run_ok, as the PSO's option-2
tuning). Pick the lowest median 3-D RMSE (analyze_h0.analyze, the metric of the earlier blocks); candidates within
1 cm of the best tie, and a tie goes to W8m. Writes results/tune.json; with --write-args, writes the chosen set
into specs/args/nmpc27_{B,A,Bconv}.args (replacing TBD_AFTER_TASK5). Offline only (never during a Gazebo run).

    python3 app/x500/nmpc27/tune_nmpc27.py [--write-args]
"""

from __future__ import annotations

import argparse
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

CANDIDATES = ("W8m", "W8m-rhalf", "W8m-r2")   # order = tie preference (W8m first, as pre-registered)
TAGS = {"W8m": "tune3_W8m", "W8m-rhalf": "tune3_rhalf", "W8m-r2": "tune3_r2"}   # registered form (2026-12-26)
TUNE_SEEDS = (101, 102, 103)
TIE_M = 0.01
STAGE = "nmpc27"
ARGS = HERE.parent / "sitl/specs/args"
OUT = HERE / "results/tune.json"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--write-args", action="store_true")
    a = ap.parse_args()
    PC.use_point(AH0.POINT)
    A5.validated_params = AH0.h0_params
    table = {}
    for name in CANDIDATES:
        runs = [A5.A3.latest(f"{STAGE}_{TAGS[name]}_R1_seed{s}_*") for s in TUNE_SEEDS]
        res = [AH0.analyze(r) if r else None for r in runs]
        ok = [x is not None and AO2.run_ok(x) for x in res]
        rm = [x["rmse_3d_m"] for x in res if x]
        table[name] = {"runs": [r.name if r else None for r in runs], "rmse_3d_m": rm,
                       "median_rmse_m": float(np.median(rm)) if len(rm) == 3 else None, "all_valid": all(ok),
                       "max_tilt_deg": [x["max_tilt_deg"] for x in res if x],
                       "failures": [x["supervisor"]["reasons"] for x in res if x and not AO2.run_ok(x)]}
    cand = [n for n in CANDIDATES if table[n]["all_valid"] and table[n]["median_rmse_m"] is not None]
    if not cand:
        sel = {"set": None, "outcome": "no selectable set: stop and report to the user"}
    else:
        best = min(table[n]["median_rmse_m"] for n in cand)
        tied = [n for n in cand if table[n]["median_rmse_m"] <= best + TIE_M]
        pick = min(tied, key=CANDIDATES.index)
        sel = {"set": pick, "median_rmse_m": table[pick]["median_rmse_m"], "best_median_m": best,
               "tied_within_1cm": tied}
    out = {"label": "NMPC 2027 Task 5 weight selection (SITL, R1, SQP-B, seeds 101-103)",
           "rule": "selectable = all 3 runs valid (analyze_o2.run_ok); lowest median 3-D RMSE; ties within 1 cm "
                   "to W8m; no solver regularisation (registered form, deviation 2026-12-26)", "complete": all(len(t["rmse_3d_m"]) == 3 for t in table.values()),
           "table": table, "selection": sel}
    OUT.parent.mkdir(exist_ok=True)
    OUT.write_text(json.dumps(out, indent=1, default=float))
    print(json.dumps(out, indent=1, default=float))
    if a.write_args:
        if not (out["complete"] and sel["set"]):
            print("not writing the args: the selection is incomplete or empty")
            return 1
        for f in ("nmpc27_B", "nmpc27_A", "nmpc27_Bconv"):
            p = ARGS / f"{f}.args"
            s = p.read_text()
            flag = "--sqp-weights TBD_AFTER_TASK5\n"
            if s.count(flag) != 1:
                raise SystemExit(f"{p}: the line '--sqp-weights TBD_AFTER_TASK5' not found exactly once")
            p.write_text(s.replace(flag, f"--sqp-weights {sel['set']}\n"))
            print(f"wrote --sqp-weights {sel['set']} into {p.name}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
