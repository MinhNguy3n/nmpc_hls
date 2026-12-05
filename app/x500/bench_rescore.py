"""Re-score a W8 bench's consistency check under the edge-flip rule (bench_flags.py; go-hil-w8-c3n section 3).
Offline: needs the board plans u. Inputs, each optional:
  --replay FILE  an h2_bench_replay.py --w8 output; its records must hold "u" (replays from 2026-12-05 evening on).
                 The original w8_bench_replay.json does not (it saved v0 and p25 only): reported as not re-scorable.
  --diag FILE    w8_flag_diag.json (the 40 repeat plans of the 4 flagged records, with u).
Label: bench diagnostic re-score (offline C models, the board's recorded plans).

    /usr/bin/python3 -s app/x500/bench_rescore.py [--replay FILE] [--diag FILE] [--out FILE]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import arith_check_px4cl as AP  # noqa: E402
import bench_flags as BF  # noqa: E402
import build_px4cl as BP  # noqa: E402
import px4cl_model as M  # noqa: E402

LOGS = AP.LOGS
W, POINT, CLAMP = 8, "x500_est_h0", "axis"
BOX = BP.O2_SETS[W][4]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--replay", nargs="*", default=[str(LOGS / "w8_bench_replay.json")])
    ap.add_argument("--diag", default=str(LOGS / "w8_flag_diag.json"))
    ap.add_argument("--out", default=str(LOGS / "w8_bench_rescore.json"))
    a = ap.parse_args(argv)
    M.use_point(POINT)
    half = BP.binary(W, half=True, point=POINT, clamp=CLAMP)
    samples = {(s["run"], s["k"]): s for s in AP.sample_inputs(100, pattern="c_eval_C3_*")}
    res = {"label": "bench diagnostic re-score (offline half C model, the board's recorded plans)", "box": BOX,
           "rule": BF.summary([])["rule"], "replays": {}, "diag": None}
    for f in a.replay:
        recs = json.loads(Path(f).read_text())["records"]
        if not all("u" in r for r in recs):
            old = sum(r["impl_rel"] > BF.REL_FLAG for r in recs)
            res["replays"][Path(f).name] = {"rescorable": False, "n": len(recs), "flags_under_1pct_rule": int(old),
                                            "note": "plans not saved in this replay: the edge conditions cannot be "
                                                    "evaluated on its records"}
            continue
        checks = []
        for r in recs:
            s = samples[(r["run"], r["k"])]
            checks.append(BF.check_plan(half, s["x"], np.asarray(s["xref"]).reshape(25, 12), r["u"], r["J_hw"], BOX))
        res["replays"][Path(f).name] = {"rescorable": True, **BF.summary(checks)}
    if a.diag and Path(a.diag).exists():
        plans = json.loads(Path(a.diag).read_text())["plans"]
        checks = []
        for p in plans:
            s = samples[(p["run"], p["k"])]
            c = BF.check_plan(half, s["x"], np.asarray(s["xref"]).reshape(25, 12), p["u"], p["J_hw"], BOX)
            checks.append({**c, "run": p["run"], "k": p["k"], "repeat": p["repeat"]})
        res["diag"] = {**BF.summary(checks), "non_ok": [c for c in checks if c["cls"] != "ok"]}
    Path(a.out).write_text(json.dumps(res, indent=1, default=float))
    print(json.dumps(res, indent=1, default=float)[:5000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
