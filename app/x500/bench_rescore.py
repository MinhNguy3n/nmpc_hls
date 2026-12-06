"""Re-score saved board plans under consistency rule v2 (bench_flags.py; go-rule-v2-real-link section 2.3). Offline:
needs the board plans u. Sets (all W8, x500_est_h0, axis clamp):
  hil     the HIL W8 + C3N block's same-input ticks: 200 per seed-6 run (R1, R2), the same RNG-2026 sample as
          analyze_hil_w8.py; J_pl = the PL's J logged in solves.npz, the plan = the applied useq
  replay  w8_bench_replay_r2.json (100 records; plans saved). The first replay (w8_bench_replay.json) saved no plans
          and is reported as not re-scorable.
  diag    w8_flag_diag.json (the 40 repeat plans of the first replay's 4 flagged records)
Reading (fixed in the handoff): 0 flags everywhere = "consistent under v2"; otherwise each flag is reported with J_pl,
J_half, dJ in LSB, its |a|/box per stage and J under both box shifts. Label: bench (offline C models, recorded plans).

    /usr/bin/python3 -s app/x500/bench_rescore.py [--out FILE]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_s5b as A5  # noqa: E402
import arith_check_px4cl as AP  # noqa: E402
import bench_flags as BF  # noqa: E402
import build_px4cl as BP  # noqa: E402
import px4cl_model as M  # noqa: E402

LOGS = AP.LOGS
W, POINT, CLAMP = 8, "x500_est_h0", "axis"
BOX = BP.O2_SETS[W][4]
NH, NU = 25, 3


def hil_ticks(run: Path, n: int = 200) -> list[tuple]:
    S = A5.unpack_solves(np.load(run / "solves.npz")["a"], NU)
    rng = np.random.default_rng(2026)                     # analyze_hil_w8.same_inputs' sample
    idx = sorted(rng.choice(len(S["k"]), size=min(n, len(S["k"])), replace=False))
    return [(int(S["k"][j, 0]), S["x_pred"][j], S["xref"][j], S["useq"][j], float(S["J"][j, 0])) for j in idx]


def block(name: str, checks: list[dict]) -> dict:
    return {**BF.summary(checks), "non_ok": [c for c in checks if c["cls"] != "ok"]}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=str(LOGS / "v2_rescore.json"))
    a = ap.parse_args(argv)
    if BF.K_LSB is None:
        raise SystemExit("bench_flags.K_LSB is not set: fix k from the cosims first (v2_floor.py)")
    M.use_point(POINT)
    bins = BF.binaries(W, POINT, CLAMP)
    for b in bins.values():
        if not b.exists():
            raise SystemExit(f"missing {b}: build_px4cl.py --w 8 --point {POINT} --clamp {CLAMP} --half [--box-scale s]")
    res = {"label": "bench re-score under consistency rule v2 (offline half C models, the board's recorded plans)",
           "k_lsb": BF.K_LSB, "box": BOX, "sets": {}}
    for ref in ("R1", "R2"):
        run = A5.A3.latest(f"hilw8_c3n_{ref}_seed6_*")
        checks = [{**BF.check_plan(bins, x, xref, u, J, BOX), "k": k} for k, x, xref, u, J in hil_ticks(run)]
        res["sets"][f"hil_{ref}_seed6"] = {"run": run.name, **block(ref, checks)}
    samples = {(s["run"], s["k"]): s for s in AP.sample_inputs(100, pattern="c_eval_C3_*")}
    for f in ("w8_bench_replay.json", "w8_bench_replay_r2.json"):
        recs = json.loads((LOGS / f).read_text())["records"]
        if not all("u" in r for r in recs):
            res["sets"][f] = {"rescorable": False, "n": len(recs), "note": "plans not saved in this replay"}
            continue
        checks = []
        for r in recs:
            s = samples[(r["run"], r["k"])]
            checks.append({**BF.check_plan(bins, s["x"], np.asarray(s["xref"]).reshape(NH, 12), r["u"], r["J_hw"], BOX),
                           "run": r["run"], "k": r["k"]})
        res["sets"][f] = block(f, checks)
    plans = json.loads((LOGS / "w8_flag_diag.json").read_text())["plans"]
    checks = []
    for p in plans:
        s = samples[(p["run"], p["k"])]
        checks.append({**BF.check_plan(bins, s["x"], np.asarray(s["xref"]).reshape(NH, 12), p["u"], p["J_hw"], BOX),
                       "run": p["run"], "k": p["k"], "repeat": p["repeat"]})
    res["sets"]["w8_flag_diag.json"] = block("diag", checks)
    flags = sum(v.get("flags", 0) for v in res["sets"].values())
    res["reading"] = "consistent under v2" if flags == 0 else f"{flags} flags remain (reported per set)"
    Path(a.out).write_text(json.dumps(res, indent=1, default=float))
    for n, v in res["sets"].items():
        print(n, {k: v.get(k) for k in ("n", "within", "edge_flips", "edge_flip_stages", "flags", "pass",
                                         "max_abs_d_lsb_within", "rescorable")})
    print(res["reading"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
