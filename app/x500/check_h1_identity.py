"""H1 (X500 HIL, 2026-12-04): exact-identity checks of the board configuration's C models. Offline, bench label.

--pair clamp (all records): disc clamp vs the hardware's per-axis clamp, float, deployed evaluator.
--pair engine_float (all records; the csim check): the board engine's evaluator (eval_multi.cpp, the costF IP's
  source) vs the deployed evaluator, float, per-axis clamp. Plain C simulation of the HLS code is float (config.hpp:
  ap_fixed/half only under __SYNTHESIS__ or HW_ARITH_CSIM), so this is what a Vitis csim of the solver computes.
--pair engine_half (the 100 sampled records of the arithmetic check, seed 2026): the same in the bit-accurate half
  model (ap_fixed<32,17> PSO, half model, Xilinx fpo library), i.e. the arithmetic the RTL implements.

Clamp: the board's model replaces the disc clamp |a_cmd,xy| <= 9.81 (a sqrt and a division) by a per-axis clamp at
+-9.81/sqrt 2 (build_px4cl.py --clamp axis). Both are meant never to bind in the validated range. Check: every solver
input logged by the H0 SIL runs (h0_sil_w3_*: x_pred, xref, u_curr, warm start) is solved by the float C model with
each clamp, same PSO seed (1 + index), and the two plans (75 values, printed by the tool with 9 significant digits)
and costs are compared for exact equality. RULE (each pair): all identical, else report the count and the largest difference.

    /usr/bin/python3 -s app/x500/check_h1_identity.py --pair clamp|engine_float|engine_half [--n N (0: all)]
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

POINT = "x500_est_h0"
PAIRS = {"clamp": ({"point": POINT}, {"point": POINT, "clamp": "axis"}),
         "engine_float": ({"point": POINT, "clamp": "axis"}, {"point": POINT, "clamp": "axis", "evaluator": "engine"}),
         "engine_half": ({"half": True, "point": POINT, "clamp": "axis"},
                         {"half": True, "point": POINT, "clamp": "axis", "evaluator": "engine"})}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--pair", required=True, choices=PAIRS)
    ap.add_argument("--n", type=int, default=None, help="records to check (0: all; default: all, engine_half 100)")
    ap.add_argument("--w", type=int, default=3, help="PX4CL_W (W8 board rebuild, 2026-12-05: --w 8)")
    a = ap.parse_args(argv)
    if a.n is None:
        a.n = 100 if a.pair == "engine_half" else 0
    disc, axis = (BP.binary(a.w, **kw) for kw in PAIRS[a.pair])
    for b in (disc, axis):
        if not b.exists():
            raise SystemExit(f"missing {b}")
    recs = AP.sample_inputs(10 ** 9 if a.n == 0 else a.n, pattern="h0_sil_w3_*")
    t0, diff, worst_u, worst_j = time.time(), [], 0.0, 0.0
    for i, s in enumerate(recs):
        base = [*s["x"], *s["xref"].ravel(), *s["u_curr"], *s["warm"].ravel()]
        rd, ra = (AC.run_tool(b, ["solve", str(1 + i)], base) for b in (disc, axis))
        if rd["u"] != ra["u"] or rd["Jrecomputed"] != ra["Jrecomputed"]:
            du = float(np.max(np.abs(np.subtract(rd["u"], ra["u"]))))
            dj = abs(rd["Jrecomputed"][0] - ra["Jrecomputed"][0])
            worst_u, worst_j = max(worst_u, du), max(worst_j, dj)
            diff.append({"run": s["run"], "k": s["k"], "max_du": du, "dJ": dj})
        if (i + 1) % (1000 if a.n == 0 else 10) == 0:
            print(f"{i + 1}/{len(recs)} {time.time() - t0:.0f} s, {len(diff)} different", flush=True)
    res = {"label": "bench (offline C models); inputs: H0 SIL solver records (SITL, x500_est)", "pair": a.pair,
           "binaries": [str(disc), str(axis)], "n": len(recs), "n_different": len(diff), "max_abs_du": worst_u,
           "max_abs_dJ": worst_j, "identical": not diff, "different": diff[:50], "wall_s": time.time() - t0}
    res["w"] = a.w
    (AP.LOGS / f"h1_identity_{a.pair}{'' if a.w == 3 else f'_w{a.w}'}.json").write_text(json.dumps(res, indent=1))
    print(json.dumps({k: v for k, v in res.items() if k != "different"}, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
