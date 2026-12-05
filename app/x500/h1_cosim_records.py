"""H1 (X500 HIL, 2026-12-04): records for the PX4CL evaluator testbench (hw/hls/px4cl_engine/tb_px4cl_eval.cpp).

Four solver inputs logged by the H0 SIL runs: three spread over the arithmetic check's 100-record sample (seed 2026;
indices 0, 50, 99) and the record where the half plan sat on the tilt box edge (h0_sil_w3_R1_seed1_20261204_145024,
k 695; h1_arith_check_px4cl.json). Per record, S = 10 particles:
  call 0: particle 0 = the plan the SIL solver chose (useq), 1 = the warm start, 2..9 = the warm start plus Gaussian
          noise (sigma 15 normalized units, RNG seed 7 + record), clipped to +-100;
  call 1: particle 0 keeps its call-0 controls (equal cost: the strict compare must retain), particles 1..S-1 take the
          call-0 controls of the next one in the cycle 1 -> 2 -> ... -> S-1 -> 1 (some update, some retain).
Writes hw/hls/px4cl_engine/cosim/records.txt (one line per record) and records.json (provenance).

    /usr/bin/python3 -s app/x500/h1_cosim_records.py
"""

from __future__ import annotations

import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_s5b as A5  # noqa: E402
import arith_check_px4cl as AP  # noqa: E402

S, NH, NU, NX = 10, 25, 3, 12
OUT = HERE.parents[1] / "hw/hls/px4cl_engine/cosim"
EDGE = ("h0_sil_w3_R1_seed1_20261204_145024", 695)


def records() -> list[dict]:
    sample = AP.sample_inputs(100, pattern="h0_sil_w3_*")
    picks = [sample[i] for i in (0, 50, 99)]
    sol = A5.unpack_solves(np.load(AP.LOGS / EDGE[0] / "solves.npz")["a"], NU)
    j = int(np.where(sol["k"][:, 0] == EDGE[1])[0][0])
    picks.append({"run": EDGE[0], "k": EDGE[1], "x": sol["x_pred"][j], "u_curr": sol["u_curr"][j],
                  "warm": sol["warm"][j], "xref": sol["xref"][j]})
    out = []
    for r, s in enumerate(picks):
        so = A5.unpack_solves(np.load(AP.LOGS / s["run"] / "solves.npz")["a"], NU)
        i = int(np.where(so["k"][:, 0] == s["k"])[0][0])
        warm = np.asarray(s["warm"]).reshape(NH, NU)
        rng = np.random.default_rng(7 + r)
        c0 = [so["useq"][i], warm] + [np.clip(warm + rng.normal(0, 15, warm.shape), -100, 100) for _ in range(S - 2)]
        c1 = [c0[0]] + [c0[1 + (p % (S - 1))] for p in range(1, S)]
        out.append({"run": s["run"], "k": s["k"], "x": np.asarray(s["x"]), "xref": np.asarray(s["xref"]).reshape(NH, NX),
                    "c0": np.array(c0), "c1": np.array(c1)})
    return out


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    recs = records()
    with open(OUT / "records.txt", "w") as f:
        for r in recs:
            vals = [*r["x"], *r["xref"].ravel(), *r["c0"].ravel(), *r["c1"].ravel()]
            f.write(" ".join(repr(float(v)) for v in vals) + "\n")
    (OUT / "records.json").write_text(json.dumps(
        {"label": "bench inputs from the H0 SIL records (SITL, x500_est)", "n": len(recs),
         "records": [{"run": r["run"], "k": r["k"]} for r in recs], "values_per_record": NX + NX * NH + 2 * S * NH * NU},
        indent=1))
    print(OUT / "records.txt", len(recs), "records")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
