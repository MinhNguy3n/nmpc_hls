"""G3b (X500 HIL, 2026-12-05), ON THE KV260 with the server STOPPED: the board repeat with convergence dumps.
The 100 H2 bench records (g3b_records.json) x 5 passes (pass-major: records 0..99, then again) = 500 solves through
NmpcOverlay(download=False). Per solve it keeps the plan (25 x 3), the PL's per-iteration global best (bestfitness,
40 words, Q17.15, read back from DDR by the driver) and the PL run time. It only computes.
    sudo bash ~/x500_hil/g3b_bench.sh          -> logs/g3b_<time>.npz
"""
import json
import sys
import time

import numpy as np
from nmpc_overlay import NmpcOverlay

ov = NmpcOverlay(sys.argv[1], download=False)
recs = json.load(open(sys.argv[2]))["records"]
passes = int(sys.argv[3]) if len(sys.argv) > 3 else 5
plans, fit, thw, idx = [], [], [], []
t0 = time.time()
for p in range(passes):
    for i, r in enumerate(recs):
        res = ov.solve(np.array(r["x"]), np.array(r["xref"]).reshape(25, 12), np.array(r["u_curr"]),
                       np.array(r["warm"]).reshape(25, 3), timeout_seconds=1.0)
        plans.append(res.control_sequence)
        fit.append(res.best_fitness)
        thw.append(res.elapsed_seconds)
        idx.append((p, i))
    print(f"pass {p + 1}/{passes} done, {time.time() - t0:.1f} s", flush=True)
ov.close()
path = f"logs/g3b_{time.strftime('%Y%m%d_%H%M%S')}.npz"
np.savez_compressed(path, plans=np.array(plans), fitness=np.array(fit), t_hw=np.array(thw), idx=np.array(idx),
                    runs=np.array([r["run"] for r in recs]), ks=np.array([r["k"] for r in recs]))
print("saved", path, "solves", len(plans), "median PL ms", round(1e3 * float(np.median(thw)), 3))
