"""H2 diagnostic (2026-12-05), ON THE KV260 with the server STOPPED: the PX4CL overlay returned all-zero plans and
costs. This runs a few solves with the driver's buffers but fills the outputs with SENTINELS instead of zeros, and
dumps raw words, so we can tell "the FSM never wrote to DDR" (sentinels survive) from "it wrote zeros" (local
memories empty). It also reads back the argument registers and the FSM state. It only computes.
    sudo bash ~/x500_hil/diag_px4cl.sh
"""
import json
import sys
import time

import numpy as np
from nmpc_overlay import NmpcOverlay, AP_CTRL, AP_RETURN, AP_DEBUG_STATE, encode_fixed, ARGUMENT_REGISTERS

ov = NmpcOverlay(sys.argv[1], download=False)
rec = json.load(open(sys.argv[2])) if len(sys.argv) > 2 else None
B = ov._buffers
out = {"model": ov.model, "solver": ov.solver,
       "phys": {k: int(b.physical_address) for k, b in B.items()},
       "regs": {k: ov.arguments.read(o) for k, o in ARGUMENT_REGISTERS.items()},
       "before": {"ap_ctrl": ov.control.read(AP_CTRL), "fsm": ov.control.read(AP_DEBUG_STATE)}, "runs": []}
cases = [("zeros", np.zeros(12), np.zeros((25, 12)), np.zeros(3), np.zeros((25, 3)))]
if rec:
    cases.append(("record", np.array(rec["x"]), np.array(rec["xref"]).reshape(25, 12), np.array(rec["u_curr"]),
                  np.array(rec["warm"]).reshape(25, 3)))
for name, x, xref, uc, warm in cases:
    for rep in range(2):
        B["u_curr"][:] = encode_fixed(uc)
        B["x_curr"][:] = encode_fixed(x)
        B["xref"][:] = encode_fixed(xref)
        B["last_best"][:] = encode_fixed(warm)
        B["new_best"][:] = 0x12345678
        B["bestfitness"][:] = 0x0BADF00D
        for b in B.values():
            b.flush()
        ov.control.read(AP_CTRL)
        t0 = time.monotonic()
        ov.control.write(AP_CTRL, 1)
        while not ov.control.read(AP_CTRL) & 2:
            if time.monotonic() - t0 > 2:
                break
        dt = time.monotonic() - t0
        B["new_best"].invalidate()
        B["bestfitness"].invalidate()
        nb = np.array(B["new_best"]).ravel().astype(np.int64)
        bf = np.array(B["bestfitness"]).ravel().astype(np.int64)
        r = {"case": name, "rep": rep, "elapsed_ms": 1e3 * dt, "ap_ctrl": ov.control.read(AP_CTRL),
             "ap_return": ov.control.read(AP_RETURN), "fsm_after": ov.control.read(AP_DEBUG_STATE),
             "new_best_sentinel_left": int(np.sum(nb == 0x12345678)), "new_best_zero": int(np.sum(nb == 0)),
             "new_best_first12": [hex(v & 0xFFFFFFFF) for v in nb[:12]],
             "bestfitness_sentinel_left": int(np.sum(bf == 0x0BADF00D)), "bestfitness_zero": int(np.sum(bf == 0)),
             "bestfitness_first45": [hex(v & 0xFFFFFFFF) for v in bf[:45]],
             "inputs_after_hex": {k: [hex(int(v) & 0xFFFFFFFF) for v in np.array(B[k]).ravel()[:6]]
                                  for k in ("u_curr", "x_curr", "last_best")}}
        out["runs"].append(r)
        print(json.dumps({k: r[k] for k in ("case", "rep", "elapsed_ms", "ap_return", "fsm_after",
                                            "new_best_sentinel_left", "new_best_zero",
                                            "bestfitness_sentinel_left", "bestfitness_zero")}), flush=True)
ov.close()
path = f"logs/diag_{time.strftime('%Y%m%d_%H%M%S')}.json"
open(path, "w").write(json.dumps(out, indent=1))
print("full dump:", path)
print(json.dumps({"phys": out["phys"], "regs": out["regs"], "before": out["before"]}, indent=1))
for r in out["runs"]:
    print(r["case"], r["rep"], "new_best", r["new_best_first12"])
    print(r["case"], r["rep"], "bestfitness", r["bestfitness_first45"][:12])
