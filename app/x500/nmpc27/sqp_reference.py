"""The SQP backend's per-request algorithm in Python (plan Task 4): the reference the C++ backend
(app/x500/cpp/src/core/sqp_backend.cpp) must match. Both drive the same generated acados solvers.

One request = the node's request line (plan.cpp request_text: seed-or-0, x (12), xref (NH x 12), u_curr (3),
warm (NH x 3)). Per request:
  1. x0 = [x, u_curr] (15 states; u_prev_0 = the applied command, the rate bound's start);
  2. the initial guess: on the first request (or after a failure) x_k = x0 for all nodes and u_k = warm_k; otherwise
     the previous solution shifted by one stage (x_k <- x_{k+1}, u_k <- u_{k+1}; the last node and input kept);
     multipliers and slacks are left as the solver holds them;
  3. node 0's state fixed to x0; yref: node k (1..N-1) = [xref row k-1 position, 0, 0, 0], node 0 = [xref row 0
     position, 0, 0, 0] (position weight 0 there), node N = xref row N-1 position (row i is the reference for
     t_apply + (i+1) Ts, i.e. node i+1);
  4. rti: preparation (rti_phase 1), then feedback (rti_phase 2); conv: one SQP solve;
  5. accepted if the status is 0 (conv also 2 = max iterations: logged, the arm still runs); otherwise no plan
     (the node holds the previous one) and the next request starts cold, after a solver reset (iterates, slacks,
     integrator and QP memory; weights and references kept). A QP that stopped at its iteration limit (qp_status 1)
     inside an RTI step with NLP status 0 is accepted and counted (the sqp log's qp_status);
  6. the plan: u_0 .. u_{N-1} (normalized). Diagnostics (after the plan is handed over): SQP iterations, QP status,
     stationarity and equality residuals, cost, slack maxima per soft constraint, |a_cmd,xy| / a_sat at stage 0.

    $ACADOS_PY app/x500/nmpc27/sqp_reference.py REQUESTS.txt OUT.txt --variant B [--conv] --weights W8m-rhalf
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ocp_px4cl as O          # noqa: E402

N, NX, NU, NX12 = O.N, O.NX, O.NU, O.NX12
N_FIELDS = 1 + NX12 + N * NX12 + NU + N * NU


def parse_request(text: str):
    v = [float(t) for t in text.split()]
    if len(v) != N_FIELDS:
        raise ValueError(f"request has {len(v)} numbers, expected {N_FIELDS}")
    i = 1
    x = np.array(v[i:i + NX12]); i += NX12
    xref = np.array(v[i:i + N * NX12]).reshape(N, NX12); i += N * NX12
    u_curr = np.array(v[i:i + NU]); i += NU
    warm = np.array(v[i:i + N * NU]).reshape(N, NU)
    return x, xref, u_curr, warm


def a_ratio(x0, u0) -> float:
    """|a_cmd,xy| / a_sat at stage 0 (PX4CL solver form, before saturation)."""
    g = O.GAINS
    a = [g["Kv_xy"] * (u0[j] * O.U_SCALE[j] + g["Kp_xy"] * (x0[9 + j] - x0[j]) - x0[3 + j]) - g["Kd_xy"] * x0[6 + j]
         for j in range(2)]
    return math.hypot(a[0], a[1]) / O.A_SAT


class SqpReference:
    def __init__(self, variant: str, conv: bool, weights: str):
        self.variant, self.mode = variant, ("conv" if conv else "rti")
        self.s = O.make_node_solver(variant, self.mode, build=False)
        w0, w, we = O.weight_diagonals(weights)
        self.s.cost_set(0, "W", np.diag(w0))
        for k in range(1, N):
            self.s.cost_set(k, "W", np.diag(w))
        self.s.cost_set(N, "W", np.diag(we))
        self.sl = O.slack_layout(variant)
        self.warm = False
        self.failed = False

    def solve(self, text: str):
        """-> (ok, useq (N, NU), diag dict)"""
        s = self.s
        x, xref, u_curr, warm = parse_request(text)
        x0 = np.r_[x, u_curr]
        if self.failed:      # after a rejected solve: reset iterates, slacks, integrator and QP memory (keeps W, yref)
            s.reset(reset_qp_solver_mem=True)
            self.failed = False
        if not self.warm:
            for k in range(N + 1):
                s.set(k, "x", x0)
            for k in range(N):
                s.set(k, "u", warm[k])
        else:
            xs = [s.get(k, "x") for k in range(N + 1)]
            us = [s.get(k, "u") for k in range(N)]
            for k in range(N):
                s.set(k, "x", xs[k + 1])
            for k in range(N - 1):
                s.set(k, "u", us[k + 1])
        s.set(0, "x", x0)
        s.set(0, "lbx", x0)
        s.set(0, "ubx", x0)
        s.set(0, "yref", np.r_[xref[0, 0:3], 0.0, 0.0, 0.0])
        for k in range(1, N):
            s.set(k, "yref", np.r_[xref[k - 1, 0:3], 0.0, 0.0, 0.0])
        s.set(N, "yref", xref[N - 1, 0:3])
        if self.mode == "rti":
            s.options_set("rti_phase", 1)
            s.solve()
            s.options_set("rti_phase", 2)
            status = s.solve()
        else:
            status = s.solve()
        ok = status == 0 or (self.mode == "conv" and status == 2)
        self.warm = ok
        self.failed = not ok
        useq = np.array([s.get(k, "u") for k in range(N)])
        diag = {"status": status, "a_ratio0": a_ratio(x0, useq[0])}
        # the diagnostics the C++ backend evaluates after handing over the plan (same calls, same solver memory)
        res = s.get_residuals(recompute=True)
        diag.update(res_stat=float(res[0]), res_eq=float(res[1]), cost=float(s.get_cost()))
        return ok, useq, diag


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("requests")
    ap.add_argument("out")
    ap.add_argument("--variant", choices=O.VARIANTS, default="B")
    ap.add_argument("--conv", action="store_true")
    ap.add_argument("--weights", default="W8m-rhalf")
    a = ap.parse_args()
    ref = SqpReference(a.variant, a.conv, a.weights)
    with open(a.requests) as f, open(a.out, "w") as o:
        for line in f:
            k, text = line.split(" ", 1)
            ok, useq, d = ref.solve(text)
            u0 = useq[0] * O.U_SCALE
            o.write(f"{k} {int(ok)} {d['status']} {float(u0[0])!r} {float(u0[1])!r} {float(u0[2])!r}\n")


if __name__ == "__main__":
    main()
