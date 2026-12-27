"""NMPC 2027 diagnostic (requested 2026-12-25 after Task 5's tuning runs; not a pre-registered test): SQP-B with a
PERFECT model. Plant = the PX4CL solver form at x500_est_h0_sat9 itself (px4cl_model.derivative_solver, exact
saturation at a_sat, RK4 at 5 ms), so the NMPC's prediction is exact; B1-like for context (the reference's p, v and its
acceleration as PX4's feed-forward). Question: does SQP-B run ahead of the reference along the track (as in SITL, about
+40 mm on R1 under W8m-r1/2) when the model is exact? If not, the lead is model-plant mismatch; if so, look in the
SQP / node chain.

Loop as the C++ node (adapted from app/x500/d5_model_loop.py): a tick every Ts = 50 ms; t_apply = t_tick + 46 ms (the
fixed charge 0.042 + T_HOST_PX4 0.004); the solver input = the plant state at t_apply under the current setpoints
(exact extrapolation: a perfect N2b); xref row i = the reference position at t_apply + (i + 1) Ts; u_curr / warm by
planner_cl.PlanSequencer, u_curr starting at the reference's start velocity (--ref-start); the request goes through
sqp_reference.SqpReference (the node backend's algorithm, the generated solver); the plan is applied from t_apply as
planner_cl.Plan.setpoint. Start: hover at the reference start. 40 s (R1). Simplifications: no sensor or link delays
beyond the charge, no stream quantisation (setpoints evaluated at every 5 ms plant step), no velocity integrator.

    $ACADOS_PY app/x500/nmpc27/model_loop_nmpc27.py [--ref R1] [--weights W8m W8m-rhalf W8m-r2]
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import planner_cl as PC  # noqa: E402
import px4cl_model as M  # noqa: E402
import references as REF  # noqa: E402
import sqp_reference as S  # noqa: E402

POINT = "x500_est_h0_sat9"
TS, NH, H = 0.05, 25, 0.005
CHARGE = 0.042 + 0.004
T_LATE = 5.0


def step(x, p_sp, v_sp, a_ff=None):
    def der(xx):
        d = M.derivative_solver(np.r_[xx[0:9], p_sp], v_sp / M.U_SCALE)
        d[9:12] = 0.0
        if a_ff is not None:
            d[6:8] += a_ff[:2] / M.SOLVER.tau_xy
            d[5] += a_ff[2]
        return d
    x = np.r_[x[0:9], p_sp]
    k1 = der(x)
    k2 = der(x + H / 2 * k1)
    k3 = der(x + H / 2 * k2)
    k4 = der(x + H * k3)
    return x + H / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def request(x_pred, xref, u_curr, warm) -> str:
    return " ".join(repr(float(v)) for v in np.r_[0.0, x_pred, xref.ravel(), u_curr, warm.ravel()])


def run_arm(arm: str, ref: str, yaw: str, T: float, weights: str | None) -> dict:
    r0 = REF.ref_at(ref, 0.0, yaw)
    x = np.r_[r0.p, np.zeros(6), r0.p]
    n = int(round(T / H))
    seq, plan, pending = PC.PlanSequencer(), None, []
    seq.u_curr = np.clip(np.asarray(r0.v, float) / M.U_SCALE, -100.0, 100.0)   # --ref-start
    sqp = S.SqpReference("B", False, weights) if arm == "sqpB" else None
    hold = (r0.p.copy(), np.zeros(3))
    rows, rejected, next_tick = [], 0, 0.0
    for k in range(n):
        t = k * H
        if sqp is not None and t >= next_tick - 1e-9:
            t_apply = t + CHARGE
            xs, tt = x.copy(), t
            while tt < t_apply - 1e-9:
                p_sp, v_sp = (plan.setpoint(tt)[0:2] if plan is not None and tt >= plan.t_apply else hold)
                xs = step(xs, p_sp, v_sp)
                tt += H
            x_pred = np.r_[xs[0:8], 0.0, (plan.p_sp_at(t_apply) if plan is not None else hold[0])]
            xref = np.zeros((NH, 12))
            for i in range(NH):
                xref[i, 0:3] = REF.ref_at(ref, t_apply + (i + 1) * TS, yaw).p
            ok, useq, _ = sqp.solve(request(x_pred, xref, seq.u_curr, np.asarray(seq.warm).reshape(NH, 3)))
            if ok:
                seq.update(useq)
                pending.append((t_apply, PC.Plan(0, t_apply, PC.rollout(x_pred, useq), useq, 0.0)))
            else:
                rejected += 1
            next_tick += TS
        while pending and pending[0][0] <= t + 1e-9:
            plan = pending.pop(0)[1]
        rr = REF.ref_at(ref, t, yaw)
        if arm == "B1":
            p_sp, v_sp, aff = rr.p, rr.v, rr.a
        else:
            p_sp, v_sp = plan.setpoint(t)[0:2] if plan is not None else hold
            aff = None
        x = step(x, np.asarray(p_sp, float), np.asarray(v_sp, float), aff)
        e = REF.path_errors(ref, t + H, x[0:3], yaw)
        rows.append((t + H, e["e3d"], e["along"], e["cross"]))
    a = np.array(rows)
    late = a[:, 0] >= T_LATE
    return {"arm": arm, "weights": weights, "rmse_3d_mm": 1e3 * float(np.sqrt(np.mean(a[:, 1] ** 2))),
            "rmse_t5_mm": 1e3 * float(np.sqrt(np.mean(a[late, 1] ** 2))),
            "along_mean_mm": 1e3 * float(np.mean(a[:, 2])), "along_mean_t5_mm": 1e3 * float(np.mean(a[late, 2])),
            "cross_rms_mm": 1e3 * float(np.sqrt(np.mean(a[:, 3] ** 2))), "rejected_solves": rejected}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--ref", default="R1")
    ap.add_argument("--weights", nargs="+", default=["W8m", "W8m-rhalf", "W8m-r2"])
    ap.add_argument("--duration", type=float, default=40.0)
    a = ap.parse_args()
    PC.use_point(POINT)
    M.use_point(POINT)
    yaw = "constant" if a.ref == "R3" else "tangent"
    res = [run_arm("B1", a.ref, yaw, a.duration, None)]
    for w in a.weights:
        res.append(run_arm("sqpB", a.ref, yaw, a.duration, w))
        print(json.dumps(res[-1]), flush=True)
    out = {"label": "NMPC 2027 diagnostic: SQP-B with a perfect PX4CL model (SIL-model analysis, no Gazebo, no PX4)",
           "ref": a.ref, "point": POINT, "charge_s": CHARGE, "results": res}
    (HERE / "results").mkdir(exist_ok=True)
    (HERE / "results" / f"model_loop_{a.ref}.json").write_text(json.dumps(out, indent=1))
    print(json.dumps(res[0]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
