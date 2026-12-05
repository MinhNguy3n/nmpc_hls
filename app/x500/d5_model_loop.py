"""D5 (X500, 2026-12-05; an extra diagnostic beyond the handoff's D1-D4, not part of its reading rule): the NMPC with a
PERFECT model. Plant = the PX4CL solver form at x500_est_h0 itself (px4cl_model.derivative_solver, RK4, 10 ms), so the
NMPC's prediction is exact; the same plant is driven by B0-like (the reference's p, v) and B1-like (p, v and the
reference acceleration as PX4's feed-forward, a_cmd += a_ff) setpoints. Offline, light (float C solver, 800 solves per
run). Label: SIL-model analysis (no Gazebo, no PX4): it answers "would the NMPC beat B1 if PX4CL were exact?".

NMPC loop as sitl/arena_node.py's px4cl mode: a tick every Ts = 50 ms; t_apply = t_tick + 30.35 ms (the charged delay's
median, 26.35 + 4 ms); the solver input = the plant state at t_apply under the current setpoints (exact extrapolation);
xref stage i = the reference position at t_apply + (i + 1) Ts; warm start / u_curr by planner_cl.PlanSequencer; the plan
is applied from t_apply as planner_cl.Plan.setpoint (p_sp interpolated, v_sp per stage). Start: hover at the reference
start (v = 0), as after hover_start. Duration: the arena runs' active_s.
Calibration: each model arm next to its real SIL counterpart (T1 and B1: the option 2 evaluation runs; B0: the E2 B0
runs; W3: the H0 SIL runs), same references and seeds.

    nice -n 19 /usr/bin/python3 -s app/x500/d5_model_loop.py [--seeds 1 2 3]     -> d5_model_loop.json
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_s2 as A2  # noqa: E402
import analyze_s5b as A5  # noqa: E402
import build_px4cl as BP  # noqa: E402
import planner_cl as PC  # noqa: E402
import px4cl_model as M  # noqa: E402
import references as REF  # noqa: E402

LOGS = A5.LOGS
TS, NH, H = 0.05, 25, 0.01
CHARGE = 0.02635 + 0.004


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


def run_arm(arm: str, ref: str, seed: int, T: float, yaw: str = "tangent") -> dict:
    r0 = REF.ref_at(ref, 0.0, yaw)
    x = np.r_[r0.p, np.zeros(6), r0.p]
    n = int(round(T / H))
    solver, seq, plan = None, PC.PlanSequencer(), None
    pending = []                                              # (t_apply, plan)
    if arm.startswith("nmpc"):
        w = {"nmpc_T1": 8, "nmpc_W3": 3}[arm]
        solver = PC.Solver(BP.binary(w, point="x500_est_h0"), seed)
    hold = (r0.p.copy(), np.zeros(3))
    err, ts = [], []
    next_tick = 0.0
    for k in range(n):
        t = k * H
        if solver is not None and t >= next_tick - 1e-9:
            t_apply = t + CHARGE
            xs = x.copy()                                     # exact extrapolation to t_apply under the current setpoints
            tt = t
            while tt < t_apply - 1e-9:
                p_sp, v_sp = (plan.setpoint(tt)[0:2] if plan is not None and tt >= plan.t_apply else hold)
                xs = step(xs, p_sp, v_sp)
                tt += H
            x_pred = np.r_[xs[0:9], (plan.p_sp_at(t_apply) if plan is not None else hold[0])]
            xref = np.zeros((NH, 12))
            for i in range(NH):
                xref[i, 0:3] = REF.ref_at(ref, t_apply + (i + 1) * TS, yaw).p
            useq, J = solver.solve(x_pred, xref, seq.u_curr.copy(), seq.warm.copy())
            seq.update(useq)
            pending.append((t_apply, PC.Plan(0, t_apply, PC.rollout(x_pred, useq), useq, J)))
            next_tick += TS
        while pending and pending[0][0] <= t + 1e-9:
            plan = pending.pop(0)[1]
        rr = REF.ref_at(ref, t, yaw)
        if arm == "B0":
            p_sp, v_sp, aff = rr.p, rr.v, None
        elif arm == "B1":
            p_sp, v_sp, aff = rr.p, rr.v, rr.a
        else:
            p_sp, v_sp = plan.setpoint(t)[0:2] if plan is not None else hold
            aff = None
        x = step(x, np.asarray(p_sp, float), np.asarray(v_sp, float), aff)
        e = REF.path_errors(ref, t + H, x[0:3], yaw)
        err.append(e["e3d"])
        ts.append(t + H)
    if solver is not None:
        solver.close()
    err, ts = np.array(err), np.array(ts)
    late = ts >= 5.0
    return {"rmse_3d_m": float(np.sqrt(np.mean(err ** 2))), "rmse_t5_m": float(np.sqrt(np.mean(err[late] ** 2))),
            "peak_m": float(err.max()), "peak_t_s": float(ts[np.argmax(err)])}


def real(prefix: str, ref: str, seed: int) -> dict | None:
    r = A5.A3.latest(prefix.format(ref=ref, s=seed))
    if not r:
        return None
    b = A2.analyze_b0(A2.load(r))
    return {"run": r.name, "rmse_3d_m": b["rmse_3d_m"]}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3])
    a = ap.parse_args(argv)
    PC.use_point("x500_est_h0")
    T = json.loads((A5.A3.latest("o2_eval_T1_R1_seed1_*") / "arena.json").read_text())["active_s"]
    reals = {"nmpc_T1": "o2_eval_T1_{ref}_seed{s}_*", "nmpc_W3": "h0_sil_w3_{ref}_seed{s}_*",
             "B1": "o2_b1_{ref}_seed{s}_*", "B0": "e2_est_b0_{ref}_seed{s}_2*"}
    out = {"label": "SIL-model analysis (PX4CL solver form as the plant; perfect NMPC prediction), diagnostic",
           "duration_s": T, "charge_s": CHARGE, "arms": {}}
    for arm in ("B0", "B1", "nmpc_T1", "nmpc_W3"):
        rows = []
        for ref in REF.NAMES:
            for s in (a.seeds if arm.startswith("nmpc") else a.seeds[:1]):
                m = run_arm(arm, ref, s, T)
                rows.append({"ref": ref, "seed": s, "model": m, "real": real(reals[arm], ref, s)})
                print(arm, ref, s, {k: round(v, 4) for k, v in m.items()}, "real",
                      rows[-1]["real"] and round(rows[-1]["real"]["rmse_3d_m"], 4), flush=True)
        out["arms"][arm] = rows
    (LOGS / "d5_model_loop.json").write_text(json.dumps(out, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
