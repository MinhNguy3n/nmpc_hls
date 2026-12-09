"""S5b planner: the PSO solver on the PX4 closed-loop model (PX4CL_CONFIG), its plan turned into setpoints.
SITL; mockup constants and tuning; float solver surrogate (12-state board timing as a stand-in).

The NMPC optimises exactly what it sends: the decision is the velocity setpoint per axis per stage (normalized
+-100 -> +-0.8 m/s in x, y and +-0.3 m/s in z); the position setpoint is its integral (the model's p_sp state). No
lead: at time t the setpoint is the plan's own p_sp at t (linear within the stage) and the stage's v_sp; yaw is the
reference's, passed through. Same API as planner.py (Solver, rollout, diagnostics, Plan, PlanSequencer), so
sitl/arena_node.py uses either. Diagnostics use the predicted horizontal acceleration of the model as the tilt
proxy (tan tilt = |a_xy| / g; the envelope 10 deg <-> 1.73 m/s^2).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import build_px4cl as BP  # noqa: E402
import planner as PL  # noqa: E402
import px4cl_fast as F  # noqa: E402
import px4cl_model as M  # noqa: E402

NH, NU, TS = 25, 3, 0.05
A_ENV = 9.81 * math.tan(math.radians(10.0))      # 1.73 m/s^2
V_VALID_XY, V_VALID_Z = 0.63, 0.2                 # validated speeds (S5a; STOP S5a review)


def use_point(name: str) -> dict:
    """H0: switch the model point (px4cl_model.use_point) and the validated speeds that go with it."""
    global V_VALID_XY, V_VALID_Z
    d = M.use_point(name)
    V_VALID_XY, V_VALID_Z = float(d["v_valid_xy"]), float(d["v_valid_z"])
    return d


def solver_binary(w: int) -> Path:
    return BP.binary(w, point=M.POINT)


class Solver(PL.Solver):
    """The C model in serve mode with n_U = 3."""

    def solve(self, x, xref, u_curr, warm):
        rec = [self.seed if self.first else 0, *np.asarray(x, float), *np.asarray(xref, float).ravel(),
               *np.asarray(u_curr, float), *np.asarray(warm, float).ravel()]
        self.first = False
        self.proc.stdin.write(" ".join(f"{v:.9g}" for v in rec) + "\n")
        self.proc.stdin.flush()
        rep = {}
        for ln in self.lines:
            key, *vals = ln.split() or [""]
            if key == "end":
                break
            if key in ("u", "Jrecomputed"):
                rep[key] = [float(v) for v in vals]
        else:
            raise RuntimeError("solver exited")
        return np.asarray(rep["u"]).reshape(NH, NU), float(rep["Jrecomputed"][0])


def rollout(x0, useq) -> np.ndarray:
    """= M.solver_rollout(x0, useq, TS), computed by px4cl_fast (bit-identical; go-node-speed-hilk 3.2)."""
    return F.solver_rollout(x0, useq, TS)


def diagnostics(useq, states) -> dict:
    a = np.hypot(states[:, 6], states[:, 7])
    v = np.asarray(useq, float) * M.U_SCALE
    over_v = (np.hypot(v[:, 0], v[:, 1]) > V_VALID_XY) | (np.abs(v[:, 2]) > V_VALID_Z)
    return {"infeasible_stage_frac": float(np.mean(over_v)),            # here: stages above the validated speeds
            "w_min": float(a.min()), "w_max": float(a.max()),            # here: predicted |a_xy| range (m/s^2)
            "pred_over_tilt": int(np.sum(a > A_ENV)),
            "pred_max_tilt_deg": float(math.degrees(math.atan(a.max() / 9.81)))}


@dataclass
class Plan:
    k: int
    t_apply: float
    states: np.ndarray        # (NH + 1, 12)
    useq: np.ndarray          # (NH, 3) normalized
    J: float

    def setpoint(self, t: float):
        s = (t - self.t_apply) / TS
        s = min(max(s, 0.0), NH - 1e-9)
        i = int(math.floor(s))
        a = s - i
        p_sp = (1 - a) * self.states[i, 9:12] + a * self.states[i + 1, 9:12]
        v_sp = self.useq[i] * M.U_SCALE
        return p_sp, v_sp, float("nan")                 # yaw: the node passes the reference's through

    def p_sp_at(self, t: float) -> np.ndarray:
        return self.setpoint(t)[0]


def lean_tables(plan: Plan) -> Plan:
    """(2026-12-07, go-callbacks-vehicle-bench 2) the plan's setpoint tables as plain floats, made once by the solve
    worker: p_sp rows (states[:, 9:12]) and v_sp rows (useq * U_SCALE, elementwise as in setpoint)."""
    plan.lean = (plan.states[:, 9:12].tolist(), (plan.useq * M.U_SCALE).tolist())
    return plan


def setpoint_lean(plan: Plan, t: float):
    """Plan.setpoint(t) from lean_tables, the same values (elementwise (1 - a) * p_i + a * p_i+1, as numpy does)."""
    ps, vs = plan.lean
    s = (t - plan.t_apply) / TS
    s = min(max(s, 0.0), NH - 1e-9)
    i = int(math.floor(s))
    a = s - i
    b = 1 - a
    p0, p1 = ps[i], ps[i + 1]
    return (b * p0[0] + a * p1[0], b * p0[1] + a * p1[1], b * p0[2] + a * p1[2]), tuple(vs[i]), float("nan")


class PlanSequencer(PL.PlanSequencer):
    def __init__(self):
        self.u_curr = np.zeros(NU)
        self.warm = np.zeros((NH, NU))
