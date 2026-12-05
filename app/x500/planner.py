"""The trajectory planner: the PSO solver's C model in serve mode, and its plan turned into PX4 setpoints.
SITL; mockup sniff-drone constants. "NMPC-generated trajectory setpoints, tracked by PX4": the optimised
torques are NEVER applied; only the predicted trajectory is used, as position/velocity/yaw setpoints.

Solver: hw/hls/nmpc_solver_validate_build/validate_<mode>_maxiter40_n_S10, built by
app/kria-pynq/validate_hw_run.build(mode, xilinx, {"_n_S": 10, "_maxiter": 40}) (overrides in a header copy;
the fix6 sources are not edited). Serve protocol (screen_pso_config.run_trial): one line per solve
  [seed (first solve only, else 0), x (12), xref (25 x 12), u_curr (4), warm start (25 x 4)]
-> "u" (25 x 4 normalized controls), "Jrecomputed", "end". C rand(), srand(seed) once; the stream continues.
Modes and PC wall time per solve (2026-11-23, 20 solves): half (bit-accurate board arithmetic) 36.4 s,
hw 2.97 s, float 14.5 ms. Only float is fast enough for a closed loop here (STOP S2 decision).

Plan: from the predicted state x(t_apply), the solver's best sequence is rolled out with quadrotor.py (double,
RK4, Ts) giving x(t_apply + k Ts), k = 0..25. Setpoints at time t (+ lead) are interpolated from it.
Diagnostics per solve (amendment B): rotor thrusts w_i of every stage outside [0, f_max]; predicted states with
tilt above 10 deg.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import subprocess
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "kria-pynq"))
sys.path.insert(0, str(HERE))
import quadrotor as Q  # noqa: E402
import rigid_body as RB  # noqa: E402

REPO = HERE.parents[1]
BUILD = REPO / "hw/hls/nmpc_solver_validate_build"
NH = 25
TS = 0.05
F_MAX = 20.2455               # gen summary (f_max of the mockup)
TILT_DEG = 10.0


def solver_binary(mode: str) -> Path:
    return BUILD / f"validate_{mode}_maxiter40_n_S10"


class Solver:
    """The C model in serve mode (a subprocess); solve() blocks."""

    def __init__(self, binary: Path, seed: int):
        self.proc = subprocess.Popen([str(binary), "serve"], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     text=True, bufsize=1)
        self.lines = iter(self.proc.stdout.readline, "")
        cfg = next(ln for ln in self.lines if ln.startswith("config "))
        self.config = [int(v) for v in cfg.split()[1:]]
        if self.config != [10, 40, NH, NH]:
            self.close()
            raise RuntimeError(f"{binary.name} reports {cfg.strip()}, expected 10x40, Nh = Nu = 25")
        self.seed, self.first = int(seed), True

    def solve(self, x, xref, u_curr, warm) -> tuple[np.ndarray, float]:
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
        return np.asarray(rep["u"]).reshape(NH, 4), float(rep["Jrecomputed"][0])

    def close(self):
        try:
            self.proc.stdin.close()
            self.proc.wait(timeout=5)
        except Exception:
            self.proc.kill()


def rollout(x0, useq, ts: float = TS) -> np.ndarray:
    """(NH + 1, 12) predicted states of the plan (quadrotor.py, RK4, double)."""
    out = [np.asarray(x0, float)]
    for u in useq:
        out.append(Q.quadrotor_step(out[-1], u, ts, method="rk4"))
    return np.asarray(out)


def rotor_thrusts(useq) -> np.ndarray:
    """(NH, 4) per-rotor thrusts w_i (N) the solver's mixer assigns to each stage's normalized control."""
    Minv = np.array([[0.25, 0, -0.5, -0.25], [0.25, -0.5, 0, 0.25], [0.25, 0, 0.5, -0.25], [0.25, 0.5, 0, 0.25]])
    phys = np.clip(np.asarray(useq, float), -100, 100) * RB.U_SCALE
    return RB.B_HOVER + (phys / RB.PARAM) @ Minv.T


def diagnostics(useq, states) -> dict:
    w = rotor_thrusts(useq)
    bad = np.any((w < 0) | (w > F_MAX), axis=1)
    tilt = np.degrees(np.arccos(np.clip(np.cos(states[:, 3]) * np.cos(states[:, 4]), -1, 1)))
    return {"infeasible_stage_frac": float(bad.mean()), "w_min": float(w.min()), "w_max": float(w.max()),
            "pred_over_tilt": int(np.sum(tilt > TILT_DEG)), "pred_max_tilt_deg": float(tilt.max())}


@dataclass
class Plan:
    k: int
    t_apply: float
    states: np.ndarray        # (NH + 1, 12) at t_apply + i TS
    useq: np.ndarray
    J: float

    def setpoint(self, t: float) -> tuple[np.ndarray, np.ndarray, float]:
        """Position, velocity (arena frame) and yaw (unwrapped) of the plan at time t (clamped to the plan)."""
        s = (t - self.t_apply) / TS
        s = min(max(s, 0.0), NH)
        i = min(int(math.floor(s)), NH - 1)
        a = s - i
        x = (1 - a) * self.states[i] + a * self.states[i + 1]
        return x[0:3], x[6:9], float(x[5])


class PlanSequencer:
    """Warm start and u_curr bookkeeping across solves (as the board loop: warm = shifted previous plan,
    u_curr = the previous plan's first control)."""

    def __init__(self):
        self.u_curr = np.zeros(4)
        self.warm = np.zeros((NH, 4))

    def update(self, useq):
        self.u_curr = np.asarray(useq[0], float).copy()
        self.warm = np.vstack([useq[1:], useq[-1]])
