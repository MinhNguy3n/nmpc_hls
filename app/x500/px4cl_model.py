"""S5a: grey-box model of the PX4-controlled drone's response to position/velocity setpoints (plain Python, tested
in test_px4cl.py). SITL; mockup sniff-drone constants and PX4 tuning.

Structure: PX4 v1.17 PositionControl (src/modules/mc_pos_control/PositionControl/PositionControl.cpp), per axis,
in the arena frame (ENU; PX4's NED gains act identically per axis, z sign handled by symmetry):
  _positionControl:  v_tot = v_ff + Kp (p_sp - p)                       (horizontal speed limit MPC_XY_VEL_MAX 12 m/s,
                                                                         vertical MPC_Z_VEL_MAX_UP/DN: not reached here)
  _velocityControl:  a_cmd = Kv (v_tot - v) + I - Kd vdot              (vdot = PX4's acceleration estimate ~ a)
  _accelerationControl: tilt-limited thrust; modelled as a saturation of the horizontal acceleration norm
                     (A_XY_MAX) and of the vertical acceleration (A_Z_UP, A_Z_DN)
  attitude + thrust response: a first-order lag per axis group: a_dot = (sat(a_cmd) - a) / tau_{xy,z}   (IDENTIFIED)
The velocity integrator I is NOT a state (12-state budget: p, v, a, p_sp); validation decides whether that holds.

State (12): x = [p (3), v (3), a (3), p_sp (3)]; input (3): u = v_sp (the velocity setpoint, per axis). The position
setpoint is the integral of the velocity setpoint (p_sp_dot = u), so the setpoints sent to PX4 stay consistent (as
B0's analytic reference). Yaw is passed through and not modelled.

Gains: from the frozen airframe 4099/4098 (S1) and PX4 defaults, each with its source (GAINS). Identified parameters
carry source "identified (S5a)".
"""

from __future__ import annotations

from dataclasses import dataclass, field, asdict
import json
import math
from pathlib import Path

import numpy as np

G = 9.81
POINTS_DIR = Path(__file__).resolve().parent / "params" / "px4cl_points"

GAINS = {   # name: (value, source)
    "Kp_xy": (0.5, "MPC_XY_P, airframe 4099 (S1 tuning)"),
    "Kv_xy": (1.2, "MPC_XY_VEL_P_ACC, airframe 4099 (S1 tuning)"),
    "Ki_xy": (0.2, "MPC_XY_VEL_I_ACC, airframe 4099 (S1 tuning) - not modelled (no integrator state)"),
    "Kd_xy": (0.4, "MPC_XY_VEL_D_ACC, airframe 4099 (S1 tuning)"),
    "Kp_z": (1.0, "MPC_Z_P, PX4 default (stock)"),
    "Kv_z": (4.0, "MPC_Z_VEL_P_ACC, PX4 default (stock)"),
    "Ki_z": (2.0, "MPC_Z_VEL_I_ACC, PX4 default - not modelled"),
    "Kd_z": (0.0, "MPC_Z_VEL_D_ACC, PX4 default (stock)"),
}


@dataclass
class Params:
    tau_xy: float = 0.3          # s, identified
    tau_z: float = 0.1           # s, identified
    a_xy_max: float = G          # m/s^2, effective horizontal acceleration limit (tilt 45 deg: g tan 45), identified
    a_z_up: float = 4.0          # m/s^2 (MPC_ACC_UP_MAX order), identified/limit
    a_z_dn: float = 3.0          # m/s^2
    Kp_xy: float = GAINS["Kp_xy"][0]
    Kv_xy: float = GAINS["Kv_xy"][0]
    Kd_xy: float = GAINS["Kd_xy"][0]
    Kp_z: float = GAINS["Kp_z"][0]
    Kv_z: float = GAINS["Kv_z"][0]
    Kd_z: float = GAINS["Kd_z"][0]
    sources: dict = field(default_factory=lambda: {"tau_xy": "identified (S5a)", "tau_z": "identified (S5a)",
                                                   "a_xy_max": "identified (S5a)", "a_z_up": "PX4 MPC_ACC_UP_MAX order",
                                                   "a_z_dn": "PX4 MPC_ACC_DOWN_MAX order"})

    def as_dict(self) -> dict:
        return asdict(self)


def accel_command(x, u, P: Params) -> np.ndarray:
    p, v, a, psp = x[0:3], x[3:6], x[6:9], x[9:12]
    kp = np.array([P.Kp_xy, P.Kp_xy, P.Kp_z])
    kv = np.array([P.Kv_xy, P.Kv_xy, P.Kv_z])
    kd = np.array([P.Kd_xy, P.Kd_xy, P.Kd_z])
    v_tot = np.asarray(u, float) + kp * (psp - p)
    a_cmd = kv * (v_tot - v) - kd * a
    n = math.hypot(a_cmd[0], a_cmd[1])
    if n > P.a_xy_max:
        a_cmd[0:2] *= P.a_xy_max / n
    a_cmd[2] = min(max(a_cmd[2], -P.a_z_dn), P.a_z_up)
    return a_cmd


def derivative(x, u, P: Params) -> np.ndarray:
    x = np.asarray(x, float)
    a_cmd = accel_command(x, u, P)
    tau = np.array([P.tau_xy, P.tau_xy, P.tau_z])
    return np.concatenate([x[3:6], x[6:9], (a_cmd - x[6:9]) / tau, np.asarray(u, float)])


def rk4(x, u, P: Params, h: float) -> np.ndarray:
    k1 = derivative(x, u, P)
    k2 = derivative(x + h / 2 * k1, u, P)
    k3 = derivative(x + h / 2 * k2, u, P)
    k4 = derivative(x + h * k3, u, P)
    return x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def simulate(x0, t_sp, v_sp, horizon: float, P: Params, h: float = 0.005, p_sp=None) -> tuple[np.ndarray, np.ndarray]:
    """Simulate from x0 at t_sp[0] for `horizon` s with the logged velocity setpoints (piecewise constant between
    their stamps). If p_sp (logged position setpoints) is given, the p_sp state follows it instead of integrating
    v_sp (identification on logs whose position setpoint is not the integral of the velocity setpoint, e.g. steps).
    Returns (times, states)."""
    t_sp = np.asarray(t_sp, float)
    v_sp = np.asarray(v_sp, float)
    x = np.asarray(x0, float).copy()
    t0 = t_sp[0]
    n = int(round(horizon / h))
    ts, xs = [t0], [x.copy()]
    for i in range(n):
        t = t0 + i * h
        j = max(0, min(np.searchsorted(t_sp, t, side="right") - 1, len(t_sp) - 1))
        u = np.nan_to_num(v_sp[j])
        if p_sp is not None:
            x[9:12] = p_sp[j]
        x = rk4(x, u, P, h)
        ts.append(t + h)
        xs.append(x.copy())
    return np.array(ts), np.array(xs)


def step_discrete(x, u, P: Params, ts: float = 0.05, sub: int = 10) -> np.ndarray:
    """One solver stage (Ts) with RK4 sub-steps (for the solver's rollout)."""
    h = ts / sub
    for _ in range(sub):
        x = rk4(x, u, P, h)
    return x


# ---------------------------------------------------------------- solver form (hw/hls/source/include/models/hls_px4cl.hpp)
# The validated model with tau_z -> 0 (tau_z was identified at its 0.02 s lower bound): the vertical acceleration is
# algebraic (a_z held at 0, v_z' = a_cmd_z), so one RK4 step per 50 ms stage is well inside RK4's stability region.
# Horizontal saturation at the physical 9.81 m/s^2 (STOP S5a review). Controls normalized +-100.
U_SCALE = np.array([0.008, 0.008, 0.003])      # m/s per normalized unit: +-0.8 (x, y), +-0.3 (z) m/s
SOLVER = Params(tau_xy=0.530, tau_z=0.0, a_xy_max=9.81, a_z_up=4.0, a_z_dn=3.0)
POINT = "mockup_s5a"                            # the active model point (use_point); the defaults above are it


# ---------------------------------------------------------------- model points (H0, 2026-12-04)
# A model point = the solver form's constants: gains, tau_xy, the v_sp box, the limits and the validated speeds,
# in params/px4cl_points/<name>.json. use_point() switches this module's solver form (U_SCALE, SOLVER) and
# build_px4cl.py --point patches the same constants into an isolated copy of models/hls_px4cl.hpp. The default
# point mockup_s5a reproduces the S5b/S6 constants exactly (and the header byte for byte; test_px4cl_points.py).

def load_point(name: str) -> dict:
    d = json.loads((POINTS_DIR / f"{name}.json").read_text())
    if d.get("name") != name:
        raise ValueError(f"point file {name}.json names {d.get('name')!r}")
    return d


def point_params(d: dict) -> Params:
    """The solver-form Params of a point (tau_z -> 0: the vertical acceleration is algebraic in the solver form)."""
    g = d["gains"]
    return Params(tau_xy=float(d["tau_xy"]), tau_z=0.0, a_xy_max=float(d["a_xy_max"]), a_z_up=float(d["a_z_up"]),
                  a_z_dn=float(d["a_z_dn"]), **{k: float(g[k]) for k in ("Kp_xy", "Kv_xy", "Kd_xy", "Kp_z", "Kv_z",
                                                                           "Kd_z")})


def use_point(name: str) -> dict:
    """Make `name` the active point of the solver form (module globals U_SCALE, SOLVER, POINT)."""
    global U_SCALE, SOLVER, POINT
    d = load_point(name)
    U_SCALE = np.array([d["v_xy_box"], d["v_xy_box"], d["v_z_box"]], float) / 100.0
    SOLVER = point_params(d)
    POINT = name
    return d


def derivative_solver(x, u_norm, P: Params | None = None) -> np.ndarray:
    P = SOLVER if P is None else P
    x = np.asarray(x, float)
    u = np.asarray(u_norm, float) * U_SCALE
    a_cmd = accel_command(np.r_[x[0:8], 0.0, x[9:12]], u, P)
    return np.concatenate([x[3:6], [x[6], x[7], a_cmd[2]], [(a_cmd[0] - x[6]) / P.tau_xy,
                                                           (a_cmd[1] - x[7]) / P.tau_xy, 0.0], u])


def solver_stage(x, u_norm, ts: float = 0.05) -> np.ndarray:
    """One RK4 step of Ts, as System::one_step_prediction does in the C model."""
    k1 = derivative_solver(x, u_norm)
    k2 = derivative_solver(x + ts / 2 * k1, u_norm)
    k3 = derivative_solver(x + ts / 2 * k2, u_norm)
    k4 = derivative_solver(x + ts * k3, u_norm)
    return x + ts / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def solver_rollout(x0, useq_norm, ts: float = 0.05) -> np.ndarray:
    out = [np.asarray(x0, float)]
    for u in useq_norm:
        out.append(solver_stage(out[-1], u, ts))
    return np.asarray(out)
