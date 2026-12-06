"""N1 (X500, 2026-12-05): the N2b starting-state estimator, as a pure function shared by sitl/arena_node.py
(--state-est n2b) and the offline check (n2_latency.py's N2b, tested equal in test_px4cl_points.py).

N2b (handoff 2026-12-05-claude-to-claude-x500-go-n2-n1-w8.md section 2; chosen by its rule, n2_latency.json):
  t_e = t_meas - L_PX4; p, v = the PX4 odometry at t_e (linear interpolation of the buffer); a_xy = PX4's own estimate
  (vehicle_local_position ax/ay, NED -> ENU) at t_meas; p_sp = the setpoint in force at t_e; then the PX4CL solver form
  from t_e to t_apply (RK4, steps <= 10 ms), driven by the setpoints in force at each step start (sp_at(t) -> (p_sp,
  v_sp)). Returns the state [p, v, a_x, a_y, 0, p_sp] at t_apply. a_z = 0 (algebraic in the solver form).
L_PX4 = 10 ms: fitted ONCE in N2 (cross-correlation of PX4's ax/ay against the truth-based acceleration, steady-state
ticks of the T1 and H0 W3 runs pooled, 5 ms grid) and fixed for N1; never refitted on N1's runs.
"""

from __future__ import annotations

import bisect
import math

import numpy as np

import px4cl_fast as F
import px4cl_model as M

L_PX4 = 0.010


def interp(t: float, ts, vals) -> np.ndarray:
    vals = np.asarray(vals, float)
    return np.array([np.interp(t, ts, vals[:, i]) for i in range(vals.shape[1])])


def propagate(x0, t0: float, t1: float, sp_at) -> np.ndarray:
    """propagate_ref, computed by px4cl_fast.propagate (bit-identical, plain floats; go-node-speed-hilk 3.2)."""
    return F.propagate(x0, t0, t1, sp_at)


def propagate_ref(x0, t0: float, t1: float, sp_at) -> np.ndarray:
    """The reference. The solver form from t0 to t1 (RK4, n = ceil((t1 - t0) / 10 ms) equal steps); at each step the p_sp state and
    v_sp are the setpoint in force at the step's start (sp_at)."""
    x = np.asarray(x0, float).copy()
    if t1 <= t0:
        return x
    n = max(1, int(math.ceil((t1 - t0) / 0.01 - 1e-9)))
    h = (t1 - t0) / n
    for k in range(n):
        p_sp, v_sp = sp_at(t0 + k * h)
        x[9:12] = p_sp
        u = np.nan_to_num(np.asarray(v_sp, float)) / M.U_SCALE

        def f(xx):
            dd = M.derivative_solver(xx, u)
            dd[9:12] = 0.0
            return dd
        k1 = f(x)
        k2 = f(x + h / 2 * k1)
        k3 = f(x + h / 2 * k2)
        k4 = f(x + h * k3)
        x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return x


def n2b_state(t_meas: float, t_apply: float, odom_t, odom_p, odom_v, acc_t, acc_xyz, sp_at,
              L: float = L_PX4) -> np.ndarray:
    te = t_meas - L
    a = interp(t_meas, acc_t, acc_xyz)
    x0 = np.r_[interp(te, odom_t, odom_p), interp(te, odom_t, odom_v), a[0], a[1], 0.0, sp_at(te)[0]]
    x = propagate(x0, te, t_apply, sp_at)
    x[8] = 0.0
    return x


def sp_from_log(t_sp, p_sp, v_sp):
    """sp_at for logged (or buffered) setpoints: the last one stamped at or before t (the first one before them all)."""
    tl = np.asarray(t_sp, float).tolist()
    last = len(tl) - 1

    def sp_at(t):
        # = int(np.clip(np.searchsorted(t_sp, t, side="right") - 1, 0, len(t_sp) - 1)) on the sorted times, by bisect
        # (2026-12-06, go-node-speed-hilk 3.2; test_px4cl_fast checks the index on random cases)
        j = min(max(bisect.bisect_right(tl, t) - 1, 0), last)
        return p_sp[j], v_sp[j]
    return sp_at
