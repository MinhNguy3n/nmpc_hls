"""The PX4CL solver form in plain Python floats (2026-12-06, go-node-speed-hilk 3.2: how the node computes, not what).

Bit-identical to px4cl_model.derivative_solver / solver_stage / solver_rollout and state_est.propagate (the numpy
reference, unchanged): the same IEEE double operations in the same order, element by element (numpy's elementwise
float64 + - * / are the same operations; no fused multiply-add; math.hypot as in accel_command). What changes is the
per-call cost: no small-array allocation, np.r_ or np.asarray per derivative. test_px4cl_fast.py checks equality
bit for bit on random and recorded inputs; the node replay's identity rule checks it on every replayed tick.
Reads the active model point (px4cl_model.U_SCALE, SOLVER) at each call, as the reference does.
"""

from __future__ import annotations

import math

import numpy as np

import px4cl_model as M


def _consts():
    P, s = M.SOLVER, M.U_SCALE
    return (float(s[0]), float(s[1]), float(s[2]), P.Kp_xy, P.Kp_z, P.Kv_xy, P.Kv_z, P.Kd_xy, P.Kd_z, P.a_xy_max,
            P.a_z_dn, P.a_z_up, P.tau_xy)


def _deriv(x, u0, u1, u2, c):
    """derivative_solver(x, u_norm) with u = u_norm * U_SCALE already applied (u0, u1, u2)."""
    _, _, _, kpxy, kpz, kvxy, kvz, kdxy, kdz, amax, adn, aup, tau = c
    x0, x1, x2, x3, x4, x5, x6, x7, _x8, x9, x10, x11 = x
    vt0 = u0 + kpxy * (x9 - x0)                       # v_tot = u + kp * (psp - p)
    vt1 = u1 + kpxy * (x10 - x1)
    vt2 = u2 + kpz * (x11 - x2)
    a0 = kvxy * (vt0 - x3) - kdxy * x6                # a_cmd = kv * (v_tot - v) - kd * a, a = [x6, x7, 0.0]
    a1 = kvxy * (vt1 - x4) - kdxy * x7
    a2 = kvz * (vt2 - x5) - kdz * 0.0
    n = math.hypot(a0, a1)
    if n > amax:
        f = amax / n
        a0 = a0 * f
        a1 = a1 * f
    a2 = min(max(a2, -adn), aup)
    return (x3, x4, x5, x6, x7, a2, (a0 - x6) / tau, (a1 - x7) / tau, 0.0, u0, u1, u2)


def _rk4(x, u0, u1, u2, c, h, zero_psp: bool):
    """x + h/6 (k1 + 2 k2 + 2 k3 + k4) as the reference writes it, unrolled (generated; same operations in the same
    order as an elementwise numpy expression); zero_psp: k[9:12] = 0 (state_est.propagate)."""
    h2, h6 = h / 2, h / 6
    x0, x1, x2, x3, x4, x5, x6, x7, x8, x9, x10, x11 = x
    a0, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11 = _deriv((x0, x1, x2, x3, x4, x5, x6, x7, x8, x9, x10, x11), u0, u1, u2, c)
    if zero_psp:
        a9 = a10 = a11 = 0.0
    y0 = x0 + h2 * a0
    y1 = x1 + h2 * a1
    y2 = x2 + h2 * a2
    y3 = x3 + h2 * a3
    y4 = x4 + h2 * a4
    y5 = x5 + h2 * a5
    y6 = x6 + h2 * a6
    y7 = x7 + h2 * a7
    y8 = x8 + h2 * a8
    y9 = x9 + h2 * a9
    y10 = x10 + h2 * a10
    y11 = x11 + h2 * a11
    b0, b1, b2, b3, b4, b5, b6, b7, b8, b9, b10, b11 = _deriv((y0, y1, y2, y3, y4, y5, y6, y7, y8, y9, y10, y11), u0, u1, u2, c)
    if zero_psp:
        b9 = b10 = b11 = 0.0
    y0 = x0 + h2 * b0
    y1 = x1 + h2 * b1
    y2 = x2 + h2 * b2
    y3 = x3 + h2 * b3
    y4 = x4 + h2 * b4
    y5 = x5 + h2 * b5
    y6 = x6 + h2 * b6
    y7 = x7 + h2 * b7
    y8 = x8 + h2 * b8
    y9 = x9 + h2 * b9
    y10 = x10 + h2 * b10
    y11 = x11 + h2 * b11
    d0, d1, d2, d3, d4, d5, d6, d7, d8, d9, d10, d11 = _deriv((y0, y1, y2, y3, y4, y5, y6, y7, y8, y9, y10, y11), u0, u1, u2, c)
    if zero_psp:
        d9 = d10 = d11 = 0.0
    y0 = x0 + h * d0
    y1 = x1 + h * d1
    y2 = x2 + h * d2
    y3 = x3 + h * d3
    y4 = x4 + h * d4
    y5 = x5 + h * d5
    y6 = x6 + h * d6
    y7 = x7 + h * d7
    y8 = x8 + h * d8
    y9 = x9 + h * d9
    y10 = x10 + h * d10
    y11 = x11 + h * d11
    e0, e1, e2, e3, e4, e5, e6, e7, e8, e9, e10, e11 = _deriv((y0, y1, y2, y3, y4, y5, y6, y7, y8, y9, y10, y11), u0, u1, u2, c)
    if zero_psp:
        e9 = e10 = e11 = 0.0
    return (x0 + h6 * (((a0 + 2 * b0) + 2 * d0) + e0), x1 + h6 * (((a1 + 2 * b1) + 2 * d1) + e1), x2 + h6 * (((a2 + 2 * b2) + 2 * d2) + e2), x3 + h6 * (((a3 + 2 * b3) + 2 * d3) + e3), x4 + h6 * (((a4 + 2 * b4) + 2 * d4) + e4), x5 + h6 * (((a5 + 2 * b5) + 2 * d5) + e5), x6 + h6 * (((a6 + 2 * b6) + 2 * d6) + e6), x7 + h6 * (((a7 + 2 * b7) + 2 * d7) + e7), x8 + h6 * (((a8 + 2 * b8) + 2 * d8) + e8), x9 + h6 * (((a9 + 2 * b9) + 2 * d9) + e9), x10 + h6 * (((a10 + 2 * b10) + 2 * d10) + e10), x11 + h6 * (((a11 + 2 * b11) + 2 * d11) + e11))


_FMAX = float(np.finfo(np.float64).max)


def _nan_to_num(v: float) -> float:
    """np.nan_to_num for one float64: nan -> 0.0, +inf -> the largest double, -inf -> its negative."""
    if v != v:
        return 0.0
    if v == math.inf:
        return _FMAX
    if v == -math.inf:
        return -_FMAX
    return v


def solver_rollout(x0, useq_norm, ts: float = 0.05) -> np.ndarray:
    """= px4cl_model.solver_rollout (bit for bit)."""
    c = _consts()
    s0, s1, s2 = c[0], c[1], c[2]
    x = tuple(float(v) for v in np.asarray(x0, float))
    out = [x]
    for u in np.asarray(useq_norm, float).tolist():
        x = _rk4(x, u[0] * s0, u[1] * s1, u[2] * s2, c, ts, False)
        out.append(x)
    return np.array(out, float)


def propagate(x0, t0: float, t1: float, sp_at) -> np.ndarray:
    """= state_est.propagate (bit for bit): RK4 steps <= 10 ms, p_sp and v_sp of the setpoint in force at each step."""
    x = [float(v) for v in np.asarray(x0, float)]
    if t1 <= t0:
        return np.array(x, float)
    c = _consts()
    s = M.U_SCALE
    n = max(1, int(math.ceil((t1 - t0) / 0.01 - 1e-9)))
    h = (t1 - t0) / n
    for k in range(n):
        p_sp, v_sp = sp_at(t0 + k * h)
        x[9:12] = [float(v) for v in np.asarray(p_sp, float)]
        v0, v1, v2 = (_nan_to_num(float(v)) for v in np.asarray(v_sp, float))
        # as the reference: u_norm = nan_to_num(v_sp) / U_SCALE, then derivative_solver's u_norm * U_SCALE
        x = list(_rk4(tuple(x), (v0 / c[0]) * c[0], (v1 / c[1]) * c[1], (v2 / c[2]) * c[2], c, h, True))
    return np.array(x, float)
