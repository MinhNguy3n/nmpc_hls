"""Two quadrotor models driven by per-rotor thrusts w (N), in the solver's state convention (S1 open-loop check).

State (hls_sniffbot.hpp / quadrotor.py): [x, y, z, phi, theta, psi, xdot, ydot, zdot, phidot, thetadot, psidot],
world z up, R = Rz(psi) Ry(theta) Rx(phi), body FLU, the last three are EULER-ANGLE RATES.

  solver_derivative_w  the solver's model (quadrotor.py, double precision), driven by w. The model is affine in
                       w; quadrotor_derivative() clips its normalized input to +-100, so it is evaluated at in-box
                       inputs and extended affinely: the result is the model's equations without the input clip
                       (in_box() tells whether w is inside the solver's input box).
  rigid_derivative_w   exact rigid-body physics with the same constants (what Gazebo integrates):
                       omega_body = W(eta) eta_dot, I omega_dot = tau - omega x I omega, tau = sum r_i x F_i + yaw
                       reaction. Differs from the solver's model in the rotational part whenever the angles or
                       rates are non-zero (the model uses J = W^T I W with tau_B as the generalized torque, and
                       other rate terms; see test_gen_drone_model.py and the S1 reply).
"""

from __future__ import annotations

from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "kria-pynq"))
import quadrotor as Q  # noqa: E402

# Solver constants (hls_sniffbot.hpp)
M_MMA = np.array([[1, 1, 1, 1], [0, -1, 0, 1], [-1, 0, 1, 0], [-1, 1, -1, 1]], float)
B_HOVER = 4.905
L_ARM, KF, KM = 0.25, 1.0, 0.2
U_SCALE = np.array([0.15, 0.03, 0.03, 0.03])          # normalized -> physical (quadrotor.py)
PARAM = np.array([KF, L_ARM * KF, L_ARM * KF, KM])     # physical = u_param * PARAM
MASS, G = 2.0, 9.81
INERTIA = np.diag([1.2, 1.2, 2.3])
ROTOR_FLU = np.array([[L_ARM, 0, 0], [0, -L_ARM, 0], [-L_ARM, 0, 0], [0, L_ARM, 0]], float)
YAW_SIGN = np.array([-1.0, 1.0, -1.0, 1.0])            # reaction torque about +z_up per unit thrust / kM


def u_of_w(w) -> np.ndarray:
    """Normalized solver input that produces per-rotor thrusts w (inverse of the solver's mixer)."""
    u_param = M_MMA @ (np.asarray(w, float) - B_HOVER)
    return u_param * PARAM / U_SCALE


def in_box(w) -> bool:
    return bool(np.all(np.abs(u_of_w(w)) <= 100.0 + 1e-9))


def solver_derivative_w(x, w) -> np.ndarray:
    x = np.asarray(x, float)
    u = u_of_w(w)
    f0 = Q.quadrotor_derivative(x, np.zeros(4))
    out = f0.copy()
    for j in range(4):                                # affine in u: f(u) = f(0) + sum_j u_j (f(e_j) - f(0))
        e = np.zeros(4)
        e[j] = 1.0
        out += u[j] * (Q.quadrotor_derivative(x, e) - f0)
    return out


def euler_W(phi, theta):
    cf, sf, ct, st = np.cos(phi), np.sin(phi), np.cos(theta), np.sin(theta)
    return np.array([[1, 0, -st], [0, cf, sf * ct], [0, -sf, cf * ct]])


def rotation(phi, theta, psi):
    cf, sf, ct, st, cp, sp = np.cos(phi), np.sin(phi), np.cos(theta), np.sin(theta), np.cos(psi), np.sin(psi)
    return (np.array([[cp, -sp, 0], [sp, cp, 0], [0, 0, 1]]) @ np.array([[ct, 0, st], [0, 1, 0], [-st, 0, ct]])
            @ np.array([[1, 0, 0], [0, cf, -sf], [0, sf, cf]]))


def body_torque(w) -> np.ndarray:
    w = np.asarray(w, float)
    return sum(np.cross(ROTOR_FLU[i], [0.0, 0.0, w[i]]) for i in range(4)) + np.array([0, 0, KM * (YAW_SIGN @ w)])


def rigid_derivative_w(x, w, g: float = G) -> np.ndarray:
    x = np.asarray(x, float)
    w = np.asarray(w, float)
    phi, th, psi = x[3:6]
    eta_d = x[9:12]
    acc = rotation(phi, th, psi) @ np.array([0.0, 0.0, w.sum()]) / MASS - np.array([0.0, 0.0, g])
    W = euler_W(phi, th)
    cf, sf, ct, st = np.cos(phi), np.sin(phi), np.cos(th), np.sin(th)
    pd, td, _ = eta_d
    Wd = np.array([[0, 0, -ct * td], [0, -sf * pd, cf * ct * pd - sf * st * td], [0, -cf * pd, -sf * ct * pd - cf * st * td]])
    om = W @ eta_d
    omd = np.linalg.solve(INERTIA, body_torque(w) - np.cross(om, INERTIA @ om))
    eta_dd = np.linalg.solve(W, omd - Wd @ eta_d)
    return np.concatenate([x[6:9], eta_d, acc, eta_dd])


def rk4(f, x, w, h):
    k1 = f(x, w)
    k2 = f(x + h / 2 * k1, w)
    k3 = f(x + h / 2 * k2, w)
    k4 = f(x + h * k3, w)
    return x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
