"""State bridge between PX4 (uXRCE-DDS VehicleOdometry) and the solver's state (S2). Plain Python, tested in
test_state_bridge.py. SITL; mockup sniff-drone constants.

PX4 side (v1.17, msg/versioned/VehicleOdometry.msg):
  pose_frame 1 = NED (2 = FRD with arbitrary heading: rejected here); position [m] in it;
  q = [w, x, y, z], Hamilton, passive rotation from body FRD to the pose frame;
  velocity_frame 1 = NED, 3 = body FRD (both handled; 2 = FRD rejected);
  angular_velocity [rad/s] in body FRD; timestamp / timestamp_sample in us (PX4 time).
Solver side (hls_sniffbot.hpp): world = arena ENU (z up), body FLU, R = Rz(psi) Ry(theta) Rx(phi),
  state [x, y, z, phi, theta, psi, xd, yd, zd, phid, thetad, psid] with EULER-ANGLE RATES:
  omega_body_FLU = W(phi, theta) eta_dot, W = [[1, 0, -s_theta], [0, c_phi, s_phi c_theta], [0, -s_phi, c_phi c_theta]].
Frame maps: NED <-> ENU swaps x and y and negates z (T, its own inverse); FRD <-> FLU negates y and z (F).
  R_enu_flu = T R_ned_frd F.  Yaw: psi_ned = pi/2 - psi_enu (same heading, both measured to the body x axis).
The arena frame is assumed to be PX4's local frame expressed in ENU (mocap fusion: the EKF's local frame is the
external-vision frame); checked against Gazebo ground truth in SITL (S2 axis check).
Near theta = +-90 deg (|cos theta| < 1e-3) W is singular: the Euler rates are NaN and the state is invalid.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

T = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])      # NED <-> ENU
F = np.diag([1.0, -1.0, -1.0])                                            # FRD <-> FLU
POSE_FRAME_NED, POSE_FRAME_FRD = 1, 2
VEL_FRAME_NED, VEL_FRAME_FRD, VEL_FRAME_BODY_FRD = 1, 2, 3
COS_THETA_MIN = 1e-3


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def quat_to_rot(q) -> np.ndarray:
    w, x, y, z = (float(v) for v in q)
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def rot_to_quat(R) -> np.ndarray:
    R = np.asarray(R, float)
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    return q if q[0] >= 0 else -q


def euler_zyx(R) -> tuple[float, float, float]:
    """(phi, theta, psi) with R = Rz(psi) Ry(theta) Rx(phi)."""
    R = np.asarray(R, float)
    theta = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    phi = math.atan2(R[2, 1], R[2, 2])
    psi = math.atan2(R[1, 0], R[0, 0])
    return phi, theta, psi


def rot_zyx(phi, theta, psi) -> np.ndarray:
    cf, sf, ct, st, cp, sp = math.cos(phi), math.sin(phi), math.cos(theta), math.sin(theta), math.cos(psi), math.sin(psi)
    return (np.array([[cp, -sp, 0], [sp, cp, 0], [0, 0, 1]]) @ np.array([[ct, 0, st], [0, 1, 0], [-st, 0, ct]])
            @ np.array([[1, 0, 0], [0, cf, -sf], [0, sf, cf]]))


def euler_W(phi, theta) -> np.ndarray:
    cf, sf, ct, st = math.cos(phi), math.sin(phi), math.cos(theta), math.sin(theta)
    return np.array([[1, 0, -st], [0, cf, sf * ct], [0, -sf, cf * ct]])


def euler_rates(phi, theta, omega_flu) -> np.ndarray:
    if abs(math.cos(theta)) < COS_THETA_MIN:
        return np.full(3, np.nan)
    return np.linalg.solve(euler_W(phi, theta), np.asarray(omega_flu, float))


class YawUnwrapper:
    """Continuous yaw from a wrapped stream (the solver needs it unwrapped)."""

    def __init__(self):
        self.last = None

    def __call__(self, psi_wrapped: float) -> float:
        if self.last is None:
            self.last = psi_wrapped
        else:
            self.last = self.last + wrap_pi(psi_wrapped - self.last)
        return self.last


@dataclass
class BridgeState:
    x: np.ndarray            # solver state (12), arena frame, yaw unwrapped
    valid: bool
    reason: str
    t_us: int                # PX4 timestamp (us)
    t_sample_us: int


def odometry_to_state(pose_frame: int, position, q, velocity_frame: int, velocity, angular_velocity,
                      unwrap: YawUnwrapper | None = None, t_us: int = 0, t_sample_us: int = 0) -> BridgeState:
    """PX4 VehicleOdometry fields -> the solver's 12 states."""
    if pose_frame != POSE_FRAME_NED:
        return BridgeState(np.full(12, np.nan), False, f"pose_frame {pose_frame} not NED", t_us, t_sample_us)
    vals = np.concatenate([np.asarray(position, float), np.asarray(q, float), np.asarray(velocity, float),
                           np.asarray(angular_velocity, float)])
    if not np.all(np.isfinite(vals)):
        return BridgeState(np.full(12, np.nan), False, "non-finite odometry field", t_us, t_sample_us)
    R_ned_frd = quat_to_rot(q)
    R_enu_flu = T @ R_ned_frd @ F
    phi, theta, psi = euler_zyx(R_enu_flu)
    pos = T @ np.asarray(position, float)
    if velocity_frame == VEL_FRAME_NED:
        vel = T @ np.asarray(velocity, float)
    elif velocity_frame == VEL_FRAME_BODY_FRD:
        vel = T @ (R_ned_frd @ np.asarray(velocity, float))
    else:
        return BridgeState(np.full(12, np.nan), False, f"velocity_frame {velocity_frame} unsupported", t_us, t_sample_us)
    omega_flu = F @ np.asarray(angular_velocity, float)
    rates = euler_rates(phi, theta, omega_flu)
    if not np.all(np.isfinite(rates)):
        return BridgeState(np.full(12, np.nan), False, "Euler singularity (|cos theta| < 1e-3)", t_us, t_sample_us)
    psi_u = unwrap(psi) if unwrap is not None else psi
    x = np.concatenate([pos, [phi, theta, psi_u], vel, rates])
    return BridgeState(x, True, "", t_us, t_sample_us)


def state_to_odometry(x) -> dict:
    """Inverse of odometry_to_state (tests, mocap emulation): solver state -> NED position, q FRD->NED,
    NED velocity, body FRD rates."""
    x = np.asarray(x, float)
    R_enu_flu = rot_zyx(x[3], x[4], x[5])
    R_ned_frd = T @ R_enu_flu @ F
    omega_flu = euler_W(x[3], x[4]) @ x[9:12]
    return {"position": T @ x[0:3], "q": rot_to_quat(R_ned_frd), "velocity": T @ x[6:9],
            "angular_velocity": F @ omega_flu}


def enu_pose_to_ned(p_enu, q_enu_flu) -> tuple[np.ndarray, np.ndarray]:
    """Arena pose (position, quaternion FLU->ENU) -> PX4 NED position and quaternion FRD->NED (mocap)."""
    R_ned_frd = T @ quat_to_rot(q_enu_flu) @ F
    return T @ np.asarray(p_enu, float), rot_to_quat(R_ned_frd)


def setpoint_to_ned(p_enu, v_enu, yaw_enu: float) -> tuple[np.ndarray, np.ndarray, float]:
    """Solver/arena setpoint -> PX4 TrajectorySetpoint fields (NED position, NED velocity, yaw wrapped)."""
    return T @ np.asarray(p_enu, float), T @ np.asarray(v_enu, float), wrap_pi(math.pi / 2 - yaw_enu)


def yaw_ned_to_enu(yaw_ned: float) -> float:
    return wrap_pi(math.pi / 2 - yaw_ned)


def extrapolate(x, dt: float) -> np.ndarray:
    """Amendment A: measured state extrapolated by dt: position from velocity, Euler angles from the Euler-angle
    rates, velocities and rates held constant."""
    x = np.asarray(x, float).copy()
    x[0:3] += x[6:9] * dt
    x[3:6] += x[9:12] * dt
    return x


# ---------------------------------------------------------------------------------------------------------------------
# (2026-12-07, go-callbacks-vehicle-bench section 2) the lean odometry path for the node's --lean-callbacks: the same
# values as odometry_to_state, bit for bit, at a fraction of the cost. The NED<->ENU and FRD<->FLU products are
# evaluated in plain floats: T and F have one nonzero (+-1) per row and column, so every entry of T @ M, M @ F and
# T @ v is one exact term plus terms 0.0 * m, whose sum is the same in any order; numpy's product loops start from
# +0.0, so an all-zero entry is +0.0 (a -0.0 input gives +0.0: the edge-case test checks it), as here. The Euler-angle rates (np.linalg.solve) are computed only when the full state is read (.x).

_TL = [[float(v) for v in row] for row in T]
_FL = [[float(v) for v in row] for row in F]


def _mm3(A, B):
    return [[0.0 + A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j] for j in range(3)] for i in range(3)]


def _mv3(A, v):
    return [0.0 + A[i][0] * v[0] + A[i][1] * v[1] + A[i][2] * v[2] for i in range(3)]


class LeanState:
    """odometry_lean's result: BridgeState's fields; x (the full 12 states, rates included) on first use; x_lean
    (the same array with the rates left NaN) for readers that never use them (the supervisor, the stream)."""
    __slots__ = ("valid", "reason", "t_us", "t_sample_us", "pos", "ang", "vel", "_angvel", "_x", "_xl")

    def __init__(self, valid, reason, t_us, t_sample_us, pos=None, ang=None, vel=None, angvel=None):
        self.valid, self.reason, self.t_us, self.t_sample_us = valid, reason, t_us, t_sample_us
        self.pos, self.ang, self.vel, self._angvel = pos, ang, vel, angvel
        self._x = self._xl = None
        if not valid:
            self._x = self._xl = np.full(12, np.nan)

    @property
    def x(self) -> np.ndarray:
        if self._x is None:
            phi, theta, psi_u = self.ang
            rates = euler_rates(phi, theta, F @ np.asarray(self._angvel, float))   # (as odometry_to_state)
            self._x = np.concatenate([np.array(self.pos), [phi, theta, psi_u], np.array(self.vel), rates])
        return self._x

    @property
    def x9(self) -> tuple:
        """(p, phi theta psi_u, v) as floats (valid states only)."""
        return (*self.pos, *self.ang, *self.vel)

    @property
    def x_lean(self) -> np.ndarray:
        if self._xl is None:
            self._xl = np.array([*self.pos, *self.ang, *self.vel, np.nan, np.nan, np.nan])
        return self._xl


def odometry_lean(pose_frame: int, position, q, velocity_frame: int, velocity, angular_velocity,
                  unwrap: YawUnwrapper | None = None, t_us: int = 0, t_sample_us: int = 0):
    """odometry_to_state, lean (see above); a body-frame velocity falls back to odometry_to_state."""
    if pose_frame != POSE_FRAME_NED:
        return LeanState(False, f"pose_frame {pose_frame} not NED", t_us, t_sample_us)
    if velocity_frame != VEL_FRAME_NED:
        return odometry_to_state(pose_frame, position, q, velocity_frame, velocity, angular_velocity, unwrap, t_us,
                                 t_sample_us)
    p = [float(v) for v in position]
    qq = [float(v) for v in q]
    vv = [float(v) for v in velocity]
    w = [float(v) for v in angular_velocity]
    if not all(math.isfinite(v) for v in (*p, *qq, *vv, *w)):
        return LeanState(False, "non-finite odometry field", t_us, t_sample_us)
    R = quat_to_rot(qq).tolist()                               # (the same floats as the array odometry_to_state uses)
    Re = _mm3(_mm3(_TL, R), _FL)                               # T @ R @ F
    theta = math.asin(max(-1.0, min(1.0, -Re[2][0])))          # euler_zyx
    phi = math.atan2(Re[2][1], Re[2][2])
    psi = math.atan2(Re[1][0], Re[0][0])
    if abs(math.cos(theta)) < COS_THETA_MIN:                   # euler_rates' singular case (its NaN rates)
        return LeanState(False, "Euler singularity (|cos theta| < 1e-3)", t_us, t_sample_us)
    psi_u = unwrap(psi) if unwrap is not None else psi
    return LeanState(True, "", t_us, t_sample_us, tuple(_mv3(_TL, p)), (phi, theta, psi_u), tuple(_mv3(_TL, vv)), w)


def setpoint_to_ned_lean(p_enu, v_enu, yaw_enu: float):
    """setpoint_to_ned in plain floats (the same values, as above): (position, velocity) as lists, yaw."""
    return (_mv3(_TL, [float(v) for v in p_enu]), _mv3(_TL, [float(v) for v in v_enu]),
            wrap_pi(math.pi / 2 - yaw_enu))
