"""Arena references R1 and R2 (S2). SITL; mockup sniff-drone constants.

Frame: the ARENA frame = the solver's world frame: ENU (x east, y north, z up), origin at the centre of the
arena floor (7 m in x, 8 m in y). Yaw is about z up, counter-clockwise from +x (the solver's psi).

  R1  circle of radius 2.0 m about the arena centre at z = 1.5 m, 20 s per lap, two laps, counter-clockwise
      seen from above, starting at (2, 0, 1.5)
  R2  the same circle with a helix: z from 1.0 m to 2.5 m linearly over the two laps
Yaw modes: "tangent" (psi = travel direction, unwrapped, as the solver needs it; wrap it for PX4) and
"constant" (psi = the tangent heading at the start, pi/2).
Before t = 0 the reference is the start point at rest; after the end it is the end point at rest.
Tangential speed: 2 pi 2.0 / 20 = 0.628 m/s; centripetal acceleration 0.197 m/s^2 (about 1.2 deg of tilt).
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

RADIUS = 2.0
LAP_S = 20.0
LAPS = 2
Z_R1 = 1.5
Z_R2 = (1.0, 2.5)
OMEGA = 2 * math.pi / LAP_S
DURATION = LAPS * LAP_S
NAMES = ("R1", "R2")

ARENA = {"x": (-3.5, 3.5), "y": (-4.0, 4.0), "net_height": 5.0}
FENCE_MARGIN = 1.0
FENCE = {"x": (ARENA["x"][0] + FENCE_MARGIN, ARENA["x"][1] - FENCE_MARGIN),
         "y": (ARENA["y"][0] + FENCE_MARGIN, ARENA["y"][1] - FENCE_MARGIN), "z": (0.5, 3.0)}


@dataclass(frozen=True)
class RefPoint:
    p: np.ndarray        # position (3), arena frame
    v: np.ndarray        # velocity (3)
    a: np.ndarray        # acceleration (3)
    yaw: float           # unwrapped, arena frame
    yaw_rate: float


def _z(name: str, tc: float) -> tuple[float, float]:
    if name == "R1":
        return Z_R1, 0.0
    z0, z1 = Z_R2
    rate = (z1 - z0) / DURATION
    return z0 + rate * tc, rate


def ref_at(name: str, t: float, yaw_mode: str = "tangent") -> RefPoint:
    if name not in NAMES:
        raise ValueError(name)
    tc = min(max(t, 0.0), DURATION)
    moving = 0.0 <= t <= DURATION
    a = OMEGA * tc
    z, zd = _z(name, tc)
    p = np.array([RADIUS * math.cos(a), RADIUS * math.sin(a), z])
    if moving:
        v = np.array([-RADIUS * OMEGA * math.sin(a), RADIUS * OMEGA * math.cos(a), zd])
        acc = np.array([-RADIUS * OMEGA ** 2 * math.cos(a), -RADIUS * OMEGA ** 2 * math.sin(a), 0.0])
    else:
        v, acc = np.zeros(3), np.zeros(3)
    if yaw_mode == "tangent":
        yaw, yaw_rate = a + math.pi / 2, (OMEGA if moving else 0.0)
    elif yaw_mode == "constant":
        yaw, yaw_rate = math.pi / 2, 0.0
    else:
        raise ValueError(yaw_mode)
    return RefPoint(p, v, acc, yaw, yaw_rate)


def ref_p(name: str, t: float) -> tuple[float, float, float]:
    """ref_at(name, t).p as plain floats, by the same operations (2026-12-06, go-node-speed-hilk 3.2: the node's tick
    needs only the position; test_references_fast checks equality bit for bit)."""
    if name not in NAMES:
        raise ValueError(name)
    tc = min(max(t, 0.0), DURATION)
    a = OMEGA * tc
    z, _ = _z(name, tc)
    return RADIUS * math.cos(a), RADIUS * math.sin(a), z


def ref_yaw(name: str, t: float, yaw_mode: str = "tangent") -> float:
    """ref_at(name, t, yaw_mode).yaw by the same operations (2026-12-07, go-callbacks-vehicle-bench 2: the node's
    stream needs only the yaw; test_state_bridge_lean checks equality bit for bit)."""
    if name not in NAMES:
        raise ValueError(name)
    tc = min(max(t, 0.0), DURATION)
    a = OMEGA * tc
    if yaw_mode == "tangent":
        return a + math.pi / 2
    if yaw_mode == "constant":
        return math.pi / 2
    raise ValueError(yaw_mode)


def solver_xref(name: str, t0: float, horizon: int, ts: float, yaw_mode: str = "tangent") -> np.ndarray:
    """(horizon, 12) solver reference for stages t0 + (i+1) ts: position, angles (0, 0, psi), velocity,
    Euler-angle rates (0, 0, psi_dot), as quadrotor.reference_horizon lays it out."""
    out = np.zeros((horizon, 12))
    for i in range(horizon):
        r = ref_at(name, t0 + (i + 1) * ts, yaw_mode)
        out[i, 0:3] = r.p
        out[i, 5] = r.yaw
        out[i, 6:9] = r.v
        out[i, 11] = r.yaw_rate
    return out


def fence_margin(p) -> float:
    """Smallest distance (m) from p to the geofence faces; negative = outside."""
    p = np.asarray(p, float)
    m = [p[0] - FENCE["x"][0], FENCE["x"][1] - p[0], p[1] - FENCE["y"][0], FENCE["y"][1] - p[1],
         p[2] - FENCE["z"][0], FENCE["z"][1] - p[2]]
    return float(min(m))


def path_errors(name: str, t: float, p, yaw_mode: str = "tangent") -> dict:
    """Error of position p against the reference at time t: 3-D, along-track (signed, along the reference
    velocity direction) and cross-track (the rest)."""
    r = ref_at(name, t, yaw_mode)
    e = np.asarray(p, float) - r.p
    speed = np.linalg.norm(r.v)
    if speed > 1e-9:
        tang = r.v / speed
        along = float(e @ tang)
        cross = float(np.linalg.norm(e - along * tang))
    else:
        along, cross = 0.0, float(np.linalg.norm(e))
    return {"e3d": float(np.linalg.norm(e)), "along": along, "cross": cross}
