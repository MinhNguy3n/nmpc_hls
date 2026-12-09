"""Run supervisor shared by every controller (B0, the NMPC-generated setpoints, the checks). Plain Python.
SITL; mockup sniff-drone constants.

Phases (set by the node): preflight -> takeoff -> hover_start -> active -> hold_end -> land -> done.
Checks, from hover_start on (geofence, tilt) and from takeoff on (staleness):
  geofence   the position (arena frame) outside FENCE (1.0 m inside the nets, z 0.5-3.0 m)
  tilt       roll/pitch tilt above TILT_ENVELOPE_DEG (10 deg, amendment B.1: the provisional model envelope)
  stale      the mocap pose (capture stamp, as the companion sees it) older than T_FRESH, or no PX4 odometry
             for longer than T_ODOM, or an invalid bridge state
  deadline   reported by the node (NMPC: the plan for t_apply not ready by t_apply)
  safety     (layer 2, 2026-11-24 supervisor decision) the predicted stop point reaches the net: per face (four side
             nets, the ceiling net, the floor), with x the position along the face's outward normal and v_out the
             outward speed:  trip if  x + K_B * max(v_out, 0) + MARGIN >= x_net - R_DRONE.  K_B is the measured hold
             overshoot per unit speed (0.92 s, S5a model fitted on S1; the vertical value until the S5a z excitation
             measures it, as it is the larger), R_DRONE 0.38 m, MARGIN 0.10 m. Logged as a safety trip, separately
             from fence crossings (layer 1, the validity fence above, unchanged).
Net contact (a crash) is detected from Gazebo truth (net_contact) in the node and in the analysis: 0 required.
Any failure is latched: HOLD (position = current estimate, velocity 0) for HOLD_S, then LAND; the trial is
marked failed with the reason; there is no automatic re-arm (the node never re-arms after a failure).
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math

import numpy as np

import references as REF

TILT_ENVELOPE_DEG = 10.0
T_FRESH = 0.1          # s, PLACEHOLDER_ from app/rc_car/params/command_chain.yaml (command_mux T_fresh)
T_ODOM = 0.1           # s, PX4 odometry (100 Hz) silent for 10 periods
HOLD_S = 2.0
K_B_XY = 0.92          # s, hold overshoot per unit speed (S5a model fitted on the S1 logs; S1 log: 0.44 m from 0.56 m/s)
K_B_Z = 0.92           # s, PLACEHOLDER until the S5a z excitation (the horizontal value is the larger, decision)
R_DRONE = 0.38         # m, drone radius to the nets (rotor tips + prop)
SAFETY_MARGIN = 0.10   # m, fixed in the 2026-11-24 supervisor decision
NETS = {"east": (0, +1, REF.ARENA["x"][1]), "west": (0, -1, -REF.ARENA["x"][0]),
        "north": (1, +1, REF.ARENA["y"][1]), "south": (1, -1, -REF.ARENA["y"][0]),
        "ceiling": (2, +1, REF.ARENA["net_height"]), "floor": (2, -1, 0.0)}   # face: (axis, normal sign, x_net)


def safety_margins(x) -> dict:
    """Per face: (x_net - R_DRONE) - (x + K_B max(v_out, 0) + MARGIN); <= 0 means trip."""
    x = np.asarray(x, float)
    out = {}
    for face, (ax, sg, xnet) in NETS.items():
        pos = sg * x[ax]
        v_out = max(sg * x[6 + ax], 0.0)
        kb = K_B_Z if ax == 2 else K_B_XY
        out[face] = (xnet - R_DRONE) - (pos + kb * v_out + SAFETY_MARGIN)
    return out


def net_contact(p) -> list[str]:
    """Faces whose net the drone touches (distance from its centre to the net plane below R_DRONE); the floor is
    not a net (take-off and landing)."""
    p = np.asarray(p, float)
    return [f for f, (ax, sg, xnet) in NETS.items() if f != "floor" and xnet - sg * p[ax] < R_DRONE]


def tilt_deg(phi: float, theta: float) -> float:
    """Angle between body z and world z for R = Rz Ry Rx."""
    return math.degrees(math.acos(max(-1.0, min(1.0, math.cos(phi) * math.cos(theta)))))


@dataclass
class Supervisor:
    failed: bool = False
    reasons: list = field(default_factory=list)
    fail_t: float | None = None
    min_fence_margin: float = math.inf
    min_safety_margin: float = math.inf
    max_tilt_deg: float = 0.0
    counts: dict = field(default_factory=lambda: {"geofence": 0, "tilt": 0, "stale": 0, "deadline": 0, "safety": 0})

    def fail(self, t: float, kind: str, detail: str) -> None:
        self.counts[kind] = self.counts.get(kind, 0) + 1
        if not self.failed:
            self.failed, self.fail_t = True, t
            self.reasons.append(f"{kind}: {detail} at t={t:.3f}")

    def check(self, t: float, phase: str, x, valid: bool, mocap_age: float, odom_age: float) -> str:
        """Returns the action: 'ok', 'hold' or 'land'."""
        if phase in ("takeoff", "hover_start", "active", "hold_end"):
            if not valid:
                self.fail(t, "stale", "invalid bridge state")
            elif mocap_age > T_FRESH:
                self.fail(t, "stale", f"mocap age {mocap_age:.3f} s > {T_FRESH}")
            elif odom_age > T_ODOM:
                self.fail(t, "stale", f"odometry age {odom_age:.3f} s > {T_ODOM}")
        if phase in ("hover_start", "active") and valid:
            x = np.asarray(x, float)
            m = REF.fence_margin(x[0:3])
            tl = tilt_deg(x[3], x[4])
            self.min_fence_margin = min(self.min_fence_margin, m)
            self.max_tilt_deg = max(self.max_tilt_deg, tl)
            if m < 0:
                self.fail(t, "geofence", f"margin {m:.3f} m")
            sm = safety_margins(x)
            face = min(sm, key=sm.get)
            self.min_safety_margin = min(self.min_safety_margin, sm[face])
            if sm[face] <= 0:
                self.fail(t, "safety", f"predicted stop at the {face} net (margin {sm[face]:.3f} m)")
            if tl > TILT_ENVELOPE_DEG:
                self.fail(t, "tilt", f"{tl:.2f} deg > {TILT_ENVELOPE_DEG}")
        if not self.failed:
            return "ok"
        return "hold" if t - self.fail_t < HOLD_S else "land"

    def check_lean(self, t: float, phase: str, x9, valid: bool, mocap_age: float, odom_age: float) -> str:
        """check() in plain floats (2026-12-07, go-callbacks-vehicle-bench 2): x9 = (p, phi theta psi, v) as floats;
        the same decisions and margins (the same operations as REF.fence_margin, tilt_deg and safety_margins)."""
        if phase in ("takeoff", "hover_start", "active", "hold_end"):
            if not valid:
                self.fail(t, "stale", "invalid bridge state")
            elif mocap_age > T_FRESH:
                self.fail(t, "stale", f"mocap age {mocap_age:.3f} s > {T_FRESH}")
            elif odom_age > T_ODOM:
                self.fail(t, "stale", f"odometry age {odom_age:.3f} s > {T_ODOM}")
        if phase in ("hover_start", "active") and valid:
            fx, fy, fz = REF.FENCE["x"], REF.FENCE["y"], REF.FENCE["z"]
            m = float(min([x9[0] - fx[0], fx[1] - x9[0], x9[1] - fy[0], fy[1] - x9[1], x9[2] - fz[0], fz[1] - x9[2]]))
            tl = tilt_deg(x9[3], x9[4])
            self.min_fence_margin = min(self.min_fence_margin, m)
            self.max_tilt_deg = max(self.max_tilt_deg, tl)
            if m < 0:
                self.fail(t, "geofence", f"margin {m:.3f} m")
            sm = {}
            for face, (ax, sg, xnet) in NETS.items():
                v_out = max(sg * x9[6 + ax], 0.0)
                sm[face] = (xnet - R_DRONE) - (sg * x9[ax] + (K_B_Z if ax == 2 else K_B_XY) * v_out + SAFETY_MARGIN)
            face = min(sm, key=sm.get)
            self.min_safety_margin = min(self.min_safety_margin, sm[face])
            if sm[face] <= 0:
                self.fail(t, "safety", f"predicted stop at the {face} net (margin {sm[face]:.3f} m)")
            if tl > TILT_ENVELOPE_DEG:
                self.fail(t, "tilt", f"{tl:.2f} deg > {TILT_ENVELOPE_DEG}")
        if not self.failed:
            return "ok"
        return "hold" if t - self.fail_t < HOLD_S else "land"

    def deadline_missed(self, t: float, detail: str) -> None:
        self.fail(t, "deadline", detail)
