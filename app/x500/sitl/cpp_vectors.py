#!/usr/bin/env python3
"""Bit-for-bit test vectors for the C++ core's Python/numpy arithmetic (go-cpp-node 2.2; docs/x500/cpp_node_plan.md
section 2.6), computed by THIS machine's Python and numpy (run it on the machine whose node is the reference):
math.hypot, np.interp (with exact hits, duplicates, the ends), wrap_pi, the request's %.9g, state_bridge.odometry_lean
on the recorded odometry of the bench inputs and edge cases, supervisor.tilt_deg, repr(float), the PX4CL rollout
(px4cl_fast.solver_rollout at x500_est_h0), T @ v (the lpos acceleration) and np.linalg.norm of 3-vectors.

    python3 cpp_vectors.py OUT.bin          then: x500_core_tests OUT.bin
"""
from __future__ import annotations

import math
from pathlib import Path
import struct
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import planner_cl as PC  # noqa: E402
import px4cl_fast as F  # noqa: E402
import state_bridge as B  # noqa: E402
import supervisor as SV  # noqa: E402


def d(*v) -> bytes:
    return struct.pack(f"<{len(v)}d", *[float(x) for x in v])


def rec(kind: int, payload: bytes) -> bytes:
    return bytes([kind]) + payload


def text(s: str) -> bytes:
    b = s.encode()
    return struct.pack("<I", len(b)) + b


def build(seed: int = 11) -> bytes:
    rng = np.random.default_rng(seed)
    out = bytearray()
    # 1 hypot
    xs = np.concatenate([rng.normal(0, 3, (20000, 2)), rng.normal(0, 1e-3, (5000, 2)), rng.uniform(-12, 12, (20000, 2)),
                         np.array([[0, 0], [-0.0, 0.0], [3, 4], [5e-324, 0], [1e300, 1e300], [np.inf, 1], [np.nan, 1]])])
    for a, b in xs:
        out += rec(1, d(a, b, math.hypot(a, b)))
    # 2 interp
    for _ in range(4000):
        n = int(rng.integers(1, 120))
        xp = np.sort(np.round(rng.uniform(0, 1, n), int(rng.integers(1, 4))))     # duplicates when rounded
        fp = rng.normal(0, 2, n)
        for x in (float(rng.uniform(-0.1, 1.1)), float(xp[int(rng.integers(0, n))]), float(xp[0]), float(xp[-1])):
            out += rec(2, d(x) + struct.pack("<I", n) + d(*xp) + d(*fp) + d(np.interp(x, xp, fp)))
    # 3 wrap_pi
    for a in [*rng.normal(0, 10, 20000), 0.0, -0.0, math.pi, -math.pi, 3 * math.pi, 1e-300]:
        out += rec(3, d(a, B.wrap_pi(float(a))))
    # 4 %.9g
    vals = [*rng.normal(0, 3, 20000), *rng.normal(0, 1e-6, 2000), *(10.0 ** rng.uniform(-12, 12, 2000)), 0.0, -0.0,
            1e-5, 123456789.0, 1234567890.0, 0.5, 6, 100.0, -100.0]
    for v in vals:
        out += rec(4, d(v) + text(f"{float(v):.9g}"))
    # 5 odometry_lean on recorded odometry (bench inputs) and edge cases
    rows = []
    for f in sorted((HERE.parent / "params" / "bench").glob("bench_hilw8_*.npz")):
        o = np.load(f)
        rows += [r for r, g in zip(o["odom_f"], o["odom"]) if g[3] > 0.5][:1500]
    z3 = np.zeros(3, np.float32)
    edge = [np.r_[z3, [1, 0, 0, 0], z3, z3], np.r_[[-0.0] * 3, [1, -0.0, -0.0, -0.0], [-0.0] * 3, [-0.0] * 3],
            np.r_[z3, [0, 0, 0, 1], z3, z3], np.r_[z3, [0, -0.0, -0.0, 1], [-0.0] * 3, z3],
            np.r_[z3, [math.cos(math.pi / 4), 0, math.sin(math.pi / 4), 0], z3, z3],
            np.r_[[np.nan] * 3, [1, 0, 0, 0], z3, z3]]
    for x in rng.normal(0, 1, (3000, 12)):
        x[4] = rng.choice([rng.uniform(-1.4, 1.4), math.pi / 2 - rng.uniform(0, 2e-3)])
        o = B.state_to_odometry(x)
        edge.append(np.r_[o["position"], o["q"], o["velocity"], o["angular_velocity"]].astype(np.float32))
    for r in [*rows, *edge]:
        r = np.asarray(r, np.float32).astype(np.float64)
        s = B.odometry_lean(1, r[0:3].astype(np.float32), r[3:7].astype(np.float32), 1, r[7:10].astype(np.float32),
                            r[10:13].astype(np.float32), None, 0, 0)
        ex = s.x9 if s.valid else (0.0,) * 9
        out += rec(5, d(*r) + d(1.0 if s.valid else 0.0) + d(*ex))
    # 11 odometry with a body-frame velocity (velocity_frame 3, BODY_FRD): odometry_lean falls back to
    # odometry_to_state, whose velocity is T @ (R_ned_frd @ v) by numpy matmul (go-cpp-board 2.2)
    for x in rng.normal(0, 1, (6000, 12)):
        x[3], x[5] = rng.uniform(-math.pi, math.pi, 2)
        x[4] = rng.uniform(-1.4, 1.4)
        o = B.state_to_odometry(x)
        vb = rng.normal(0, 1.5, 3) * (0.0 if rng.random() < 0.05 else 1.0)
        r = np.r_[o["position"], o["q"], vb, o["angular_velocity"]].astype(np.float32).astype(np.float64)
        s3 = B.odometry_lean(1, r[0:3].astype(np.float32), r[3:7].astype(np.float32), 3, r[7:10].astype(np.float32),
                             r[10:13].astype(np.float32), None, 0, 0)
        ex = tuple(s3.x[0:9]) if s3.valid else (0.0,) * 9
        out += rec(11, d(*r) + d(1.0 if s3.valid else 0.0) + d(*ex))
    # 6 tilt
    for phi, th in [*rng.normal(0, 0.2, (20000, 2)), (0.0, 0.0), (math.pi, 0.0), (np.nan, 0.0)]:
        out += rec(6, d(phi, th, SV.tilt_deg(float(phi), float(th))))
    # 7 repr
    for v in [*rng.normal(0, 3, 5000), *(10.0 ** rng.uniform(-8, 20, 3000)), 0.1, 0.03, 0.08, 10.0, 1e16, 1e-5, 2.5e-7,
              123456789012345678.0, 0.042, 0.046, 5.0]:
        out += rec(7, d(v) + text(repr(float(v))))
    # 8 rollout at x500_est_h0
    PC.use_point("x500_est_h0")
    for _ in range(400):
        x0 = rng.normal(0, 1, 12)
        x0[8] = 0.0
        u = rng.uniform(-100, 100, (25, 3))
        if rng.random() < 0.2:
            u *= 0.0
        st = F.solver_rollout(x0, u, 0.05)
        out += rec(8, d(*x0) + d(*u.ravel()) + d(*st.ravel()))
    # 9 T @ v (with signed zeros)
    for v in [*rng.normal(0, 2, (3000, 3)), (0.0, 0.0, 0.0), (-0.0, -0.0, -0.0), (0.0, -0.0, 0.0), (1.0, -0.0, -0.0)]:
        out += rec(9, d(*v) + d(*(B.T @ np.array(v, float))))
    # 10 np.linalg.norm (3)
    for v in [*rng.normal(0, 1, (20000, 3)), *rng.normal(0, 1e-3, (2000, 3)), (0.0, 0.0, 0.0), (-0.0, 0.0, -0.0)]:
        out += rec(10, d(*v, np.linalg.norm(np.asarray(v, float))))
    return bytes(out)


def main(argv=None) -> int:
    out = Path((argv or sys.argv[1:])[0])
    out.write_bytes(build())
    print(f"wrote {out} ({out.stat().st_size} bytes; numpy {np.__version__}, Python {sys.version.split()[0]})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
