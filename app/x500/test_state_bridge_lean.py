"""go-callbacks-vehicle-bench 2: the lean odometry and setpoint conversions (state_bridge.odometry_lean,
setpoint_to_ned_lean) give the same values as odometry_to_state / setpoint_to_ned, bit for bit (bytes compared, so
signed zeros count), on every odometry sample of the recorded HIL W8 flights and on edge cases."""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

import state_bridge as B

HERE = Path(__file__).resolve().parent
BENCH = sorted((HERE / "params/bench").glob("bench_hilw8_*.npz"))


def same(a, b) -> bool:
    a, b = np.asarray(a, float), np.asarray(b, float)
    return a.shape == b.shape and a.tobytes() == b.tobytes()


def fields(x):
    o = B.state_to_odometry(x)
    return (B.POSE_FRAME_NED, o["position"].astype(np.float32), o["q"].astype(np.float32), B.VEL_FRAME_NED,
            o["velocity"].astype(np.float32), o["angular_velocity"].astype(np.float32))


def check_pair(args, ua, ub, t=(5, 4)):
    ref = B.odometry_to_state(*args, ua, *t)
    new = B.odometry_lean(*args, ub, *t)
    assert ref.valid == new.valid and ref.reason == new.reason, (ref.reason, new.reason)
    assert (ref.t_us, ref.t_sample_us) == (new.t_us, new.t_sample_us)
    assert same(ref.x, new.x), (ref.x, new.x)
    if ref.valid:
        xl = new.x_lean
        assert same(xl[:9], ref.x[:9]) and np.all(np.isnan(xl[9:]))
    assert ua.last == ub.last or (ua.last is None and ub.last is None)


@pytest.mark.skipif(not BENCH, reason="no bench inputs")
def test_lean_odometry_equals_the_original_on_every_recorded_sample():
    n = 0
    for f in BENCH:
        od = np.load(f)["odom"]
        ua, ub = B.YawUnwrapper(), B.YawUnwrapper()
        for r in od:
            x = r[4:16]
            if r[3] > 0.5 and np.all(np.isfinite(x)):
                check_pair(fields(x), ua, ub, (int(r[1] * 1e6), int(r[2] * 1e6)))
                n += 1
    assert n > 15000


def test_lean_odometry_edge_cases():
    nan3 = np.full(3, np.nan, np.float32)
    z3 = np.zeros(3, np.float32)
    nz3 = np.array([-0.0, -0.0, -0.0], np.float32)
    cases = [
        (1, z3, np.array([1, 0, 0, 0], np.float32), 1, z3, z3),                     # identity attitude, zeros
        (1, nz3, np.array([1, -0.0, -0.0, -0.0], np.float32), 1, nz3, nz3),         # negative zeros
        (1, z3, np.array([0, 0, 0, 1], np.float32), 1, z3, z3),                     # yaw = pi (atan2 branch)
        (1, z3, np.array([0, -0.0, -0.0, 1], np.float32), 1, nz3, z3),
        (1, z3, np.array([0, 0, 0, -1], np.float32), 1, z3, z3),
        (1, z3, np.array([math.cos(math.pi / 4), 0, math.sin(math.pi / 4), 0], np.float32), 1, z3, z3),  # pitch 90
        (1, nan3, np.array([1, 0, 0, 0], np.float32), 1, z3, z3),                   # non-finite
        (2, z3, np.array([1, 0, 0, 0], np.float32), 1, z3, z3),                     # pose frame not NED
    ]
    rng = np.random.default_rng(3)
    for _ in range(2000):                                                         # random states, incl. near-singular
        x = rng.normal(0, 1, 12)
        x[4] = rng.choice([rng.uniform(-1.4, 1.4), math.pi / 2 - rng.uniform(0, 2e-3)])
        x[3], x[5] = rng.uniform(-math.pi, math.pi), rng.uniform(-math.pi, math.pi)
        cases.append(fields(x))
    ua, ub = B.YawUnwrapper(), B.YawUnwrapper()
    for c in cases:
        check_pair(c, ua, ub)


def test_body_frame_velocity_falls_back_to_the_original():
    args = (1, np.zeros(3, np.float32), np.array([0.9, 0.1, 0.2, 0.3], np.float32), B.VEL_FRAME_BODY_FRD,
            np.array([1, 2, 3], np.float32), np.array([0.1, 0.2, 0.3], np.float32))
    ref = B.odometry_to_state(*args, B.YawUnwrapper())
    new = B.odometry_lean(*args, B.YawUnwrapper())
    assert same(ref.x, new.x) and ref.valid == new.valid


def test_setpoint_to_ned_lean():
    rng = np.random.default_rng(5)
    vals = [np.zeros(3), np.array([-0.0, 0.0, -0.0]), *rng.normal(0, 3, (500, 3))]
    for p in vals:
        for v in vals[:20]:
            for yaw in (0.0, -0.0, math.pi, -math.pi, 1.2345, float(rng.uniform(-10, 10))):
                a, b = B.setpoint_to_ned(p, v, yaw), B.setpoint_to_ned_lean(p, v, yaw)
                assert same(a[0], b[0]) and same(a[1], b[1]) and same([a[2]], [b[2]])


def test_lean_check_passes_and_can_fail(monkeypatch):
    """sitl/lean_check.py (also run on the board by replay_board.sh identity) passes; and fails when one building
    block is off by one ulp."""
    import sys as _s
    _s.path.insert(0, str(HERE / "sitl"))
    import lean_check as LC
    import references as REF
    r = LC.run_checks(HERE / "params/bench")
    assert r["pass"], r["fails"]
    orig = REF.ref_yaw
    monkeypatch.setattr(REF, "ref_yaw", lambda n, t, m="tangent": float(np.nextafter(orig(n, t, m), np.inf)))
    assert not LC.run_checks(HERE / "params/bench")["pass"]
