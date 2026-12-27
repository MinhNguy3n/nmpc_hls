"""Tests for state_bridge.py and references.py (S2, amendment D). Host only, no ROS."""

from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import references as REF  # noqa: E402
import state_bridge as B  # noqa: E402

rng = np.random.default_rng(42)


def random_state(tilt=0.7):
    return np.concatenate([rng.uniform(-3, 3, 3), rng.uniform(-tilt, tilt, 2), rng.uniform(-math.pi, math.pi, 1),
                           rng.uniform(-2, 2, 3), rng.uniform(-2, 2, 3)])


# ---------------------------------------------------------------- enums, quaternion order, units

def test_known_poses_quaternion_order_w_first():
    # level, nose north: FRD = NED, q = identity -> ENU yaw pi/2
    s = B.odometry_to_state(1, [1.0, 2.0, -3.0], [1, 0, 0, 0], 1, [0.5, 0, 0], [0, 0, 0])
    assert s.valid
    assert np.allclose(s.x[0:3], [2.0, 1.0, 3.0])                 # NED (N=1, E=2, D=-3) -> ENU (2, 1, 3)
    assert np.allclose(s.x[3:6], [0, 0, math.pi / 2])
    assert np.allclose(s.x[6:9], [0, 0.5, 0])                     # moving north = +y ENU
    # level, nose east: NED yaw +90 deg about down: q = [cos 45, 0, 0, sin 45] -> ENU yaw 0
    c = math.cos(math.pi / 4)
    s = B.odometry_to_state(1, [0, 0, 0], [c, 0, 0, c], 1, [0, 0, 0], [0, 0, 0])
    assert abs(s.x[5]) < 1e-12 and abs(s.x[3]) < 1e-12 and abs(s.x[4]) < 1e-12
    # the same numbers read as [x, y, z, w] would be a 180 deg roll: make sure order matters
    s_wrong = B.odometry_to_state(1, [0, 0, 0], [0, 0, c, c], 1, [0, 0, 0], [0, 0, 0])
    assert not np.allclose(s_wrong.x[3:6], s.x[3:6])


def test_positive_roll_pitch_signs():
    # right wing down (FRD roll +) = FLU roll +; nose up (FRD pitch +) = FLU pitch about +y_left negative?
    # FLU y = -FRD y, so a nose-up pitch is a positive rotation about FRD y and a NEGATIVE one about FLU y...
    # but FLU theta in Rz Ry Rx with z up: nose up = -theta? Check against the rotation directly.
    for ax, ang in ((0, 0.3), (1, 0.3)):
        R_frd = np.eye(3)
        cs, sn = math.cos(ang), math.sin(ang)
        if ax == 0:
            R_frd = np.array([[1, 0, 0], [0, cs, -sn], [0, sn, cs]])      # roll about body x (FRD)
        else:
            R_frd = np.array([[cs, 0, sn], [0, 1, 0], [-sn, 0, cs]])      # pitch about body y (FRD)
        q = B.rot_to_quat(R_frd)                                          # NED <- FRD, heading north
        s = B.odometry_to_state(1, [0, 0, 0], q, 1, [0, 0, 0], [0, 0, 0])
        R_enu_flu = B.rot_zyx(*s.x[3:6])
        nose_enu = R_enu_flu @ [1, 0, 0]
        right_wing_enu = R_enu_flu @ [0, -1, 0]
        if ax == 0:
            assert right_wing_enu[2] < 0                 # roll right: right wing goes down
            assert s.x[3] > 0                            # solver phi > 0 for a right roll (x forward)
        else:
            assert nose_enu[2] > 0                       # pitch up: nose goes up
            assert s.x[4] < 0                            # solver theta < 0 for nose up (y left, z up)


def test_frames_rejected_or_handled():
    assert not B.odometry_to_state(2, [0, 0, 0], [1, 0, 0, 0], 1, [0, 0, 0], [0, 0, 0]).valid     # pose FRD
    assert not B.odometry_to_state(1, [0, 0, 0], [1, 0, 0, 0], 2, [0, 0, 0], [0, 0, 0]).valid     # vel FRD
    x = random_state()
    o = B.state_to_odometry(x)
    v_body = B.quat_to_rot(o["q"]).T @ o["velocity"]                                               # NED -> FRD
    s = B.odometry_to_state(1, o["position"], o["q"], 3, v_body, o["angular_velocity"])
    assert s.valid and np.allclose(s.x[6:9], x[6:9])


def test_timestamps_pass_through_in_microseconds():
    s = B.odometry_to_state(1, [0, 0, 0], [1, 0, 0, 0], 1, [0, 0, 0], [0, 0, 0], t_us=123456789, t_sample_us=123450000)
    assert s.t_us == 123456789 and s.t_sample_us == 123450000 and isinstance(s.t_us, int)


def test_non_finite_and_singularity():
    assert not B.odometry_to_state(1, [np.nan, 0, 0], [1, 0, 0, 0], 1, [0, 0, 0], [0, 0, 0]).valid
    assert not B.odometry_to_state(1, [0, 0, 0], [1, 0, 0, 0], 1, [0, 0, 0], [0, np.inf, 0]).valid
    x = np.zeros(12)
    x[4] = math.pi / 2 - 1e-5                                      # theta at the singularity
    o = B.state_to_odometry(np.where(np.arange(12) >= 9, 0.0, x))
    o["angular_velocity"] = np.array([0.1, 0.2, 0.3])
    s = B.odometry_to_state(1, o["position"], o["q"], 1, o["velocity"], o["angular_velocity"])
    assert not s.valid and "singularity" in s.reason


# ---------------------------------------------------------------- round trips

def test_random_round_trips_ned_frd_enu_flu():
    for _ in range(500):
        x = random_state()
        o = B.state_to_odometry(x)
        s = B.odometry_to_state(1, o["position"], o["q"], 1, o["velocity"], o["angular_velocity"])
        assert s.valid
        y = s.x.copy()
        y[5] = x[5] + B.wrap_pi(y[5] - x[5])
        assert np.allclose(y, x, atol=1e-9)


def test_gazebo_pose_path_matches_bridge():
    # Gazebo ground truth: ENU position, quaternion FLU -> ENU; the mocap path converts it to NED/FRD
    for _ in range(200):
        x = random_state()
        q_enu_flu = B.rot_to_quat(B.rot_zyx(*x[3:6]))
        p_ned, q_ned = B.enu_pose_to_ned(x[0:3], q_enu_flu)
        s = B.odometry_to_state(1, p_ned, q_ned, 1, B.T @ x[6:9], [0, 0, 0])
        assert np.allclose(s.x[0:3], x[0:3]) and np.allclose(s.x[3:5], x[3:5])
        assert abs(B.wrap_pi(s.x[5] - x[5])) < 1e-9


def test_body_rates_to_euler_rates_against_finite_differences_with_yaw_wrap():
    # smooth trajectory whose yaw crosses +-pi; body rates from finite differences of the quaternion trajectory
    def eta(t):
        return np.array([0.4 * math.sin(1.3 * t), -0.3 * math.sin(0.9 * t + 0.4), math.pi - 0.3 + 0.8 * t])

    def deta(t):
        return np.array([0.4 * 1.3 * math.cos(1.3 * t), -0.3 * 0.9 * math.cos(0.9 * t + 0.4), 0.8])

    unwrap = B.YawUnwrapper()
    h = 1e-5
    for t in np.linspace(0.0, 1.5, 61):                            # yaw goes from pi - 0.3 to pi + 0.9
        R = lambda tt: B.T @ B.rot_zyx(*eta(tt)) @ B.F               # NED <- FRD
        Rd = (R(t + h) - R(t - h)) / (2 * h)
        Om = R(t).T @ Rd                                           # skew(omega_body_FRD)
        w_frd = np.array([Om[2, 1], Om[0, 2], Om[1, 0]])
        q = B.rot_to_quat(R(t))
        s = B.odometry_to_state(1, [0, 0, 0], q, 1, [0, 0, 0], w_frd, unwrap)
        assert s.valid
        assert np.allclose(s.x[9:12], deta(t), atol=1e-6)
        assert abs(s.x[5] - eta(t)[2]) < 1e-9 or abs(s.x[5] - (eta(t)[2] - 2 * math.pi)) < 1e-9


def test_yaw_unwrapper_across_boundary():
    u = B.YawUnwrapper()
    seq = [3.0, 3.1, -3.1, -3.0, -2.9, 3.1, 2.9]
    out = [u(a) for a in seq]
    assert np.all(np.abs(np.diff(out)) < 0.5)
    assert out[2] == pytest.approx(-3.1 + 2 * math.pi)
    assert out[-1] == pytest.approx(2.9)


# ---------------------------------------------------------------- reverse conversion (setpoints)

def test_setpoint_to_ned():
    p, v, yaw = B.setpoint_to_ned([1.0, 2.0, 3.0], [0.1, 0.2, 0.3], 0.0)
    assert np.allclose(p, [2.0, 1.0, -3.0]) and np.allclose(v, [0.2, 0.1, -0.3])
    assert yaw == pytest.approx(math.pi / 2)                       # facing east
    assert B.setpoint_to_ned([0, 0, 0], [0, 0, 0], math.pi / 2)[2] == pytest.approx(0.0)    # north
    for a in rng.uniform(-10, 10, 100):
        y = B.setpoint_to_ned([0, 0, 0], [0, 0, 0], a)[2]
        assert -math.pi <= y < math.pi
        assert abs(B.wrap_pi(B.yaw_ned_to_enu(y) - a)) < 1e-12
    # consistency with the odometry path: a setpoint equal to the current state reads back as that state
    x = random_state(0.0)
    o = B.state_to_odometry(x)
    p, v, y = B.setpoint_to_ned(x[0:3], x[6:9], x[5])
    assert np.allclose(p, o["position"]) and np.allclose(v, o["velocity"])
    assert abs(B.wrap_pi(y - B.euler_zyx(B.quat_to_rot(o["q"]))[2])) < 1e-9


def test_extrapolate():
    x = random_state()
    y = B.extrapolate(x, 0.03)
    assert np.allclose(y[0:3], x[0:3] + 0.03 * x[6:9]) and np.allclose(y[3:6], x[3:6] + 0.03 * x[9:12])
    assert np.allclose(y[6:12], x[6:12])


# ---------------------------------------------------------------- references

@pytest.mark.parametrize("name", ("R1", "R2"))
def test_references_inside_fence_and_speed(name):
    ts = np.linspace(-1, REF.DURATION + 1, 2001)
    margins = [REF.fence_margin(REF.ref_at(name, t).p) for t in ts]
    assert min(margins) >= 0.49                                     # x: 2.5 - 2.0
    speeds = [np.linalg.norm(REF.ref_at(name, t).v[:2]) for t in ts if 0 <= t <= REF.DURATION]
    assert np.allclose(speeds, 2 * math.pi * 2.0 / 20.0)
    assert np.allclose(REF.ref_at(name, -0.5).v, 0) and np.allclose(REF.ref_at(name, REF.DURATION + 1).v, 0)
    assert np.allclose(REF.ref_at(name, 0).p, [2.0, 0.0, 1.5 if name == "R1" else 1.0])


def test_r3_nmpc2027():
    """R3 (NMPC 2027 plan, frozen): radius 0.43 m, 0.75 m/s, z 1.5 m, the R1 centre and run length; inside the fence."""
    ts = np.linspace(-1, REF.DURATION + 1, 4001)
    assert min(REF.fence_margin(REF.ref_at("R3", t).p) for t in ts) >= 0.49
    for t in ts[(ts >= 0) & (ts <= REF.DURATION)]:
        r = REF.ref_at("R3", t)
        assert np.linalg.norm(r.v[:2]) == pytest.approx(0.75) and np.linalg.norm(r.a) == pytest.approx(0.75 ** 2 / 0.43)
        assert math.hypot(r.p[0], r.p[1]) == pytest.approx(0.43) and r.p[2] == 1.5
        assert REF.ref_p("R3", t) == tuple(r.p) and REF.ref_yaw("R3", t) == r.yaw
    assert np.allclose(REF.ref_at("R3", 0).p, [0.43, 0.0, 1.5]) and np.allclose(REF.ref_at("R3", -0.5).v, 0)
    assert 2 * math.pi / REF.OMEGA_R3 == pytest.approx(3.6024, abs=1e-4)
    # constant yaw for R3 (NMPC 2027): pi / 2 throughout, the tangent heading at the start; the C++ node's value
    for t in (-0.5, 0.0, 7.3, REF.DURATION, REF.DURATION + 1):
        assert REF.ref_yaw("R3", t, "constant") == REF.ref_at("R3", t, "constant").yaw == math.pi / 2 == 1.5707963267948966
        assert REF.ref_at("R3", t, "constant").yaw_rate == 0.0
    assert REF.ref_yaw("R3", 0.0, "tangent") == REF.ref_yaw("R3", 0.0, "constant")


def test_r2_helix_and_yaw_modes():
    assert REF.ref_at("R2", REF.DURATION).p[2] == pytest.approx(2.5)
    assert REF.ref_at("R2", REF.DURATION / 2).p[2] == pytest.approx(1.75)
    yaws = [REF.ref_at("R1", t).yaw for t in np.linspace(0, REF.DURATION, 400)]
    assert np.all(np.diff(yaws) > 0) and yaws[-1] - yaws[0] == pytest.approx(4 * math.pi)   # unwrapped, 2 laps
    r = REF.ref_at("R1", 3.0)
    assert math.cos(r.yaw) * r.v[0] + math.sin(r.yaw) * r.v[1] == pytest.approx(np.linalg.norm(r.v))  # tangent
    assert REF.ref_at("R1", 7.0, "constant").yaw == pytest.approx(math.pi / 2)


def test_numerical_derivatives_of_reference():
    for name in REF.NAMES:
        for t in (1.0, 13.0, 27.5):
            h = 1e-5
            pd = (REF.ref_at(name, t + h).p - REF.ref_at(name, t - h).p) / (2 * h)
            vd = (REF.ref_at(name, t + h).v - REF.ref_at(name, t - h).v) / (2 * h)
            assert np.allclose(pd, REF.ref_at(name, t).v, atol=1e-6) and np.allclose(vd, REF.ref_at(name, t).a, atol=1e-5)


def test_solver_xref_and_path_errors():
    X = REF.solver_xref("R1", 2.0, 25, 0.05)
    assert X.shape == (25, 12)
    assert np.allclose(X[0, 0:3], REF.ref_at("R1", 2.05).p) and X[0, 5] == pytest.approx(REF.ref_at("R1", 2.05).yaw)
    r = REF.ref_at("R1", 5.0)
    p = r.p + 0.1 * r.v / np.linalg.norm(r.v) + np.array([0, 0, 0.05])
    e = REF.path_errors("R1", 5.0, p)
    assert e["along"] == pytest.approx(0.1) and e["cross"] == pytest.approx(0.05)
    assert e["e3d"] ** 2 == pytest.approx(e["along"] ** 2 + e["cross"] ** 2)
