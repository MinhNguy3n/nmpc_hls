"""Host tests (no ROS) for the S0 stock-check helpers: topic naming, yaw, rate, hover error, settle, verdict."""

from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent / "sitl"))
import offboard_hover as H  # noqa: E402
import px4_iface as I  # noqa: E402


def test_topic_suffix_follows_message_version():
    assert I.topic_for("/fmu/out/vehicle_odometry", 0) == "/fmu/out/vehicle_odometry"
    assert I.topic_for("/fmu/out/vehicle_status", 1) == "/fmu/out/vehicle_status_v1"

    class V1:
        MESSAGE_VERSION = 1

    class NoVersion:
        pass
    assert I.msg_topic("/fmu/out/vehicle_local_position", V1) == "/fmu/out/vehicle_local_position_v1"
    assert I.msg_topic("/fmu/in/offboard_control_mode", NoVersion) == "/fmu/in/offboard_control_mode"


def test_yaw_from_quaternion():
    for yaw in (0.0, 0.7, -2.0, math.pi - 1e-6):
        q = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
        assert abs(I.wrap_pi(I.yaw_from_q_ned(q) - yaw)) < 1e-9


def test_rate_from_timestamps():
    t = np.arange(0, 10_000_000, 10_000)          # 100 Hz for 10 s, in us
    r = H.rate_hz(t)
    assert abs(r["mean_hz"] - 100.0) < 1e-6 and abs(r["median_hz"] - 100.0) < 1e-6
    assert abs(r["max_gap_ms"] - 10.0) < 1e-9
    assert H.rate_hz(np.array([5]))["mean_hz"] == 0.0


def test_hover_errors():
    target = np.array([1.0, 2.0, -1.5])
    pos = target + np.array([[0.03, 0.0, 0.04], [-0.03, 0.0, -0.04]])
    e = H.hover_errors(pos, target)
    assert abs(e["rms_3d_m"] - 0.05) < 1e-12 and abs(e["max_3d_m"] - 0.05) < 1e-12
    assert np.allclose(e["mean_xyz_m"], 0.0)


def test_settled_needs_the_whole_hold_window():
    t = np.arange(0, 3_000_000, 20_000)
    target = np.zeros(3)
    pos = np.zeros((t.size, 3))
    vel = np.zeros((t.size, 3))
    assert H.settled(t, pos, vel, target)
    pos[-10, 0] = 0.2                               # one sample out of tolerance inside the last 2 s
    assert not H.settled(t, pos, vel, target)
    assert not H.settled(t[:50], np.zeros((50, 3)), np.zeros((50, 3)), target)   # only 1 s of data


def test_settled_with_100hz_history_window():
    # the stock run's bug: 200 samples at 100 Hz span 1.99 s < the 2 s hold, so settle never fired
    t = np.arange(0, 10_000_000, 10_000)
    z = np.zeros((t.size, 3))
    assert not H.settled(t[-200:], z[-200:], z[-200:], np.zeros(3))
    assert H.settled(t[-1000:], z[-1000:], z[-1000:], np.zeros(3))


def test_verdict():
    good = {"n": 3000, "mean_hz": 99.0}
    assert H.verdict(good, {"rms_3d_m": 0.05})["pass"]
    assert not H.verdict({"n": 3000, "mean_hz": 30.0}, {"rms_3d_m": 0.05})["pass"]
    assert not H.verdict(good, {"rms_3d_m": 0.12})["pass"]
    assert not H.verdict(good, None)["pass"]
