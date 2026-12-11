"""desk_mocap.py (go-cube-supervisor-desk 2.2 / 2.8): the pose, the injections, and the message contents against PX4
v1.17.0's VehicleOdometry definition. No ROS needed."""

from __future__ import annotations

import math
import re
from pathlib import Path

import numpy as np
import pytest

import sys

sys.path.insert(0, str(Path(__file__).resolve().parent / "sitl"))
import desk_mocap as D  # noqa: E402
import px4_iface as I  # noqa: E402
import state_bridge as B  # noqa: E402

PX4_MSG = Path.home() / "nmpc_sim/px4/PX4-Autopilot/msg/versioned/VehicleOdometry.msg"


def test_the_start_pose_is_5cm_below_p_start_and_the_desk_pose_is_at_z0():
    s = D.FixedSource("start", "R1")
    assert s.p == pytest.approx([2.0, 0.0, 1.45]) and s.yaw == pytest.approx(math.pi / 2)   # 5 cm below p_start
    assert D.START_DZ < 0.10                                                 # inside the node's SETTLE_POS
    d = D.FixedSource("desk", "R1")
    assert d.p == pytest.approx([2.0, 0.0, 0.0]) and d.yaw == pytest.approx(math.pi / 2)
    with pytest.raises(ValueError):
        D.FixedSource("air")


def test_ev_fields_are_ned_with_q_frd_to_ned():
    e = D.ev_fields([2.0, 0.0, 1.5], math.pi / 2, 123456789, 0.01, 0.02)
    assert e["position"] == pytest.approx([0.0, 2.0, -1.5])            # NED = (y, x, -z) of ENU
    assert e["q"] == pytest.approx([1.0, 0.0, 0.0, 0.0], abs=1e-12)     # ENU yaw pi/2 (north) = NED yaw 0
    for yaw_enu in (0.0, 0.3, -2.0, math.pi):
        q = D.ev_fields([0, 0, 0], yaw_enu, 1, 0.01, 0.02)["q"]
        assert I.wrap_pi(I.yaw_from_q_ned(q) - (math.pi / 2 - yaw_enu)) == pytest.approx(0.0, abs=1e-12)
    assert e["timestamp"] == e["timestamp_sample"] == 123456789
    assert e["pose_frame"] == 1 and e["velocity_frame"] == 1
    assert all(math.isnan(v) for v in e["velocity"] + e["angular_velocity"] + e["velocity_variance"])
    assert e["position_variance"] == pytest.approx([1e-4] * 3) and e["orientation_variance"] == pytest.approx([4e-4] * 3)


def test_the_node_reads_this_pose_back_as_the_start_point():
    """PX4's EKF republishes the EV pose as vehicle_odometry; the node's bridge must read p_start and the start yaw
    back, so takeoff settles at once with pose 'start' (the velocity there is EKF2's, ~0 on the desk)."""
    e = D.ev_fields([2.0, 0.0, 1.5], math.pi / 2, 1, 0.01, 0.02)
    st = B.odometry_lean(1, e["position"], e["q"], 1, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    assert st.valid
    assert list(st.pos) == pytest.approx([2.0, 0.0, 1.5])
    assert st.ang[0] == pytest.approx(0.0, abs=1e-12) and st.ang[1] == pytest.approx(0.0, abs=1e-12)
    assert st.ang[2] == pytest.approx(math.pi / 2)                          # the start yaw (ENU)


def test_the_fields_match_px4_v1_17_vehicle_odometry():
    if not PX4_MSG.exists():
        pytest.skip("the PX4 v1.17.0 tree is not on this machine")
    txt = PX4_MSG.read_text()
    fields = {}
    for line in txt.splitlines():
        m = re.match(r"^\s*(u?int\d+|float32|bool)(\[(\d+)\])?\s+([a-z_]+)\s*(#|$)", line)
        if m:
            fields[m.group(4)] = (m.group(1), int(m.group(3)) if m.group(3) else None)
    assert set(D.EV_FIELDS) == set(fields), "desk_mocap sets every field of the message, no more"
    e = D.ev_fields([1, 2, 3], 0.5, 1, 0.01, 0.02)
    for k, (typ, n) in fields.items():
        if n:
            assert len(e[k]) == n, k
    assert re.search(r"uint32 MESSAGE_VERSION = 0", txt)                    # topic without a _vN suffix
    assert re.search(r"POSE_FRAME_NED\s*=\s*1", txt) and re.search(r"VELOCITY_FRAME_NED\s*=\s*1", txt)


def test_windows_parse_and_refuse_nonsense():
    assert D.parse_window("10:5", "cut")["d"] == 5.0
    w = D.parse_window("3:10:0.05,0,0", "drift")
    assert w["v"] == [0.05, 0.0, 0.0]
    for bad, kind in (("10", "cut"), ("-1:5", "cut"), ("1:0", "cut"), ("1:2:3", "drift"), ("1:2:3,4", "drift")):
        with pytest.raises(ValueError):
            D.parse_window(bad, kind)


def test_a_cut_drops_frames_only_inside_its_window_and_only_after_the_anchor():
    s = D.Schedule([D.parse_window("10:5", "cut")])
    src = D.FixedSource("start")
    assert D.frame(src, s, 0.0, None) is not None                          # before the anchor: never cut
    assert D.frame(src, s, 0.0, 9.999) is not None
    assert D.frame(src, s, 0.0, 10.0) is None and D.frame(src, s, 0.0, 14.999) is None
    assert D.frame(src, s, 0.0, 15.0) is not None


def test_a_drift_moves_then_holds_and_each_window_is_marked_once():
    s = D.Schedule([D.parse_window("2:10:0.05,0,-0.01", "drift"), D.parse_window("20:1", "cut")])
    assert s.offset(1.0) == pytest.approx([0, 0, 0])
    assert s.offset(7.0) == pytest.approx([0.25, 0, -0.05])
    assert s.offset(30.0) == pytest.approx([0.5, 0, -0.1])                  # held after the drift
    marks = []
    for t in np.arange(0.0, 25.0, 0.02):
        marks += s.mark(float(t), 1000.0 + float(t))
    assert marks == ["drift start (a 2.0 s, d 10.0 s)", "drift end", "cut start (a 20.0 s, d 1.0 s)", "cut end"]
    assert s.windows[1]["started_wall"] == pytest.approx(1020.0, abs=0.021)


def test_pose_stamp_splits_seconds_and_nanoseconds():
    f = D.pose_fields([1, 2, 3], 0.0, 1797000000.25)
    assert f["sec"] == 1797000000 and abs(f["nanosec"] - 250000000) < 200
