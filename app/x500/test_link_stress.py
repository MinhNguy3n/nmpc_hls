"""link_stress.py and the node's stress / staleness flags (go-k2-hilk-delay-stress section 3). No ROS, no Gazebo."""

from __future__ import annotations

from pathlib import Path
import sys

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import link_stress as LS  # noqa: E402
import supervisor as SV  # noqa: E402


class Msg:
    def __init__(self, ts):
        self.timestamp_sample = ts


def test_queue_delays_are_as_drawn_and_order_is_kept(tmp_path):
    f = tmp_path / "d.csv"
    f.write_text("# test\ndelay_s\n0.004\n0.012\n0.001\n")
    q = LS.DelayQueue(LS.Dist.parse(f"samples:{f}"), np.random.default_rng(3))
    msgs = [Msg(1000 + i) for i in range(200)]
    for i, m in enumerate(msgs):
        q.push(0.010 * i, m)                                 # 100 Hz arrivals
    drawn = [r[2] for r in q.realized]
    assert set(np.round(drawn, 6)) <= {0.004, 0.012, 0.001}
    # each release = max(arrival + its own draw, the previous release): never earlier than drawn, never reordered
    rel = [r[1] for r in q.realized]
    assert all(r1 >= r0 for r0, r1 in zip(rel, rel[1:]))
    assert all(abs(r[1] - (r[0] + r[2])) < 1e-12 or r[1] > r[0] + r[2] for r in q.realized)
    assert sum(abs(r[1] - (r[0] + r[2])) < 1e-12 for r in q.realized) > 150     # mostly exactly the drawn delay
    out = q.pop_ready(10.0)
    assert [m for _, m in out] == msgs                       # same objects, same order
    assert [m.timestamp_sample for _, m in out] == list(range(1000, 1200))     # stamps untouched
    assert q.pop_ready(10.0) == []


def test_queue_releases_only_due_items():
    q = LS.DelayQueue(LS.Dist.parse("fixed:0.010"), np.random.default_rng(0))
    q.push(0.0, "a")
    q.push(0.005, "b")
    assert q.pop_ready(0.009) == []
    assert [i for _, i in q.pop_ready(0.010)] == ["a"]
    assert [i for _, i in q.pop_ready(0.0151)] == ["b"]


def test_distributions():
    rng = np.random.default_rng(1)
    d = LS.Dist.parse("lognormal:0.0063,0.0113")
    x = np.array([d.draw(rng) for _ in range(200000)])
    assert abs(np.median(x) - 0.0063) < 1e-4 and abs(np.percentile(x, 99) - 0.0113) < 3e-4
    assert LS.Dist.parse(None).draw(rng) == 0.0 and not LS.Dist.parse("none").active
    assert LS.Dist.parse("fixed:0.012").median() == 0.012
    s = LS.Dist.parse("samples:params/link_down_odom_20261127.csv")
    assert len(s.samples) == 30403 and abs(s.median() - 0.00565) < 2e-4
    with pytest.raises(ValueError):
        LS.Dist.parse("gamma:1")


def test_staleness_trips_hold_then_land_on_a_synthetic_gap():
    g = LS.StaleGuard(0.030, 0.080, 3)
    sup = SV.Supervisor()
    t, trips = 10.0, []
    ages = [0.01, 0.012, 0.035, 0.045, 0.055, 0.065]          # odometry stops arriving after the second tick
    for i, age in enumerate(ages):
        so, sa, trip = g.update(age, 0.02, True)
        if trip and not sup.failed:
            sup.fail(t + 0.05 * i, "stale", "synthetic gap")
            trips.append(i)
    assert trips == [4] and g.counts["odom"] == 4 and g.counts["consecutive_max"] == 4
    x = np.zeros(12)
    x[0:3] = (0.0, 0.0, 1.5)
    assert sup.check(10.3, "active", x, True, 0.01, 0.01) == "hold"
    assert sup.check(10.2 + SV.HOLD_S + 0.1, "active", x, True, 0.01, 0.01) == "land"
    g2 = LS.StaleGuard(0.030, 0.080, 3)
    assert g2.update(0.01, 0.09, True) == (False, True, False)          # ax/ay stale: N2b falls back, no trip yet
    assert g2.update(0.01, 0.09, False) == (False, False, False)        # not used when N2b is off
    assert g2.run == 0


def test_node_stress_flags_default_off_and_parse(tmp_path):
    sys.path.insert(0, str(HERE / "sitl"))
    import arena_node as A
    seen = {}
    real_run = A.run
    A.run = lambda a: seen.setdefault("a", a) and 0
    try:
        A.main(["--mode", "px4cl", "--out", str(tmp_path / "o")])
        a = seen.pop("a")
        assert (a.stress_down_odom, a.stress_down_lpos, a.stress_up, a.stress_solve) == (None, None, None, None)
        assert (a.stress_node, a.stream_lead, a.stale_odom, a.stale_acc, a.stale_ticks) == (0.0, 0.0, 0.03, 0.08, 3)
        A.main(["--mode", "b1", "--out", str(tmp_path / "o"), "--stress-up", "samples:params/link_down_odom_20261127.csv",
                "--stream-lead", "0.00565"])
        assert seen["a"].stream_lead == 0.00565
    finally:
        A.run = real_run


def test_uplink_counted_once_each_setpoint_reaches_px4_at_its_planned_time():
    """go-dstress-hilk-retry 2.3: constant d_up, stress otherwise off (node 0); charge = solve + d_up, lead = d_up."""
    c, ts, tick = 0.0074, 0.02, 0.05
    rng = np.random.default_rng(5)
    q = LS.DelayQueue(LS.Dist.parse(f"fixed:{c}"), rng)
    expected, ready, first_arrival = {}, {}, {}
    t_tick = 1.0
    for k in range(1, 41):                                   # 40 ticks, solves ready well before t_apply
        solve = rng.uniform(0.021, 0.024)
        expected[k] = t_tick + solve + c                      # t_apply: when the plan reaches PX4
        ready[k] = t_tick + 0.015
        t_tick += tick
    t = 1.0 + 0.0137                                          # the stream's phase is arbitrary
    while t < t_tick:
        kd, on_time, t_px4 = LS.due_plan(expected, ready, t, c)
        if kd is not None:
            assert on_time
            rel = q.push(t, (kd, t_px4))                      # a setpoint for PX4 time t_px4 from plan kd
            assert abs(rel - t_px4) < 1e-12                   # it reaches PX4 exactly at its planned time
            first_arrival.setdefault(kd, rel)
        t += ts
    for k, ta in expected.items():
        if k in first_arrival:
            assert ta - 1e-12 <= first_arrival[k] < ta + ts + 1e-12     # the plan is in force at PX4 from t_apply,
    assert len(first_arrival) >= 35                                     # within one stream period (< one tick)
    # without the lead the same stream sends plan k only from t_apply, so it reaches PX4 >= d_up late: counted twice
    q0, late = LS.DelayQueue(LS.Dist.parse(f"fixed:{c}"), rng), {}
    t = 1.0 + 0.0137
    while t < t_tick:
        kd, _, _ = LS.due_plan(expected, ready, t, 0.0)
        if kd is not None:
            late.setdefault(kd, q0.push(t, kd) - expected[kd])
        t += ts
    assert min(late.values()) >= c - 1e-12
