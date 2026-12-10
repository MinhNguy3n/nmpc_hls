"""analyze_step4.uplink (go-step4-readiness 3.4): the offboard_control_mode matcher on synthetic data with a known
up-link delay, a timesync offset (SYNCT 1) and a delay longer than one send period (20 ms)."""
from pathlib import Path

import numpy as np

import analyze_step4 as A


def make(tmp: Path, up_s: float, offset_us: float, n=3000, period=0.02, t0=100.0) -> Path:
    run, d = tmp / "run", tmp / "ulog_csv"
    run.mkdir()
    d.mkdir()
    send = t0 + period * np.arange(n)                         # the node's clock (UTC on the vehicle)
    stream = np.zeros((n, 11))
    stream[:, 0] = send
    np.savez(run / "stream.npz", a=stream)
    seq = np.arange(1, n + 1)
    # PX4 receive time on its own clock: node clock + up - ... ; estimated_offset maps PX4 -> node by subtraction
    rx_us = (send + up_s) * 1e6 + offset_us
    idx = np.arange(0, n, 5)                                  # the logger's 10 Hz sample of a 50 Hz stream
    with open(d / "x_offboard_control_mode_0.csv", "w") as f:
        f.write("timestamp,position,velocity,acceleration,attitude,body_rate,thrust_and_torque,direct_actuator\n")
        for i in idx:
            s = seq[i]
            f.write(f"{rx_us[i]:.0f},1,{s & 1},{(s >> 1) & 1},{(s >> 2) & 1},{(s >> 3) & 1},0,0\n")
    with open(d / "x_timesync_status_0.csv", "w") as f:
        f.write("timestamp,estimated_offset\n")
        for t in np.arange(rx_us[0] - 2e6, rx_us[-1] + 2e6, 1e6):
            f.write(f"{t:.0f},{offset_us:.0f}\n")
    return run


def test_uplink_recovers_a_known_delay_with_timesync(tmp_path):
    run = make(tmp_path, up_s=0.0062, offset_us=-3.5e9)
    r = A.uplink(run, tmp_path / "ulog_csv", synct=1)
    assert r["matched"] == r["samples"] == 600 and abs(r["median_ms"] - 6.2) < 0.01 and not r["sign_or_clock_error"]


def test_uplink_longer_than_a_send_period_is_not_aliased(tmp_path):
    run = make(tmp_path, up_s=0.047, offset_us=0.0)           # beyond 20 ms: a nearest-send match would say 7 ms
    r = A.uplink(run, tmp_path / "ulog_csv", synct=0)
    assert r["matched"] == 600 and abs(r["median_ms"] - 47.0) < 0.01
