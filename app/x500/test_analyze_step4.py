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
    r, _ = A.uplink(run, tmp_path / "ulog_csv", synct=1)
    assert r["matched"] == r["samples_in_window"] == 600 and r["matched_share"] == 1.0 and abs(r["median_ms"] - 6.2) < 0.01 and not r["sign_or_clock_error"]


def test_uplink_longer_than_a_send_period_is_not_aliased(tmp_path):
    run = make(tmp_path, up_s=0.047, offset_us=0.0)           # beyond 20 ms: a nearest-send match would say 7 ms
    r, _ = A.uplink(run, tmp_path / "ulog_csv", synct=0)
    assert r["matched"] == 600 and abs(r["median_ms"] - 47.0) < 0.01


def test_uplink_uses_only_the_runs_window_of_a_session_long_ulog(tmp_path):
    """go-step4-lab-session 3.2: one ULog spans the three runs; samples of another run (here 30 s later, same residues)
    are not this run's."""
    run = make(tmp_path, up_s=0.0062, offset_us=0.0)
    f = tmp_path / "ulog_csv" / "x_offboard_control_mode_0.csv"
    lines = f.read_text().splitlines()
    later = [f"{int(ln.split(',')[0]) + 90_000_000}," + ln.split(",", 1)[1] for ln in lines[1:]]
    f.write_text("\n".join(lines + later) + "\n")
    r, up = A.uplink(run, tmp_path / "ulog_csv", synct=0)
    assert r["samples_in_window"] == 600 and r["matched"] == 600 and abs(r["median_ms"] - 6.2) < 0.01
    assert len(up) == 600


def test_a_run_below_95_percent_matched_is_left_out_of_the_pooled_uplink(tmp_path):
    run = make(tmp_path, up_s=0.0062, offset_us=0.0)
    f = tmp_path / "ulog_csv" / "x_offboard_control_mode_0.csv"
    lines = f.read_text().splitlines()
    body = [ln.replace(",1,", ",0,", 1) if i % 10 == 0 else ln for i, ln in enumerate(lines[1:])]   # position clear
    f.write_text("\n".join([lines[0]] + body) + "\n")
    r, _ = A.uplink(run, tmp_path / "ulog_csv", synct=0)
    assert r["samples_position_clear"] == 60 and abs(r["matched_share"] - 0.9) < 1e-9 and r["below_95"]


def test_proc_snapshots_give_the_agent_and_board_cpu(tmp_path):
    run = tmp_path / "run"
    run.mkdir()
    stat = lambda u, s: " ".join(["S"] + ["0"] * 10 + [str(u), str(s)] + ["0"] * 30)   # fields 3.. of /proc/PID/stat
    (run / "proc_before.txt").write_text(f"uptime 1000.0 0\nclk_tck 100\ncpu 100 0 100 800 0 0 0 0 0 0\nloadavg 0.5 0.4 "
                                         f"0.3\nmemavailable_kb 3000000\nagent_pid 77\nagent_stat {stat(1000, 500)}\n"
                                         f"agent_rss_kb 20000\n")
    (run / "proc_after.txt").write_text(f"uptime 1300.0 0\nclk_tck 100\ncpu 400 0 400 1400 0 0 0 0 0 0\nloadavg 1.5 1.0 "
                                        f"0.6\nmemavailable_kb 2900000\nagent_pid 77\nagent_stat {stat(4000, 2000)}\n"
                                        f"agent_rss_kb 21000\n")
    p = A.proc_snapshots(run)
    assert p["board_cpu_busy_pct"] == 50.0 and p["agent_cpu_pct_of_one_core"] == 15.0
    assert p["agent_rss_kb"] == {"before": 20000, "after": 21000}


# go-cube-orange-rehearsal 4.2: the board's identity from the ULog
import struct  # noqa: E402

import pytest  # noqa: E402


def ulg(path: Path, ver_hw: str, ver_sw: str = A.PX4_SW) -> Path:
    def info(key: str, val: str) -> bytes:
        k = f"char[{len(val)}] {key}".encode()
        body = bytes([len(k)]) + k + val.encode()
        return struct.pack("<HB", len(body), ord("I")) + body
    a = struct.pack("<HB", 3, ord("A")) + b"\x00\x00\x00"
    path.write_bytes(b"ULog\x01\x12\x35" + b"\x01" + b"\x00" * 8 + info("ver_sw", ver_sw) + info("ver_hw", ver_hw) + a)
    return path


def test_the_ulog_info_is_read(tmp_path):
    i = A.ulog_info(ulg(tmp_path / "x.ulg", "CUBEPILOT_CUBEORANGE"))
    assert i["ver_hw"] == "CUBEPILOT_CUBEORANGE" and i["ver_sw"] == A.PX4_SW


def test_a_matching_board_is_verified_and_labelled(tmp_path):
    b = A.board_identity("cube-orange", ulg(tmp_path / "x.ulg", "CUBEPILOT_CUBEORANGE"))
    assert b["verified"] and b["name"] == "CubePilot Cube Orange"
    lab = A.label({}, tmp_path, b)
    assert "a link rehearsal (not the X500's step 4)" in lab and "verified from the ULog" in lab


@pytest.mark.parametrize("fc,hw,sw", [("6c", "CUBEPILOT_CUBEORANGE", A.PX4_SW),        # a Cube archive called 6C
                                      ("cube-orange", "PX4_FMU_V6C", A.PX4_SW),
                                      ("cube-orange", "CUBEPILOT_CUBEORANGE", "0" * 40),  # not the pinned v1.17.0
                                      (None, "CUBEPILOT_CUBEORANGE", A.PX4_SW)])           # --ulog without --fc
def test_a_mismatching_board_or_firmware_is_refused(tmp_path, fc, hw, sw):
    with pytest.raises(SystemExit, match="REFUSED"):
        A.board_identity(fc, ulg(tmp_path / "x.ulg", hw, sw))


# go-cube-orange-plus: the user's Cube is a Cube Orange+ (board ID 1063)
def test_a_cube_orange_plus_is_verified_and_labelled(tmp_path):
    b = A.board_identity("cube-orange-plus", ulg(tmp_path / "x.ulg", "CUBEPILOT_CUBEORANGEPLUS"))
    assert b["verified"] and b["name"] == "CubePilot Cube Orange+"
    lab = A.label({}, tmp_path, b)
    assert "bench, props off, CubePilot Cube Orange+ under PX4 v1.17.0: a link rehearsal (not the X500's step 4)" in lab


@pytest.mark.parametrize("fc,hw", [("cube-orange", "CUBEPILOT_CUBEORANGEPLUS"),    # an Orange+ log called an Orange
                                   ("cube-orange-plus", "CUBEPILOT_CUBEORANGE"),    # and the reverse
                                   ("6c", "CUBEPILOT_CUBEORANGEPLUS")])
def test_the_cube_orange_and_orange_plus_are_not_confused(tmp_path, fc, hw):
    with pytest.raises(SystemExit, match="REFUSED"):
        A.board_identity(fc, ulg(tmp_path / "x.ulg", hw))


def test_without_a_ulog_the_board_is_unverified(tmp_path):
    b = A.board_identity("cube-orange", None)
    assert not b["verified"] and "unverified" in b["note"] and "unverified" in A.label({}, tmp_path, b)


def test_the_sitl_ulog_of_s4dry3_is_identified():
    f = Path.home() / "nmpc_sim/logs/x500_sitl/s4dry3_c3n_R1_seed6_20261210_080555/08_06_06.ulg"
    if not f.exists():
        pytest.skip("the SITL ULog is not on this machine")
    assert A.board_identity("sitl", f)["verified"]
