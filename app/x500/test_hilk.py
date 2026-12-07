"""HIL-K helpers (go-k2-hilk-delay-stress section 5): the runner drops the PC's --out; the specs hold the 20 runs."""
from __future__ import annotations

from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "kria-pynq" / "board_px4cl"))
import hilk_runner as HR  # noqa: E402


def test_runner_drops_the_pc_out_argument():
    assert HR.strip_out(["--mode", "px4cl", "--out", "/pc/x", "--seed", "6"]) == ["--mode", "px4cl", "--seed", "6"]
    assert HR.strip_out(["--out=/pc/x", "--ref", "R1"]) == ["--ref", "R1"]


def test_hilk_and_stress_specs():
    lines = lambda f: [l.split() for l in (HERE / "sitl/specs" / f).read_text().splitlines() if l and not l.startswith("#")]  # noqa: E731,E741
    runs = lines("hilk_plumb.txt") + lines("hilk.txt")
    assert len(runs) == 20 and len({r[1] for r in runs}) == 20 and all(
        r[2:] == ["px4cl", r[3], r[4], "0.0", "8", "1", "n2b", "c3n_f"] for r in runs)
    cf = lines("c3nf.txt")
    assert len(cf) == 20 and len({r[1] for r in cf}) == 20 and all(r[0] == "c3nf" and r[9] == "c3n_f" for r in cf)
    assert (HERE / "sitl/specs/args/c3n_f.args").read_text().split() == ["--charge-fixed", "0.037", "--gc-pause-active"]
    ds = lines("dstress.txt")
    assert len(ds) == 40 and sum(r[2] == "b1" for r in ds) == 20 and all(r[9] in ("c3n_s", "b1_s") for r in ds)
    assert all((HERE / "sitl/specs/args" / f"{r[9]}.args").exists() for r in ds)


def _fake_run(tmp: Path, gt_off: bool, drop=(0.0, 0.0)):
    """A run folder as the board returns it plus the PC recording: mocap at 100 Hz for 2 s, the board missing the
    capture stamps in [drop); ground truth at the arena centre except one sample (t = 0.5 s) far outside, on a net."""
    import json
    import numpy as np
    t = np.round(np.arange(0.0, 2.0, 0.01), 6)
    board_m = t[~((t >= drop[0]) & (t < drop[1]))]
    np.savez_compressed(tmp / "mocap.npz", a=np.c_[board_m, board_m, board_m])
    z = np.zeros_like(t)                                # rows: wall, stamp, x, y, z, qw, qx, qy, qz
    gt = np.column_stack([t, t, z, z, np.full_like(t, 1.5), np.ones_like(t), z, z, z])
    gt[50, 2] = 50.0                                    # one sample far outside the arena: on a net
    np.savez_compressed(tmp / "pc_recorder.npz", gt=gt, mocap=np.c_[t, t], clock=np.c_[t, t])
    np.savez_compressed(tmp / "gt.npz", a=np.zeros((0, 8)) if gt_off else gt[:, 1:])
    st = np.c_[t[::2], t[::2]]
    np.savez_compressed(tmp / "stream.npz", a=st)
    (tmp / "arena.json").write_text(json.dumps({"gt_off": gt_off, "net_contacts": {"n_samples": 0}}))


def test_truth_from_the_pc_recording_when_the_board_ground_truth_is_off(tmp_path):
    import json
    import numpy as np
    sys.path.insert(0, str(HERE / "sitl"))
    import hilk_client as HC
    _fake_run(tmp_path, gt_off=True)
    HC.substitute_truth(tmp_path)
    info = json.loads((tmp_path / "arena.json").read_text())
    assert info["truth_source"] == "pc_recorder" and info["net_contacts"]["n_samples"] == 1
    assert info["net_contacts"]["first"][0] == 0.5
    g = np.load(tmp_path / "gt.npz")["a"]
    assert g.shape == (200, 8) and (tmp_path / "gt_board.npz").exists()
    (tmp_path / "on").mkdir()
    _fake_run(tmp_path / "on", gt_off=False)            # the board's truth on: nothing substituted
    HC.substitute_truth(tmp_path / "on")
    assert "truth_source" not in json.loads((tmp_path / "on" / "arena.json").read_text())


def test_topic_loss_counts_the_mocap_frames_the_board_missed(tmp_path):
    import analyze_hilk as AHK
    _fake_run(tmp_path, gt_off=True, drop=(1.0, 1.09))      # 9 frames lost, an 100 ms gap at the board
    r = AHK.topic_loss(tmp_path)
    assert r["mocap"]["pc"] == 200 and r["mocap"]["board"] == 191 and r["mocap"]["lost"] == 9
    assert abs(r["mocap"]["board_largest_gap_ms"] - 100.0) < 1e-6 and abs(r["mocap"]["pc_largest_gap_ms"] - 10.0) < 1e-6
    assert r["clock"]["board_sim_jumps_over_50ms"] == 0


def test_late_rtf1_fraction_and_consecutive(tmp_path):
    import analyze_hilk as AHK
    # stages rows: k m_tick0 n2b m_tick1 m_job0 m_sent m_reply m_ready ...; ready = m_ready - m_tick0
    ready = np.full(200, 0.030)
    ready[[10, 11, 50]] = 0.040                         # 3 late, the longest run 2
    st = np.zeros((200, 12))
    st[:, 0] = np.arange(1, 201)
    st[:, 1] = np.arange(200) * 0.05
    st[:, 7] = st[:, 1] + ready
    np.savez(tmp_path / "stages.npz", a=st)
    r = AHK.late_rtf1([tmp_path])
    assert r["late"] == 3 and r["longest_consecutive_late"] == 2 and abs(r["late_frac"] - 0.015) < 1e-12
    assert r["pass"] is False                           # 1.5 % > 1 %
    ready[[11, 50]] = 0.030
    ready[[100, 101, 102]] = 0.038
    st[:, 7] = st[:, 1] + ready
    np.savez(tmp_path / "stages.npz", a=st)
    r = AHK.late_rtf1([tmp_path])
    assert r["late"] == 4 and r["longest_consecutive_late"] == 3 and r["pass"] is False   # 3 consecutive


def test_rtt_split_and_callbacks_in_the_solve_window(tmp_path):
    """go-rtt-diagnostic-session 3.1: out / server text / back from the server's stamps, and the main-thread
    callbacks overlapping each solve window (send -> reply parsed), with and without the tick's own callback."""
    import json as _json
    import analyze_hilk as AK
    # k m_tick0 n2b m_tick1 m_job0 m_sent m_reply m_ready rtt compute hw m_call t_srv_recv t_srv_send
    st = np.array([[1, 10.000, .004, 10.006, 10.007, 10.005, 10.035, 10.036, .030, .021, .019, 10.004, 10.007, 10.030],
                   [2, 10.050, .004, 10.056, 10.057, 10.055, 10.095, 10.099, .040, .021, .019, 10.054, 10.056, 10.090]])
    np.savez(tmp_path / "stages.npz", a=st)
    # callbacks: the tick (kind 0) around each send, a mocap (kind 1) inside window 2, one outside both windows
    sp = np.array([[10.000, 10.006, 0], [10.040, 10.041, 1], [10.050, 10.056, 0], [10.060, 10.064, 1],
                   [10.0905, 10.0915, 1]])
    np.savez(tmp_path / "cbspans.npz", a=sp, kinds=np.array(["timer 50 ms (tick)", "sub /x500/mocap_pose"]))
    (tmp_path / "arena.json").write_text(_json.dumps({"events": [{"event": "phase active", "wall": 10.0},
                                                                {"event": "phase hold_end", "wall": 10.1}],
                                                     "diag_config": {"switch_interval_s": 0.001}}))
    r = AK.rtt_split(tmp_path)
    assert r["stamped_ticks"] == 2 and r["late"] == 1                       # tick 2: ready 49 ms > 37
    assert abs(r["late_ticks"]["out"]["median_ms"] - 1.0) < 1e-6           # 10.056 - 10.055
    assert abs(r["late_ticks"]["server_text"]["median_ms"] - 13.0) < 1e-6  # 34 - 21
    assert abs(r["late_ticks"]["back"]["median_ms"] - 5.0) < 1e-6          # 10.095 - 10.090
    tot = sum(r["all"][k]["median_ms"] for k in ("out", "server_text", "back"))
    assert abs(tot - r["all"]["rtt_overhead"]["median_ms"]) < 1e-6
    c = r["callbacks_in_window"]
    # window 1 [10.005, 10.035]: the tick (overlap 1 ms) and the mocap at 10.040 is outside -> 1 callback, 1 ms
    # window 2 [10.055, 10.095]: the tick (1 ms), the mocap 10.060-10.064 (4 ms), the mocap at 10.0905 (1 ms)
    assert c["late_ticks"]["count"]["max"] == 3 and abs(c["late_ticks"]["time"]["max_ms"] - 6.0) < 1e-6
    assert c["late_ticks"]["count_no_tick"]["max"] == 2 and abs(c["late_ticks"]["time_no_tick"]["max_ms"] - 5.0) < 1e-6
    assert c["all_ticks"]["count"]["median"] == 2.0                        # median of 1 and 3
    assert abs(r["callback_rate_active_per_wall_s"]["sub /x500/mocap_pose"] - 30.0) < 1e-6   # 3 in 0.1 s
