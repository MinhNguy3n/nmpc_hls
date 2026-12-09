"""The node profiling replay and the identity rule (go-node-speed-hilk 3.1, 3.2): the node, replayed in lockstep on
the stored 60-tick slice of HIL W8 C3N R1 seed 6, must reproduce the stored reference outputs of the node as it
was before any speed-up (request text identical, float64 start state within 1e-12 relative, applied setpoints
identical); and the check must fail when any of the three differs."""
from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "sitl"))
import node_replay as NR  # noqa: E402

SLICE = HERE / "params/replay/slice_R1_seed6_60.npz"
REF = HERE / "params/replay/slice_R1_seed6_60_identity_ref.npz"


def test_node_reproduces_the_stored_reference_on_the_slice(tmp_path):
    r = subprocess.run([sys.executable, "-s", str(HERE / "sitl/node_replay.py"), str(SLICE), str(tmp_path / "rep"),
                        "--clock", "lockstep"], capture_output=True, text=True, timeout=300)
    assert r.returncode == 0, r.stderr[-2000:]
    res = NR.compare_identity(REF, tmp_path / "rep/identity.npz")
    assert res["ticks"] == 60 and res["pass"], res


def test_identity_check_fails_on_each_kind_of_difference(tmp_path):
    a = dict(np.load(REF))
    assert NR.compare_identity(REF, REF)["pass"]
    assert NR.compare_identity(REF, REF)["messages_compared"] == 310          # 155 setpoints + 155 offboard modes
    for what in ("req", "x", "stream", "pub"):
        b = {k: v.copy() for k, v in a.items()}
        if what == "req":
            s = b["req"][7]
            i = s.index(" ") + 1                               # the first state value's first digit
            b["req"][7] = s[:i] + ("1" if s[i] != "1" else "2") + s[i + 1:]
        elif what == "x":
            b["x"][7, 3] *= 1 + 1e-11
        elif what == "stream":
            b["stream"][20, 4] = np.nextafter(b["stream"][20, 4], np.inf)
        else:                                                  # one published setpoint field, one float32 step
            b["pub"][40, 5] = float(np.nextafter(np.float32(b["pub"][40, 5]), np.float32(np.inf)))
        np.savez(tmp_path / f"{what}.npz", **b)
        res = NR.compare_identity(REF, tmp_path / f"{what}.npz")
        assert not res["pass"], what
        key = {"req": "request_identical", "x": "x_ok", "stream": "setpoints_identical",
               "pub": "messages_identical"}[what]
        assert res[key] is False, (what, res)


def test_stage_table_definitions():
    # k m_tick0 n2b m_tick1 m_job0 m_sent m_reply m_ready rtt compute hw
    st = np.array([[1, 10.000, 0.004, 10.006, 10.007, 10.008, 10.030, 10.034, 0.022, 0.020, 0.018, 10.0075]])
    t = NR.stage_table(st)
    assert abs(t["d_node"]["median_ms"] - 12.0) < 1e-6 and abs(t["ready"]["median_ms"] - 34.0) < 1e-6
    assert abs(t["rtt_overhead"]["median_ms"] - 2.0) < 1e-6 and abs(t["tick_rest"]["median_ms"] - 2.0) < 1e-6
    assert abs(t["request_build"]["median_ms"] - 0.5) < 1e-6


def test_the_staged_file_set_runs_the_replay(tmp_path):
    """stage_hilk.sh's file list is complete: stage into a local folder (its ssh step replaced by a local extraction)
    and run the slice replay from there alone (2026-12-06: px4cl_fast.py was missing and the board replay failed)."""
    st = (HERE.parent / "kria-pynq/board_px4cl/stage_hilk.sh").read_text()
    st = st.replace("""| ssh "$HOST" '""", f"""| HOME={tmp_path} bash -c '""")
    assert f"HOME={tmp_path}" in st
    script = HERE.parent / "kria-pynq/board_px4cl/.stage_test_tmp.sh"
    script.write_text(st)
    try:
        r = subprocess.run(["bash", str(script)], capture_output=True, text=True, timeout=120)
    finally:
        script.unlink()
    assert r.returncode == 0 and "staged and verified" in r.stdout, r.stdout + r.stderr
    app = tmp_path / "x500_hil/hilk/app/x500"
    r = subprocess.run([sys.executable, "-s", str(app / "sitl/node_replay.py"), str(SLICE), str(tmp_path / "rep"),
                        "--clock", "lockstep"], capture_output=True, text=True, timeout=300, cwd=str(tmp_path),
                       env={k: v for k, v in __import__("os").environ.items() if k != "PYTHONPATH"})
    assert r.returncode == 0, r.stderr[-2000:]
    assert NR.compare_identity(REF, tmp_path / "rep/identity.npz")["pass"]


def test_fixed_charge_is_the_same_on_every_tick(tmp_path):
    """go-fixed-charge-hilk 2: --charge-fixed 0.037 -> t_apply = t_tick + 0.037 + T_HOST_PX4 (0.004) on every tick;
    and the default charge (board_distribution) is not constant."""
    for extra, name in (("--charge-fixed 0.037", "fixed"), ("", "default")):
        r = subprocess.run([sys.executable, "-s", str(HERE / "sitl/node_replay.py"), str(SLICE), str(tmp_path / name),
                            "--clock", "lockstep", f"--node-args={extra}"], capture_output=True, text=True, timeout=300)
        assert r.returncode == 0, r.stderr[-2000:]
        tk = np.load(tmp_path / name / "ticks.npz")["a"]
        d = tk[:, 5] - tk[:, 1]
        assert len(d) == 60
        if name == "fixed":
            assert np.all(np.abs(d - 0.041) < 1e-9) and np.all(tk[:, 3] == 0.037), d[:3]
        else:
            assert d.max() - d.min() > 1e-4


def test_gc_pause_runs_no_full_collection(tmp_path):
    """HIL-K plumbing 3 (2026-12-06): the full collections at the active phase's start and end held the GIL ~118 and
    ~200 ms on the A53 (the second tripped the stale-mocap check). With --gc-pause-active a whole recorded run
    (800 ticks, the node leaving active by itself) must log no generation-2 collection from the active phase's entry
    to the run's end (the pause's scope: the active phase and its two changes). (2026-12-07: automatic collections
    before the active phase, with the collector on, are out of the fix's scope - go-replay-rule-hilk 2.2: reported,
    the user decides on a freeze after start-up; the lockstep replay shows one in preflight with this node and with
    83a7cc0's alike, from allocation shifts in the replay tooling.)"""
    inp = HERE / "params/replay/hilw8_R1_seed6.npz"
    r = subprocess.run([sys.executable, "-s", str(HERE / "sitl/node_replay.py"), str(inp), str(tmp_path / "rep"),
                        "--clock", "lockstep", "--gc-log", "--node-args=--gc-pause-active"], capture_output=True,
                       text=True, timeout=600)
    assert r.returncode == 0, r.stderr[-2000:]
    g = np.load(tmp_path / "rep/gc_log.npz")["a"]
    s = json.loads((tmp_path / "rep/replay_summary.json").read_text())
    after = s["rss"]["end"]["after_full_collect"]["wall_start"]   # the node's own collection after the run ends
    a0 = next(e["wall"] for e in json.loads((tmp_path / "rep/arena.json").read_text())["events"]
              if e["event"] == "phase active")
    run_g = g[(g[:, 0] >= a0) & (g[:, 0] < after)]                # the active phase entry .. the run's end
    assert len(g) > 0 and not np.any(run_g[:, 2] == 2), run_g[run_g[:, 2] == 2]   # (no collection at all while paused)
    assert s["gc"]["collections"] == int(np.sum(g[:, 0] < after))
    # go-gc-freeze-hilk-rerun 2: the RSS points and the stall report are written
    assert all(s["rss"][k]["rss_kb"] > 0 for k in ("enter_active", "leave_active", "end"))
    assert s["stalls"]["callback_gap"]["gap_ms"] > 0 and s["stalls"]["stream_gap"]["phase"] in ("active", "hold_end")


def test_node_logs_its_own_full_collections(tmp_path):
    """go-replay-rule-hilk 2.2: the node's arena.json stalls.gc_full lists its generation-2 collections with phase;
    without the GC pause a whole recorded run has at least one, and the list matches the replay's own GC log."""
    inp = HERE / "params/replay/hilw8_R1_seed6.npz"
    r = subprocess.run([sys.executable, "-s", str(HERE / "sitl/node_replay.py"), str(inp), str(tmp_path / "rep"),
                        "--clock", "lockstep", "--gc-log", "--node-args=--charge-fixed 0.037"], capture_output=True,
                       text=True, timeout=600)
    assert r.returncode == 0, r.stderr[-2000:]
    gf = json.loads((tmp_path / "rep/arena.json").read_text())["stalls"]["gc_full"]
    g = np.load(tmp_path / "rep/gc_log.npz")["a"]
    g2 = g[g[:, 2] == 2]                     # (the replay's log also holds collections before the node exists)
    assert gf["n"] >= 1 and all(np.min(np.abs(g2[:, 0] - x["wall"])) < 1e-3 for x in gf["list"]), (gf, g2)
    assert all(x["phase"] in ("preflight", "takeoff", "hover_start", "active", "hold_end", "land") and x["ms"] > 0
               for x in gf["list"])


def test_gc_pause_keeps_identity_on_the_slice(tmp_path):
    r = subprocess.run([sys.executable, "-s", str(HERE / "sitl/node_replay.py"), str(SLICE), str(tmp_path / "rep"),
                        "--clock", "lockstep", "--node-args=--gc-pause-active"], capture_output=True, text=True,
                       timeout=300)
    assert r.returncode == 0, r.stderr[-2000:]
    assert NR.compare_identity(REF, tmp_path / "rep/identity.npz")["pass"]


def test_lean_callbacks_keep_identity_on_the_slice(tmp_path):
    """go-callbacks-vehicle-bench 2: --lean-callbacks reproduces the stored reference (requests, start state,
    applied setpoints and the published messages field by field)."""
    r = subprocess.run([sys.executable, "-s", str(HERE / "sitl/node_replay.py"), str(SLICE), str(tmp_path / "rep"),
                        "--clock", "lockstep", "--node-args=--lean-callbacks"], capture_output=True, text=True,
                       timeout=300)
    assert r.returncode == 0, r.stderr[-2000:]
    res = NR.compare_identity(REF, tmp_path / "rep/identity.npz")
    assert res["pass"] and res["messages_identical"] and res["messages_compared"] == 310, res
