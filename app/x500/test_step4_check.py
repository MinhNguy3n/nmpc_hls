"""sitl/step4_check.py (go-step4-lab 2.2, 2.3; go-session0-fixes 2.3; go-session0-logging 3.3), on synthetic run
folders: a good folder passes in every mode; each check fails on its own broken input; broken or missing inputs give
FAIL, never PASS."""
import csv
import json
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent / "sitl"))
import step4_check as C  # noqa: E402

KINDS = ["sub /fmu/out/vehicle_odometry", "sub /fmu/out/vehicle_status_v1", "sub /fmu/out/vehicle_land_detected",
         "sub /fmu/out/failsafe_flags", "sub /x500/mocap_pose", "sub /fmu/out/vehicle_local_position_v1",
         "timer 50 ms (tick)", "timer 20 ms (stream)", "sub /fmu/out/timesync_status"]
OUTS = ["out trajectory_setpoint", "out offboard_control_mode", "out vehicle_command"]


def make(tmp: Path, *, commands=0, sysid=2, timesync=True, armed=False, fixed_in_window=0, ready_ms=24.0, late=0,
         late_gap=1, dde=0, outcome=("complete", "dry run: 120.0 s"), solver_dead=False, unsolved=0, cb_max_ms=3.0,
         dropped=0, write_errors=0, events_dropped=0, console_dropped=0, tick_timer_delta=0, server_delta=0,
         outside=(0, 0), outside_field=True, stream_gap_ms=20.0, tick_gap_ms=50.0, stream_hz=50.0, server=True, io=None) -> Path:
    run = tmp / "run"
    (run / "raw").mkdir(parents=True)
    n_t, n_s = 2400, int(round(120 * stream_hz))
    t0 = 1000.0
    st_t = t0 + np.arange(n_s) / stream_hz
    np.savez(run / "stream.npz", a=np.c_[st_t, np.zeros((n_s, 10))])
    od_t = t0 + 1.0 + np.arange(11800) * 0.01
    np.savez(run / "odom.npz", a=np.c_[od_t, np.zeros((len(od_t), 4))])
    tk = t0 + np.arange(n_t) * 0.05
    fixed = (tk < od_t[0]).astype(float)
    if fixed_in_window:
        fixed[1200:1200 + fixed_in_window] = 1.0
    np.savez(run / "dry.npz", a=np.c_[np.arange(1, n_t + 1), tk, fixed, 1 - fixed, np.zeros((n_t, 3))])
    rdy = np.full(n_t, ready_ms * 1e-3)
    rdy[100:100 + late * late_gap:late_gap] = 0.050
    stages = np.zeros((n_t, 14))
    stages[:, 0] = np.arange(1, n_t + 1)                      # the node numbers its ticks 1..n
    stages[:, 1] = tk
    stages[:, 5] = tk + 0.0005
    stages[:, 6] = tk + rdy - 0.0005
    stages[:, 7] = tk + rdy
    keep = np.ones(n_t, bool)
    if unsolved:
        keep[500:500 + 3 * unsolved:3] = False                 # scattered ticks without a reply
    stages = stages[keep]
    np.savez(run / "stages.npz", a=stages)
    tick_starts = t0 + np.arange(n_t) * 0.05
    tick_starts[1500:] += (tick_gap_ms - 50.0) * 1e-3
    stream_starts = st_t.copy()
    stream_starts[3000:] += (stream_gap_ms - 1e3 / stream_hz) * 1e-3
    ki, si = KINDS.index("timer 50 ms (tick)"), KINDS.index("timer 20 ms (stream)")
    cb = np.r_[np.c_[tick_starts, tick_starts + 0.002, np.full(n_t, ki), np.full(n_t, 0.0005)],
               np.c_[stream_starts, stream_starts + 0.001, np.full(n_s, si), np.full(n_s, 0.0003)]]
    cb[50, 1] = cb[50, 0] + cb_max_ms * 1e-3
    np.savez(run / "cbspans.npz", a=cb, kinds=np.array(KINDS))
    np.savez(run / "status.npz", a=np.array([[t0 + 4, 14 if armed else 4, 2 if armed else 1, 0]], float))
    sub = {"sub /fmu/out/vehicle_odometry": 11800, "sub /fmu/out/vehicle_status_v1": 240,
           "sub /fmu/out/vehicle_land_detected": 120, "sub /fmu/out/failsafe_flags": 240, "sub /x500/mocap_pose": 0,
           "sub /fmu/out/vehicle_local_position_v1": 5900, "timer 50 ms (tick)": n_t + sum(outside) + tick_timer_delta,
           "timer 20 ms (stream)": n_s, "sub /fmu/out/timesync_status": 1200 if timesync else 0}
    out = {"out trajectory_setpoint": n_s, "out offboard_control_mode": n_s, "out vehicle_command": commands}
    with open(run / "raw/counts.csv", "w") as f:
        w = csv.writer(f)
        w.writerow(["t_mono"] + KINDS + OUTS)
        w.writerow([1.0] + [0] * (len(KINDS) + len(OUTS)))
        w.writerow([121.0] + [sub[k] for k in KINDS] + [out[k] for k in OUTS])
    if server:
        with open(run / "server_solves.csv", "w") as f:            # an earlier connection, then this run's
            w = csv.writer(f)
            for i in range(1, 11):
                w.writerow([900.0 + 0.05 * i, i, 21000.0, 18800.0])
            for i in range(1, n_t - unsolved + server_delta + 1):
                w.writerow([t0 + 0.05 * i, i, 21000.0, 18800.0])
    events = [{"event": "phase dry"}, {"event": f"vehicle_status: system {sysid} component 1 (dry mode: ...)"}]
    log = "[INFO] [x500_arena]: phase dry\n"
    if solver_dead:
        events.append({"event": "solver thread: server: error expected 391 values, got 8"})
        log += "[ERROR] [x500_arena]: solver thread: server: error expected 391 values, got 8\n"
    (run / "arena.log").write_text(log)
    (run / "arena.json").write_text(json.dumps({
        "result": {"outcome": outcome[0], "reason": outcome[1]}, "dds_decode_errors": {"n": dde}, "events": events}))
    logs = {"stages": {"rows": len(stages), "dropped_rows": dropped, "bounded_chunk_rows": 4816, "hwm_rows": 21},
            "stream": {"rows": n_s - dropped, "dropped_rows": dropped, "bounded_chunk_rows": 12016, "hwm_rows": 52}}
    (run / "node_summary.json").write_text(json.dumps({
        "nmpc": {"ticks": n_t, "overruns_skipped": 0, "solves": n_t - unsolved,
                 **({"ticks_outside_phase": {"before": outside[0], "after": outside[1], "in_phase": 0}}
                    if outside_field else {})},
        "hil_counts": {"missed_ticks": unsolved, "timeouts": unsolved, "max_consecutive_missed": 1 if unsolved else 0},
        "logs": logs, "events_dropped": events_dropped,
        "writer": {"cbspans_dropped": 0, "cbspans_rows": len(cb), "cbspans_chunk_rows": 120064, "cbspans_hwm_rows": 300,
                   "write_errors": write_errors, "files_with_errors": {"stages.f64": {"short_writes": 1}} if write_errors else {},
                   "console_lines_dropped": console_dropped, "console_queue_peak": 3, "console_queue_cap": 4096,
                   "step_max_ms": {"fflush_fdatasync_one_file": 20.0}},
        "memory": {"rss_kb_after_prefault": 103000}}))
    (run / "raw/logs.json").write_text(json.dumps({"logs": {"stages": {"cols": 14}, "stream": {"cols": 11}}}))
    stages.tofile(run / "raw/stages.f64")
    np.zeros((n_s - dropped, 11)).tofile(run / "raw/stream.f64")
    if io is not None:
        with open(run / "io.csv", "w") as f:
            w = csv.writer(f)
            w.writerow(["t", "psi_some_avg10", "psi_full_avg10", "nr_dirty", "nr_writeback", "dirty_plus_writeback"])
            for r in io:
                w.writerow(r)
    return run


def verdicts(run, mode, node_exit=0):
    return {name: v for v, name, _ in C.check(run, mode, node_exit, 2, 42.0)}


def fails(v):
    return {k for k, x in v.items() if x == "FAIL"}


@pytest.mark.parametrize("mode", ["smoke", "run", "rehearsal"])
def test_a_good_run_passes_every_check(tmp_path, mode):
    v = verdicts(make(tmp_path), mode)
    assert not fails(v), v
    assert v["not part of step 4: /x500/mocap_pose"] == "INFO"


TICKX = "cross-check: the tick-timer count (counts.csv) = ticks + firings outside the dry phase"
GATES = {"ready p99 (logged ticks + unsolved)", "late (logged ticks + unsolved)", "consecutive late"}


@pytest.mark.parametrize("kw,mode,name,coupled", [
    (dict(commands=1), "smoke", "vehicle_commands published", set()),
    (dict(sysid=1), "smoke", "the vehicle's ID from vehicle_status", set()),
    (dict(timesync=False), "smoke", "received: timesync_status", set()),
    (dict(armed=True), "run", "PX4 never armed, never Offboard", set()),
    (dict(dde=3), "run", "dds_decode_errors", set()),
    (dict(outcome=("failed", "preflight")), "run", "completed as a dry run", set()),
    (dict(fixed_in_window=1), "rehearsal", "fixed-hover ticks while the bench odometry is valid", set()),
    (dict(ready_ms=43.0), "run", "ready p99 (logged ticks + unsolved)", GATES),
    (dict(late=25, late_gap=10), "smoke", "late (logged ticks + unsolved)", {"ready p99 (logged ticks + unsolved)"}),
    (dict(late=3), "run", "consecutive late", set()),
    (dict(cb_max_ms=25.0), "run", "largest callback wall time", set()),
    (dict(unsolved=30), "run", "missed ticks (the node's counters)", GATES - {"consecutive late"}),
    (dict(dropped=5), "run", "log rows dropped = 0", set()),
    (dict(write_errors=1), "run", "writer errors", set()),
    (dict(events_dropped=2), "run", "dropped events", set()),
    (dict(console_dropped=7), "run", "dropped console lines", set()),
    (dict(tick_timer_delta=-1), "run", TICKX, set()),
    (dict(server_delta=-2), "run", "cross-check: the server's rows (its last connection) = the requests sent", set()),
    (dict(stream_gap_ms=61.0), "run", "stream timer: largest gap", set()),
    (dict(tick_gap_ms=101.0), "run", "tick timer: largest gap", set()),
    (dict(stream_hz=49.0), "run", "stream rate (the stream timer's starts)", set()),
])
def test_each_check_fails_on_its_own_input(tmp_path, kw, mode, name, coupled):
    v = verdicts(make(tmp_path, **kw), mode)
    assert v[name] == "FAIL", v
    assert fails(v) - {name} <= coupled, fails(v)


@pytest.mark.parametrize("mode", ["smoke", "run", "rehearsal"])
def test_a_dead_solve_chain_fails_in_every_mode(tmp_path, mode):
    v = verdicts(make(tmp_path, solver_dead=True), mode)
    assert v["solver thread"] == "FAIL"


def test_the_gates_are_enforced_in_the_lab_modes(tmp_path):
    for mode in ("smoke", "run"):
        v = verdicts(make(tmp_path / mode, ready_ms=43.0, cb_max_ms=30.0), mode)
        assert v["ready p99 (logged ticks + unsolved)"] == "FAIL" and v["largest callback wall time"] == "FAIL"


def test_dropped_rows_fail_completeness_only_not_the_gates(tmp_path):
    """Rows lost by the writer are unobserved, not unsolved (the counters decide unsolved)."""
    run = make(tmp_path, dropped=257)
    st = np.load(run / "stages.npz")["a"]
    np.savez(run / "stages.npz", a=np.r_[st[:600], st[857:]])  # 257 rows missing, as in run B of 14:04
    s = json.loads((run / "node_summary.json").read_text())
    s["logs"]["stages"]["rows"] = len(st) - 257
    (run / "node_summary.json").write_text(json.dumps(s))
    np.r_[st[:600], st[857:]].tofile(run / "raw/stages.f64")
    assert fails(verdicts(run, "run")) == {"log rows dropped = 0"}


# ---- broken input: FAIL, never PASS
def _truncate(run):
    p = run / "raw/stages.f64"
    p.write_bytes(p.read_bytes()[:-8 * 14])                   # one row short: rows != the node's count


def _misalign(run):
    p = run / "raw/stages.f64"
    p.write_bytes(p.read_bytes() + b"\x00" * 12)               # not a whole row


def _nan(run):
    st = np.load(run / "stages.npz")["a"]
    st[700, 7] = np.nan
    np.savez(run / "stages.npz", a=st)


def _dup(run):
    st = np.load(run / "stages.npz")["a"]
    st[701, 0] = st[700, 0]
    np.savez(run / "stages.npz", a=st)


def _missing_k(run):
    st = np.load(run / "stages.npz")["a"]
    np.savez(run / "stages.npz", a=np.delete(st, [900, 901], axis=0))   # ticks without a row the counters don't report


def _order(run):
    st = np.load(run / "stages.npz")["a"]
    st[800, 1], st[801, 1] = st[801, 1], st[800, 1]
    np.savez(run / "stages.npz", a=st)


def _rm(name):
    return lambda run: (run / name).unlink()


def _counters_vs_server(run):
    s = json.loads((run / "node_summary.json").read_text())
    s["nmpc"]["overruns_skipped"] = 100                        # the node says it sent 100 fewer requests
    (run / "node_summary.json").write_text(json.dumps(s))


@pytest.mark.parametrize("breaker,name", [
    (_truncate, "raw logs whole (.f64 size and rows)"),
    (_misalign, "raw logs whole (.f64 size and rows)"),
    (_nan, "stages log sane"),
    (_dup, "stages log sane"),
    (_missing_k, "stages vs counters (every tick without a row, other than a dropped row, is a reported miss)"),
    (_order, "stages log sane"),
    (_rm("server_solves.csv"), "cross-check: the server's rows (its last connection) = the requests sent"),
    (_rm("raw/counts.csv"), "counts.csv"),
    (_counters_vs_server, "cross-check: the server's rows (its last connection) = the requests sent"),
])
def test_broken_input_fails(tmp_path, breaker, name):
    run = make(tmp_path)
    breaker(run)
    v = verdicts(run, "run")
    assert v.get(name) == "FAIL", v
    assert C.main([str(run), "--mode", "run", "--node-exit", "0"]) == 1


def test_a_missing_summary_fails(tmp_path):
    run = make(tmp_path)
    (run / "node_summary.json").unlink()
    assert C.main([str(run), "--mode", "run", "--node-exit", "0"]) == 1


def test_the_io_maxima_are_reported(tmp_path):
    run = make(tmp_path, io=[[0, 0.0, 0.0, 10, 0, 10], [1, 35.5, 20.1, 90000, 4000, 94000], [2, 1.0, 0.0, 50, 2, 52]])
    r = {name: d for _, name, d in C.check(run, "rehearsal", 0, 2, 42.0)}
    io = json.loads(r["I/O pressure and dirty pages (max)"])
    assert io["psi_some_avg10"] == 35.5 and io["dirty_plus_writeback"] == 94000 and io["samples"] == 3


def test_a_node_exit_other_than_0_fails(tmp_path):
    assert verdicts(make(tmp_path), "run", node_exit=1)["node exit"] == "FAIL"


# go session0-tickcount 3: the firings the node returns from outside the dry phase
@pytest.mark.parametrize("outside", [(1, 0), (0, 1), (1, 1)])
def test_firings_outside_the_dry_phase_are_accounted(tmp_path, outside):
    v = verdicts(make(tmp_path, outside=outside), "rehearsal")
    assert v[TICKX] == "PASS" and not fails(v), fails(v)


@pytest.mark.parametrize("kw", [dict(outside=(2, 0)), dict(outside=(0, 2)),
                                dict(tick_timer_delta=1), dict(outside=(1, 0), tick_timer_delta=1),
                                dict(outside_field=False)])
def test_an_unexplained_tick_timer_difference_fails(tmp_path, kw):
    v = verdicts(make(tmp_path, **kw), "run")
    assert v[TICKX] == "FAIL" and fails(v) == {TICKX}, fails(v)


def test_a_missing_or_malformed_outside_phase_field_fails(tmp_path):
    run = make(tmp_path)
    p = run / "node_summary.json"
    s = json.loads(p.read_text())
    s["nmpc"]["ticks_outside_phase"] = {"before": "1"}
    p.write_text(json.dumps(s))
    assert verdicts(run, "run")[TICKX] == "FAIL"


def test_a_tick_in_phase_without_a_tick_fails_in_a_dry_run(tmp_path):
    run = make(tmp_path, tick_timer_delta=1)
    p = run / "node_summary.json"
    s = json.loads(p.read_text())
    s["nmpc"]["ticks_outside_phase"]["in_phase"] = 1
    p.write_text(json.dumps(s))
    assert verdicts(run, "run")[TICKX] == "FAIL"


@pytest.mark.parametrize("mode", ["smoke", "run"])
def test_fixed_hover_ticks_are_reported_not_gated_in_the_lab_modes(tmp_path, mode):
    """go-step4-lab-session 3.1: indoors without mocap every tick may be a fixed-hover tick; no lab check fails on it."""
    run = make(tmp_path)
    d = np.load(run / "dry.npz")["a"]
    d[:, 2], d[:, 3] = 1.0, 0.0
    np.savez(run / "dry.npz", a=d)
    v = verdicts(run, mode)
    assert not fails(v), fails(v)
    name = "fixed-hover ticks (no valid position; labelled in dry.npz, included in the gates, not gated)"
    assert v[name] == "INFO"
    assert "fixed-hover ticks while the bench odometry is valid" not in v
