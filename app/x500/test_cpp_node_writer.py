"""The log writer of x500_node on the PC's Humble (go-session0-logging 3.1): a writer stuck inside a flush (the test hook
X500_TEST_WRITER_STALL) drops no row while the bounded chunks hold, and counts the rows it drops once they are full;
an injected write error and an injected short write are counted and reported, and step4_check.py FAILs the run.

The chunks hold 120 s at each log's highest expected rate (NodeCore rows(hz)); a dry run without PX4 topics produces
rows at half that rate or less (stream 50 of 100 Hz, ticks 20 of 40 Hz), so its shortest chunk lasts about 240 s.
The stall tests take 2-5 minutes each: they run only with X500_SLOW_TESTS=1."""
import csv
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import threading

import pytest

HERE = Path(__file__).resolve().parent
X = Path.home() / "nmpc_sim/x500_cpp"
NODE = X / "build_humble/x500_node"
WS = X / "humble_ws/install/setup.bash"
pytestmark = pytest.mark.skipif(not (NODE.exists() and WS.exists() and Path("/opt/ros/humble/setup.bash").exists()),
                                reason="the Humble build of x500_node is not on this machine")
slow = pytest.mark.skipif(os.environ.get("X500_SLOW_TESTS") != "1", reason="slow (minutes): X500_SLOW_TESTS=1")


def server():
    lst = socket.create_server(("127.0.0.1", 0))

    def run():
        c, _ = lst.accept()
        lst.close()
        c.sendall(b"config 10 40 25 25 backend=fake\n")
        for _ in c.makefile("rb"):
            c.sendall(("u " + " ".join(["0"] * 75) + "\nJrecomputed 0\nt_compute_us 1.0\nend\n").encode())
    threading.Thread(target=run, daemon=True).start()
    return lst.getsockname()[1]


def dry(tmp: Path, secs: float, **env_extra) -> tuple[int, dict, str]:
    port = server()
    out = tmp / "run"
    flags = (f"--points-dir {HERE}/params/px4cl_points --mode px4cl --ref R1 --yaw-mode tangent --seed 6 --weights 8 "
             f"--px4cl-point x500_est_h0 --gt-off --remote 127.0.0.1:{port} --ref-start --state-est n2b "
             f"--charge-fixed 0.042 --system-time --dry --dry-duration {secs} --out {out}")
    env = {**os.environ, "ROS_LOCALHOST_ONLY": "1", "ROS_DOMAIN_ID": str(60 + os.getpid() % 30),
           "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp", **env_extra}
    r = subprocess.run(["bash", "-c", f"source /opt/ros/humble/setup.bash && source {WS} && exec {NODE} {flags}"],
                       capture_output=True, text=True, timeout=secs + 400, env=env)
    return r.returncode, json.loads((out / "node_summary.json").read_text()), r.stdout + r.stderr


def dropped(s: dict) -> int:
    return sum(v["dropped_rows"] for v in s["logs"].values()) + s["writer"]["cbspans_dropped"]


@slow
@pytest.mark.parametrize("stall_s,secs", [(60, 130), (130, 140)])
def test_a_writer_stalled_within_the_chunks_drops_nothing(tmp_path, stall_s, secs):
    rc, s, log = dry(tmp_path, secs, X500_TEST_WRITER_STALL=f"3,{stall_s}")
    assert rc == 0, log[-1500:]
    assert s["writer"]["max_flush_ms"] >= 1e3 * stall_s * 0.99      # the stall happened, inside one flush
    assert dropped(s) == 0 and s["events_dropped"] == 0 and s["writer"]["console_lines_dropped"] == 0
    assert s["writer"]["write_errors"] == 0
    hw = {k: v["hwm_rows"] / v["bounded_chunk_rows"] for k, v in s["logs"].items() if v["bounded_chunk_rows"]}
    print("chunk fill at the stall (hwm / capacity):", {k: round(v, 3) for k, v in hw.items() if v > 0})


@slow
def test_a_writer_stalled_beyond_the_chunks_counts_the_dropped_rows(tmp_path):
    rc, s, log = dry(tmp_path, 260, X500_TEST_WRITER_STALL="3,250")
    assert rc == 0, log[-1500:]
    d = {k: v["dropped_rows"] for k, v in s["logs"].items() if v["dropped_rows"]}
    assert d and set(d) >= {"stream", "ticks"}, d                  # the 20 and 50 Hz logs fill first (~240 s)
    assert all(s["logs"][k]["hwm_rows"] == s["logs"][k]["bounded_chunk_rows"] for k in d)
    print("dropped rows after a 250 s stall:", d)


@pytest.mark.parametrize("kind", ["short", "error"])
def test_an_injected_write_fault_is_counted_and_fails_the_checker(tmp_path, kind):
    rc, s, log = dry(tmp_path, 6, X500_TEST_WRITER_FAULT=f"{kind}:2")
    assert rc == 0, log[-1500:]                                    # the writer keeps going; the node runs on
    w = s["writer"]
    assert w["write_errors"] >= 1 and w["files_with_errors"], w
    f = next(iter(w["files_with_errors"].values()))
    assert (f["short_writes"] if kind == "short" else f["failed_calls"]) >= 1 and f["last_errno"] != 0
    run = tmp_path / "run"
    subprocess.run([sys.executable, "-s", "-B", str(HERE / "sitl/cpp_arena.py"), str(run)], capture_output=True,
                   timeout=120)
    sys.path.insert(0, str(HERE / "sitl"))
    import step4_check as C
    v = {name: verdict for verdict, name, _ in C.check(run, "run", 0, 2, 42.0)}
    assert v.get("writer errors") == "FAIL", v


# go session0-tickcount 3: tick-timer firings the node returns from outside the dry phase, counted and accounted
def tick_check(tmp: Path) -> tuple[str, str]:
    run = tmp / "run"
    subprocess.run([sys.executable, "-s", "-B", str(HERE / "sitl/cpp_arena.py"), str(run)], capture_output=True,
                   timeout=120)
    sys.path.insert(0, str(HERE / "sitl"))
    import step4_check as C
    name = "cross-check: the tick-timer count (counts.csv) = ticks + firings outside the dry phase"
    r = {n: (verdict, detail) for verdict, n, detail in C.check(run, "run", 0, 2, 42.0)}
    return r[name]


def counts_tick(tmp: Path) -> int:
    rows = list(csv.reader(open(tmp / "run/raw/counts.csv")))
    return int(float(rows[-1][rows[0].index("timer 50 ms (tick)")]))


@pytest.mark.parametrize("extra,forced_before,forced_after", [
    (None, 0, 0),                     # no hook: whatever the start and end race gives (0 or 1 each)
    ("1,0", 1, 0),                    # session 0's run B: a tick before the first stream call
    ("1,1", 1, 1),                    # and one after "done"
    ("2,0", 2, 0),                    # more than one before the start: not the race, FAIL
    ("0,2", 0, 2),
])
def test_tick_firings_outside_the_dry_phase(tmp_path, extra, forced_before, forced_after):
    env = {"X500_TEST_TICK_EXTRA": extra} if extra else {}
    rc, s, log = dry(tmp_path, 6, **env)
    assert rc == 0, log[-1500:]
    op = s["nmpc"]["ticks_outside_phase"]
    # the forced firings, plus at most one from the real race at each end (both timers due at the first spin when the
    # start-up takes >= 50 ms; a tick between "done" and the exit)
    assert op["in_phase"] == 0 and forced_before <= op["before"] <= forced_before + 1, op
    assert forced_after <= op["after"] <= forced_after + 1, op
    assert counts_tick(tmp_path) == s["nmpc"]["ticks"] + op["before"] + op["after"], (counts_tick(tmp_path), s["nmpc"])
    v, detail = tick_check(tmp_path)
    assert v == ("PASS" if op["before"] <= 1 and op["after"] <= 1 else "FAIL"), detail
    if (forced_before, forced_after) == (2, 0) or (forced_before, forced_after) == (0, 2):
        assert v == "FAIL", detail
