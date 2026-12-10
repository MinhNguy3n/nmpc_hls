"""The rclcpp shell x500_node on the PC's Humble (go-session0-fixes 2.2, 2.4): a dry run against a server that answers
"error" mid-run fails with exit 2; the console lines (the startup line, the solver thread's error, the events, "done")
reach the console, printed by the writer thread. Skipped without the Humble build (~/nmpc_sim/x500_cpp/build_humble)."""
import json
import os
from pathlib import Path
import socket
import subprocess
import threading

import pytest

HERE = Path(__file__).resolve().parent
X = Path.home() / "nmpc_sim/x500_cpp"
NODE = X / "build_humble/x500_node"
WS = X / "humble_ws/install/setup.bash"
pytestmark = pytest.mark.skipif(not (NODE.exists() and WS.exists() and Path("/opt/ros/humble/setup.bash").exists()),
                                reason="the Humble build of x500_node is not on this machine")


def fake_server(error_at: int):
    """Answers like px4cl_server (zero controls), then "error" at request error_at (1-based); keeps reading."""
    lst = socket.create_server(("127.0.0.1", 0))
    port = lst.getsockname()[1]
    seen = {"n": 0}

    def run():
        c, _ = lst.accept()
        lst.close()
        c.sendall(b"config 10 40 25 25 backend=fake\n")
        f = c.makefile("rb")
        for _ in f:
            seen["n"] += 1
            if seen["n"] == error_at:
                c.sendall(b"error injected by the test\nend\n")
            else:
                c.sendall(("u " + " ".join(["0"] * 75) + "\nJrecomputed 0\nt_compute_us 1.0\nend\n").encode())
        c.close()
    threading.Thread(target=run, daemon=True).start()
    return port, seen


def test_a_dry_run_whose_server_answers_error_fails_with_exit_2(tmp_path):
    port, seen = fake_server(error_at=20)
    out = tmp_path / "run"
    flags = (f"--points-dir {HERE}/params/px4cl_points --mode px4cl --ref R1 --yaw-mode tangent --seed 6 --weights 8 "
             f"--px4cl-point x500_est_h0 --gt-off --remote 127.0.0.1:{port} --ref-start --state-est n2b "
             f"--charge-fixed 0.042 --system-time --dry --dry-duration 20 --out {out}")
    env = {**os.environ, "ROS_LOCALHOST_ONLY": "1", "ROS_DOMAIN_ID": str(60 + os.getpid() % 30),
           "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp"}
    r = subprocess.run(["bash", "-c", f"source /opt/ros/humble/setup.bash && source {WS} && exec {NODE} {flags}"],
                       capture_output=True, text=True, timeout=60, env=env)
    log = r.stdout + r.stderr
    assert r.returncode == 2, log[-2000:]
    s = json.loads((out / "node_summary.json").read_text())
    assert s["result"]["outcome"] == "failed"
    assert s["result"]["reason"] == "solver thread: server: error injected by the test"
    assert s["nmpc"]["solves"] == 19 and seen["n"] >= 20
    assert "DRY MODE (step 4): no vehicle_command publisher is created" in log      # the startup line (main thread)
    assert "solver thread: server: error injected by the test" in log              # queued, printed by the writer
    assert "done: failed solver thread: server: error injected by the test" in log
    assert log.index("phase dry") < log.index("done: failed")                      # order kept through the queue
