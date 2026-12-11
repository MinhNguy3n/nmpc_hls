"""board_px4cl/step4_lib.sh and step4_board.sh's refusals (go-step4-lab 2.1, 2.5), run on the PC with fakes: the
source stamp, the solve server's address read from its listening socket, the dry-mode start check."""
import os
from pathlib import Path
import socket
import subprocess
import threading
import time

import pytest

K = Path(__file__).resolve().parent / "board_px4cl"
LIB = K / "step4_lib.sh"


def sh(script: str, env=None, timeout=30) -> subprocess.CompletedProcess:
    return subprocess.run(["bash", "-c", f"source '{LIB}'; {script}"], capture_output=True, text=True, timeout=timeout,
                          env={**os.environ, **(env or {})})


def app(tmp: Path) -> Path:
    a = tmp / "app"
    (a / "cpp/src").mkdir(parents=True)
    (a / "cpp/CMakeLists.txt").write_text("project(x)\n")
    (a / "cpp/src/a.cpp").write_text("int a;\n")
    return a


def test_the_source_hash_follows_the_sources_only(tmp_path):
    a = app(tmp_path)
    h1 = sh(f"step4_src_hash '{a}'").stdout.strip()
    assert len(h1) == 64 and sh(f"step4_src_hash '{a}'").stdout.strip() == h1
    (a / "cpp/notes.txt").write_text("not a source\n")
    assert sh(f"step4_src_hash '{a}'").stdout.strip() == h1
    (a / "cpp/src/a.cpp").write_text("int a = 1;\n")
    assert sh(f"step4_src_hash '{a}'").stdout.strip() != h1


def test_the_stamp_check_refuses_a_missing_or_stale_stamp(tmp_path):
    a = app(tmp_path)
    b = tmp_path / "x500_node"
    b.write_text("")
    r = sh(f"step4_check_stamp '{b}' '{a}'")
    assert r.returncode == 1 and "no source stamp" in r.stdout
    h = sh(f"step4_src_hash '{a}'").stdout.strip()
    Path(f"{b}.src_sha256").write_text(h + "\n")
    r = sh(f"step4_check_stamp '{b}' '{a}'")
    assert r.returncode == 0 and "stamp OK" in r.stdout
    (a / "cpp/src/a.cpp").write_text("int a = 2;\n")             # the sources staged after the build
    r = sh(f"step4_check_stamp '{b}' '{a}'")
    assert r.returncode == 1 and "built from other sources" in r.stdout


class Server:
    def __init__(self, host, banner):
        self.s = socket.socket()
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.s.bind((host, 0))
        self.s.listen(4)
        self.port = self.s.getsockname()[1]
        self.banner = banner
        threading.Thread(target=self.loop, daemon=True).start()

    def loop(self):
        while True:
            try:
                c, _ = self.s.accept()
            except OSError:
                return
            c.sendall(self.banner.encode())
            c.close()

    def close(self):
        self.s.close()


@pytest.mark.parametrize("host", ["127.0.0.1", "0.0.0.0"])
def test_the_server_address_is_read_from_its_listening_socket(host):
    srv = Server(host, "px4cl_server model=px4cl_x500_est_h0_W8_axis\n")
    try:
        r = sh(f"step4_server_addr {srv.port}")
        assert r.returncode == 0 and r.stdout.strip() == f"127.0.0.1:{srv.port}"
        r = sh(f"step4_find_server px4cl_x500_est_h0_W8_axis {srv.port} && echo \"S=$STEP4_SERVER\"")
        assert r.returncode == 0 and f"S=127.0.0.1:{srv.port}" in r.stdout and "/proc/net/tcp" in r.stdout
        r = sh(f"step4_find_server px4cl_other_model {srv.port}")
        assert r.returncode == 1 and "not the W8 one" in r.stdout
    finally:
        srv.close()


def test_no_listener_gives_a_refusal_that_names_the_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    r = sh(f"step4_find_server px4cl_x500_est_h0_W8_axis {port}", env={"SERVER": ""})
    assert r.returncode == 1 and f"nothing listens on port {port}" in r.stdout


def test_the_dry_start_check_accepts_the_startup_line_and_stops_a_node_without_it(tmp_path):
    good = tmp_path / "good.sh"
    good.write_text('echo "[WARN] [x500_arena]: DRY MODE (step 4): no vehicle_command publisher is created; ..."\n'
                    "sleep 1; exit 0\n")
    r = sh(f"step4_start_dry_node '{tmp_path}/g.log' bash '{good}' && wait $STEP4_NODE_PID && echo rc=$?")
    assert r.returncode == 0 and "dry mode confirmed" in r.stdout and "rc=0" in r.stdout
    bad = tmp_path / "bad.sh"                                  # e.g. the 4a76e9d build, or a build without --dry
    bad.write_text("echo starting; sleep 30\n")
    t0 = time.monotonic()
    r = sh(f"step4_start_dry_node '{tmp_path}/b.log' bash '{bad}'", env={"STEP4_DRY_WAIT_S": "1"})
    assert r.returncode == 1 and "did not confirm dry mode" in r.stdout and time.monotonic() - t0 < 10
    assert subprocess.run(["pgrep", "-f", str(bad)], capture_output=True).returncode == 1   # stopped
    old = tmp_path / "old.sh"                                  # exits at once (parse_args throws on --dry)
    old.write_text("echo \"terminate called: invalid_argument --dry\" >&2; exit 134\n")
    r = sh(f"step4_start_dry_node '{tmp_path}/o.log' bash '{old}'")
    assert r.returncode == 1 and "invalid_argument" in r.stdout


def test_step4_board_refuses_a_binary_without_a_matching_stamp(tmp_path):
    a = app(tmp_path)
    b = tmp_path / "x500_node"
    b.write_text("#!/bin/bash\n")
    b.chmod(0o755)
    env = {"APP": str(a), "CPP_BIN": str(b), "STEP4_HOME": str(tmp_path), "STEP4_NO_AGENT_CHECK": "1"}
    r = subprocess.run(["bash", str(K / "step4_board.sh"), "smoke"], capture_output=True, text=True, timeout=60,
                       env={**os.environ, **env})
    assert r.returncode == 1 and "no source stamp" in r.stdout
    r = subprocess.run(["bash", str(K / "step4_board.sh"), "bogus"], capture_output=True, text=True, timeout=60)
    assert r.returncode == 1 and "usage" in r.stdout


@pytest.mark.parametrize("host,rc", [("127.0.0.1", 0), ("0.0.0.0", 1)])
def test_the_agent_socket_check(tmp_path, host, rc):
    fake = tmp_path / f"fake_agent_{host.replace('.', '_')}.py"   # a process holding a UDP socket, as the agent does
    fake.write_text(f"import socket, time\ns = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)\n"
                    f"s.bind(('{host}', 0))\ntime.sleep(20)\n")
    p = subprocess.Popen(["python3", str(fake)])
    try:
        time.sleep(0.5)
        r = sh(f"step4_agent_sockets '{fake.name}'")
        assert r.returncode == rc, r.stdout
        assert ("PASS" if rc == 0 else "FAIL") in r.stdout
    finally:
        p.kill()
    r = sh("step4_agent_sockets 'no_such_agent_process_x'")
    assert r.returncode == 2 and "INFO" in r.stdout


def test_the_proc_snapshot_reads_the_board_and_an_agent_process(tmp_path):
    """go-step4-lab-session 5: a fake agent named MicroXRCEAgent (a copy of sleep); the snapshot parses in
    analyze_step4.proc_snapshots."""
    fake = tmp_path / "MicroXRCEAgent"
    fake.write_bytes(Path("/bin/sleep").read_bytes())
    fake.chmod(0o755)
    p = subprocess.Popen([str(fake), "30"])
    try:
        run = tmp_path / "run"
        run.mkdir()
        assert sh(f"step4_proc_snapshot '{run}/proc_before.txt'").returncode == 0
        t0 = time.time()
        while time.time() - t0 < 0.3:
            pass
        assert sh(f"step4_proc_snapshot '{run}/proc_after.txt'").returncode == 0
        txt = (run / "proc_after.txt").read_text()
        assert f"agent_pid {p.pid}" in txt and "agent_rss_kb " in txt and txt.startswith("uptime ")
        import sys
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "x500"))
        import analyze_step4 as A
        r = A.proc_snapshots(run)
        assert 0 <= r["board_cpu_busy_pct"] <= 100 and r["agent_cpu_pct_of_one_core"] >= 0 and "agent_rss_kb" in r, r
    finally:
        p.kill()
