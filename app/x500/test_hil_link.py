"""H2 link tests on localhost (no board, no Gazebo): the server's protocol, RemoteSolver's timeout handling, and
bit-identical results through the link against the local C model (same binary, same seed)."""

from __future__ import annotations

from pathlib import Path
import socket
import sys
import threading
import time

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "kria-pynq"))
import hil_link as HL  # noqa: E402
import planner_cl as PC  # noqa: E402
import px4cl_server as SRV  # noqa: E402


def free_port() -> int:
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def start_server(backend) -> int:
    port = free_port()
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", port))
    srv.listen(1)

    def loop():
        conn, _ = srv.accept()
        with conn:
            try:
                SRV.serve_connection(conn, backend, None)
            except OSError:
                pass
        srv.close()
    threading.Thread(target=loop, daemon=True).start()
    return port


def record(rng):
    return (rng.uniform(-1, 1, 12), rng.uniform(-1, 1, (25, 12)), rng.uniform(-50, 50, 3),
            rng.uniform(-100, 100, (25, 3)))


def test_echo_round_trip_and_timing():
    rs = HL.RemoteSolver("127.0.0.1", start_server(SRV.Echo()), seed=3, timeout_s=1.0)
    assert rs.backend == "echo" and rs.config == [10, 40, 25, 25]
    x, xref, uc, warm = record(np.random.default_rng(1))
    u, J = rs.solve(x, xref, uc, warm)
    assert np.allclose(u, warm, rtol=1e-8) and J == 0.0
    assert len(rs.timing) == 1 and rs.timing[0][0] > 0 and rs.timing[0][1] >= 0
    rs.close()


class FakeOverlay(SRV.Echo):
    name = "overlay"
    model_name = "px4cl_x500_est_h0_W8_axis"


def test_the_client_reads_the_overlay_model_name_and_older_servers_give_a_question_mark():
    rs = HL.RemoteSolver("127.0.0.1", start_server(FakeOverlay()), seed=1, timeout_s=1.0)
    assert (rs.backend, rs.model) == ("overlay", "px4cl_x500_est_h0_W8_axis")
    rs.close()
    rs = HL.RemoteSolver("127.0.0.1", start_server(SRV.Echo()), seed=1, timeout_s=1.0)
    assert rs.model == "?"                         # no model= token: the W8 bench and hil_rtt --expect-model refuse
    rs.close()


class Slow(SRV.Echo):
    name = "slow"

    def __init__(self):
        self.calls = 0

    def solve(self, vals):
        self.calls += 1
        if self.calls == 1:
            time.sleep(0.3)                       # the first solve misses the deadline
        return [v + self.calls for v in vals[1 + 12 + 300 + 3:]], float(self.calls)


def test_timeout_then_late_reply_is_discarded():
    rs = HL.RemoteSolver("127.0.0.1", start_server(Slow()), seed=1, timeout_s=0.1)
    x, xref, uc, warm = record(np.random.default_rng(2))
    with pytest.raises(HL.SolveTimeout):
        rs.solve(x, xref, uc, warm)
    assert rs.owed == 1 and rs.timeouts == 1
    time.sleep(0.3)
    u, J = rs.solve(x, xref, uc, warm)           # the reply of call 2, not the late reply of call 1
    assert J == 2.0 and np.allclose(u, warm + 2) and rs.owed == 0


def test_bad_request_gets_an_error_line():
    port = start_server(SRV.Echo())
    s = socket.create_connection(("127.0.0.1", port), timeout=2)
    f = s.makefile("rw")
    assert f.readline().startswith("config ")
    f.write("1 2 3\n")
    f.flush()
    assert f.readline().startswith("error expected 391 values")
    s.close()


@pytest.mark.skipif(not PC.solver_binary(3).exists(), reason="PX4CL W3 C model not built")
def test_cmodel_through_the_link_is_bit_identical_to_the_local_solver():
    rng = np.random.default_rng(7)
    recs = [record(rng) for _ in range(4)]
    local = PC.Solver(PC.solver_binary(3), 11)
    remote = HL.RemoteSolver("127.0.0.1", start_server(SRV.CModel(str(PC.solver_binary(3)))), seed=11, timeout_s=30)
    try:
        for x, xref, uc, warm in recs:
            ul, Jl = local.solve(x, xref, uc, warm)
            ur, Jr = remote.solve(x, xref, uc, warm)
            assert np.array_equal(ul, ur) and Jl == Jr
    finally:
        local.close()
        remote.close()


def raw_replies(backend, lines, stamps):
    """Send recorded request lines to a fresh server connection; return each reply's lines (up to "end")."""
    port = free_port()
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", port))
    srv.listen(1)

    def loop():
        conn, _ = srv.accept()
        with conn:
            SRV.serve_connection(conn, backend, None, stamps=stamps)
        srv.close()
    th = threading.Thread(target=loop, daemon=True)
    th.start()
    s = socket.create_connection(("127.0.0.1", port), timeout=30)
    f = s.makefile("rw", newline="\n")
    assert f.readline().startswith("config ")
    out = []
    for ln in lines:
        f.write(ln.strip() + "\n")
        f.flush()
        rep = []
        while True:
            r = f.readline().strip()
            if r == "end":
                break
            rep.append(r)
        out.append(rep)
    s.close()
    th.join(5)
    return out


def _recorded_requests():
    ref = np.load(HERE / "params/replay/slice_R1_seed6_60_identity_ref.npz")
    return [str(r) for r in ref["req"]]


@pytest.mark.parametrize("which", ["echo", "cmodel"])
def test_stamped_server_returns_the_same_values_as_the_unstamped_one(which):
    """go-rtt-diagnostic-session 3.1: the t_srv stamps are the only difference; plan, J and every other field are
    unchanged on the 60 recorded HIL W8 requests (cmodel: two fresh W8 C-model servers, same request stream)."""
    lines = _recorded_requests()
    assert len(lines) == 60
    if which == "echo":
        make = SRV.Echo
    else:
        b = next((PC.solver_binary(w) for w in (8, 3) if PC.solver_binary(w).exists()), None)   # (same request format)
        if b is None:
            pytest.skip("no PX4CL C model built")
        make = lambda: SRV.CModel(str(b))                                    # noqa: E731
        lines = lines[:12]                                                   # (each C-model solve takes a while)
    a, b_ = make(), make()
    try:
        st, un = raw_replies(a, lines, True), raw_replies(b_, lines, False)
    finally:
        a.close(), b_.close()
    drop = ("t_compute_us", "t_hw_us", "t_srv")
    for r_st, r_un in zip(st, un):
        tsrv = [ln for ln in r_st if ln.startswith("t_srv ")]
        assert len(tsrv) == 1 and not any(ln.startswith("t_srv") for ln in r_un)
        t_recv, t_send = (float(v) for v in tsrv[0].split()[1:])
        assert 0 <= t_send - t_recv < 30
        assert [ln for ln in r_st if not ln.startswith(drop)] == [ln for ln in r_un if not ln.startswith(drop)]


def test_the_client_reads_the_server_stamps_and_works_without_them():
    for stamps in (True, False):
        port = free_port()
        srv = socket.socket()
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("127.0.0.1", port))
        srv.listen(1)

        def loop(srv=srv, stamps=stamps):
            conn, _ = srv.accept()
            with conn:
                try:
                    SRV.serve_connection(conn, SRV.Echo(), None, stamps=stamps)
                except OSError:
                    pass
            srv.close()
        threading.Thread(target=loop, daemon=True).start()
        rs = HL.RemoteSolver("127.0.0.1", port, seed=1, timeout_s=1.0)
        x, xref, uc, warm = record(np.random.default_rng(3))
        rs.solve(x, xref, uc, warm)
        _, t0, t_rep = rs.marks
        r, w = rs.srv_marks
        if stamps:
            assert t0 <= r <= w <= t_rep                     # one monotonic clock: send <= read <= write <= reply
        else:
            assert np.isnan(r) and np.isnan(w)
        rs.close()
