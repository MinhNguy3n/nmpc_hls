"""px4cl_server.serve_connection's socket I/O (go-session0-fixes 2.1): queued requests (a server that fell behind,
as in session 0 on 2026-12-10) are all read whole and answered in order. Runs under the suite's /usr/bin/python3
(3.10.12, the board's version)."""
import socket
import sys
import threading
import time

import pytest

import px4cl_server as srv


class SlowEcho(srv.Echo):
    """The echo backend, with a delay on the first solve: the client's next requests queue meanwhile."""
    def __init__(self, first_delay_s=0.3):
        self.first = first_delay_s

    def solve(self, vals):
        if self.first:
            time.sleep(self.first)
            self.first = 0.0
        return super().solve(vals)


def request(i: int) -> str:
    v = [0.0] * srv.N_IN
    v[0] = 7 if i == 0 else 0
    for j in range(srv.N_IN - srv.NH * srv.NU, srv.N_IN):   # the warm start: echoed back as u, tagged by i
        v[j] = 1000.0 * i + j
    return " ".join(f"{x:.9g}" for x in v)


def replies(sock, n, timeout_s=5.0):
    sock.settimeout(timeout_s)
    buf, out = b"", []
    while len(out) < n:
        chunk = sock.recv(65536)
        if not chunk:
            break
        buf += chunk
        while b"end\n" in buf:
            rep, buf = buf.split(b"end\n", 1)
            out.append(rep.decode())
    return out


@pytest.mark.parametrize("n", [3, 5, 12])
def test_queued_requests_are_read_whole_and_answered_in_order(n):
    lst = socket.create_server(("127.0.0.1", 0))
    cli = socket.create_connection(lst.getsockname(), timeout=5)
    con, _ = lst.accept()
    lst.close()
    th = threading.Thread(target=lambda: srv.serve_connection(con, SlowEcho(), None, stamps=False), daemon=True)
    th.start()
    cfg = cli.makefile("rb").readline().decode()
    assert cfg.startswith("config ")
    cli.sendall(("\n".join(request(i) for i in range(n)) + "\n").encode())   # all at once: queued at the server
    reps = replies(cli, n)
    cli.close()
    th.join(timeout=5)
    con.close()
    assert len(reps) == n and not any(r.startswith("error") for r in reps), reps[:2]
    for i, r in enumerate(reps):                                # each reply echoes its own request's warm start
        u = [float(x) for x in r.splitlines()[0].split()[1:]]
        assert u[0] == 1000.0 * i + (srv.N_IN - srv.NH * srv.NU)


@pytest.mark.skipif(sys.version_info[:2] != (3, 10), reason="the CPython 3.10 behaviour behind the bug (control)")
def test_control_the_former_text_mode_file_loses_the_queue_on_python_3_10():
    a, b = socket.socketpair()
    b.settimeout(1.0)
    f = b.makefile("rw", buffering=1, newline="\n")
    a.sendall(("x " * 391 + "\n").encode() * 3)
    assert len(f.readline().split()) == 391
    f.write("u 1\nend\n")
    f.flush()
    with pytest.raises(TimeoutError):                          # the two queued lines were discarded by the write
        f.readline()
