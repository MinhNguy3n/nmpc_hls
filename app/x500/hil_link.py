"""PC side of the X500 HIL link (handoff 2026-12-04, H2): RemoteSolver, the planner_cl.Solver API over TCP to
app/kria-pynq/px4cl_server.py. Offline/SITL only; the server only computes.

solve() sends one request and waits for its reply up to `timeout_s` (default: Ts = 50 ms, wall time). On a timeout
it raises SolveTimeout and remembers that a reply is still owed: the server answers requests in order, so the late
reply is read and discarded before the next one is used. Every completed solve records the round-trip time (PC
wall clock, send to "end"), the server's own compute time (its t_compute_us line) and, with the overlay backend,
the PL run time (t_hw_us; NaN otherwise) in `self.timing`.
"""

from __future__ import annotations

import socket
import time

import numpy as np

NH, NU, NX = 25, 3, 12


class SolveTimeout(RuntimeError):
    pass


class RemoteSolver:
    def __init__(self, host: str, port: int, seed: int, timeout_s: float = 0.05, connect_timeout_s: float = 3.0,
                 expect_config=(10, 40, NH, NH)):
        self.sock = socket.create_connection((host, port), timeout=connect_timeout_s)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.buf = b""
        self.timeout_s = float(timeout_s)
        cfg = self._readline(connect_timeout_s).split()
        if not cfg or cfg[0] != "config":
            raise RuntimeError(f"no config line from {host}:{port}")
        self.config = [int(v) for v in cfg[1:5]]
        self.backend = next((c.split("=", 1)[1] for c in cfg[5:] if c.startswith("backend=")), "?")
        self.model = next((c.split("=", 1)[1] for c in cfg[5:] if c.startswith("model=")), "?")
        if expect_config and tuple(self.config) != tuple(expect_config):
            self.close()
            raise RuntimeError(f"server reports {cfg}, expected {expect_config}")
        self.seed, self.first = int(seed), True
        self.owed = 0                    # replies of timed-out requests still to be discarded
        self.timing = []                 # (rtt_s, t_compute_s, t_hw_s) per completed solve
        self.marks = (float("nan"),) * 3  # (2026-12-06) the last solve: (call, request sent, reply read), monotonic
        self.srv_marks = (float("nan"),) * 2  # (2026-12-07) the server's (request read, reply written) stamps, if sent
        self.timeouts = 0

    def _readline(self, timeout_s: float) -> str:
        deadline = time.monotonic() + timeout_s
        while b"\n" not in self.buf:
            left = deadline - time.monotonic()
            if left <= 0:
                raise socket.timeout()
            self.sock.settimeout(left)
            chunk = self.sock.recv(65536)
            if not chunk:
                raise ConnectionError("server closed the connection")
            self.buf += chunk
        line, self.buf = self.buf.split(b"\n", 1)
        return line.decode()

    def _read_reply(self, timeout_s: float) -> dict:
        deadline = time.monotonic() + timeout_s
        rep = {}
        while True:
            ln = self._readline(max(0.0, deadline - time.monotonic()))
            key, *vals = ln.split() or [""]
            if key == "end":
                return rep
            if key == "error":
                raise RuntimeError("server: " + ln)
            if key in ("u", "Jrecomputed", "t_compute_us", "t_hw_us", "t_srv"):
                rep[key] = [float(v) for v in vals]

    def solve(self, x, xref, u_curr, warm):
        self.send(x, xref, u_curr, warm)
        return self.receive()

    def send(self, x, xref, u_curr, warm):
        """The request (2026-12-06: split from solve so that the node's tick can send it itself; same bytes)."""
        self._t_call = time.monotonic()
        rec = [self.seed if self.first else 0, *np.asarray(x, float), *np.asarray(xref, float).ravel(),
               *np.asarray(u_curr, float), *np.asarray(warm, float).ravel()]
        self.first = False
        self._t0 = time.monotonic()
        self.sock.sendall((" ".join(f"{v:.9g}" for v in rec) + "\n").encode())

    def receive(self):
        """The reply to the last send(), within timeout_s of the send (late replies of earlier timeouts discarded)."""
        t0 = self._t0
        try:
            while self.owed:                              # late replies of earlier timed-out requests
                self._read_reply(max(0.0, t0 + self.timeout_s - time.monotonic()))
                self.owed -= 1
            rep = self._read_reply(max(0.0, t0 + self.timeout_s - time.monotonic()))
        except socket.timeout:
            self.owed += 1
            self.timeouts += 1
            raise SolveTimeout(f"no reply within {1e3 * self.timeout_s:.0f} ms") from None
        t_rep = time.monotonic()
        rtt = t_rep - t0
        self.marks = (self._t_call, t0, t_rep)
        self.srv_marks = tuple(rep["t_srv"][:2]) if len(rep.get("t_srv", [])) >= 2 else (float("nan"),) * 2
        nan = [float("nan")]
        self.timing.append((rtt, rep.get("t_compute_us", nan)[0] * 1e-6, rep.get("t_hw_us", nan)[0] * 1e-6))
        return np.asarray(rep["u"]).reshape(NH, NU), float(rep["Jrecomputed"][0])

    def close(self):
        try:
            self.sock.close()
        except Exception:
            pass
