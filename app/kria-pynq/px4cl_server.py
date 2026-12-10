#!/usr/bin/env python3
"""PX4CL solve server for the X500 HIL (handoff 2026-12-04, H2). Runs on the KV260 (or the PC, for tests). It only
computes: it never talks to PX4, the Pixhawk or the drone.

Protocol: exactly the C model's serve mode (main_hls_validate serve), over TCP, one client at a time.
  on connect   server -> "config n_S maxiter Nh Nu backend=<name>"
                (overlay backend: also "rng=free-running model=<manifest model name>", e.g. px4cl_x500_est_h0_W8_axis)
  request      client -> one line: seed x[12] xref[25*12] u_curr[3] warm[25*3]   (seed > 0 reseeds; 0 = keep)
  reply        server -> "u <75 values>" / "Jrecomputed <J>" / "t_compute_us <board compute time>" / "end"
The t_compute_us line is the only addition; clients that read up to "end" and pick "u" and "Jrecomputed" (as
app/x500/planner_cl.Solver does) ignore it. Since 2026-12-07 (go-rtt-diagnostic-session 3.1) one more optional line
before "end": "t_srv <t_srv_recv> <t_srv_send>", the server's time.monotonic() (s; one clock for all processes on the
board) when the request line was fully read and just before the reply is written; --no-stamps leaves it out. The
computed values do not depend on it (app/x500/test_hil_link.py compares stamped and unstamped replies).

Backends:
  echo     returns the warm start as the plan and J = 0 (no compute): measures the link and the Python overhead
  cmodel   relays to a local serve binary (--binary): the float/half C model, for tests on the PC
  overlay  the PX4CL overlay (overlay-px4cl, n_U = 3) through NmpcOverlay, on the KV260 only (H2, 2026-12-05).
           The PL must already hold that bitstream in this boot (prep_px4cl.sh; NmpcOverlay(download=False)
           refuses otherwise, because touching an unprogrammed PL freezes the board). Inputs and outputs are
           encoded/decoded in Q17.15 by NmpcOverlay, in the same units as the C model (normalized controls).
           Seeds are accepted and ignored: the PL's random generator is free-running and cannot be seeded, as
           the C model's serve mode notes ("0 continues the current random stream, as the hardware's
           free-running generator does"). So board plans equal no C-model solve element-wise; they are
           compared statistically (app/x500/h2_bench_replay.py). "Jrecomputed" is the PL's own final
           bestfitness (half-precision model, Q17.15), not a float recomputation. One extra reply line,
           "t_hw_us", is the PL run time (ap_start to ap_done, polled); t_compute_us also covers the
           encode, cache flush and decode. A PL timeout (--hw-timeout) answers "error" and stops the server.

    python3 px4cl_server.py --backend echo --bind 10.42.0.29 --port 5760
    sudo bash serve_px4cl.sh            (on the board: the overlay backend, in the PYNQ environment)
Standard library only for echo and cmodel (overlay: numpy and pynq). Ctrl-C stops it. Each connection's
per-solve times go to --log (CSV: wall time, n, t_compute_us, t_hw_us) when given.
"""

from __future__ import annotations

import argparse
import socket
import subprocess
import sys
import time

NX, NH, NU = 12, 25, 3
N_IN = 1 + NX + NX * NH + NU + NH * NU          # 391 values per request


class Echo:
    name = "echo"
    config = (10, 40, NH, NH)

    def solve(self, vals):
        warm = vals[1 + NX + NX * NH + NU:]
        return warm, 0.0

    def close(self):
        pass


class CModel:
    name = "cmodel"

    def __init__(self, binary: str):
        self.proc = subprocess.Popen([binary, "serve"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                                     bufsize=1)
        cfg = self.proc.stdout.readline().split()
        if not cfg or cfg[0] != "config":
            raise RuntimeError(f"{binary}: no config line")
        self.config = tuple(int(v) for v in cfg[1:5])

    def solve(self, vals):
        self.proc.stdin.write(" ".join(repr(v) if isinstance(v, float) else str(v) for v in vals) + "\n")
        self.proc.stdin.flush()
        u, J = None, None
        for ln in iter(self.proc.stdout.readline, ""):
            parts = ln.split()
            if not parts:
                continue
            if parts[0] == "end":
                return u, J
            if parts[0] == "u":
                u = [float(v) for v in parts[1:]]
            elif parts[0] == "Jrecomputed":
                J = float(parts[1])
        raise RuntimeError("C model exited")

    def close(self):
        try:
            self.proc.stdin.close()
            self.proc.wait(timeout=5)
        except Exception:
            self.proc.kill()


class Overlay:
    """The PX4CL overlay on the KV260 (NmpcOverlay from this folder's nmpc_overlay.py)."""
    name = "overlay"

    def __init__(self, overlay_dir: str, hw_timeout_s: float = 1.0):
        import numpy as np
        from nmpc_overlay import NmpcOverlay
        self.np = np
        self.ov = NmpcOverlay(overlay_dir, download=False)
        m, sv = self.ov.model, self.ov.solver
        if (m["nx"], m["nu"], m["horizon"]) != (NX, NU, NH):
            self.ov.close()
            raise SystemExit(f"{overlay_dir}: manifest model {m} is not the PX4CL shape nx {NX}, nu {NU}, horizon {NH}")
        self.config = (sv["particles"], sv["iterations"], NH, NH)
        try:                              # the manifest NmpcOverlay has just checked (its model dict keeps shapes only)
            import json
            from pathlib import Path
            name = json.loads((Path(overlay_dir).expanduser() / "manifest.json").read_text())["model"]["name"]
        except (OSError, KeyError, TypeError, ValueError):
            name = "?"
        self.model_name = str(name).replace(" ", "_") or "?"
        self.hw_timeout_s = float(hw_timeout_s)
        self.t_hw_s = float("nan")

    def solve(self, vals):
        np = self.np
        i = 1
        x = np.asarray(vals[i:i + NX], float); i += NX
        xref = np.asarray(vals[i:i + NX * NH], float).reshape(NH, NX); i += NX * NH
        u_curr = np.asarray(vals[i:i + NU], float); i += NU
        warm = np.asarray(vals[i:i + NU * NH], float).reshape(NH, NU)
        r = self.ov.solve(x, xref, u_curr, warm, timeout_seconds=self.hw_timeout_s)
        self.t_hw_s = r.elapsed_seconds
        return r.control_sequence.ravel().tolist(), float(r.best_fitness[-1])

    def close(self):
        self.ov.close()


def make_backend(a):
    if a.backend == "echo":
        return Echo()
    if a.backend == "cmodel":
        if not a.binary:
            raise SystemExit("--backend cmodel needs --binary")
        return CModel(a.binary)
    if not a.overlay_dir:
        raise SystemExit("--backend overlay needs --overlay-dir (the overlay-px4cl folder on the board)")
    return Overlay(a.overlay_dir, a.hw_timeout)


def serve_connection(conn, backend, log, inject=None, stamps=True):
    conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    # (go-session0-fixes 2.1, 2026-12-10) a binary reader and a SEPARATE binary writer: the former text-mode
    # makefile("rw") lost queued requests on Python 3.10 (TextIOWrapper.write() discards the decoded read-ahead), so
    # after a stall of more than one tick the next request was read from its middle ("expected 391 values, got N").
    # The framing, the config line and the "end" lines are unchanged.
    rf = conn.makefile("rb")
    wf = conn.makefile("wb")

    class _W:                                      # the text interface the code below writes through
        @staticmethod
        def write(text):
            wf.write(text.encode())

        @staticmethod
        def flush():
            wf.flush()
    f = _W()
    c = backend.config
    extra = f" rng=free-running model={backend.model_name}" if backend.name == "overlay" else ""
    f.write(f"config {c[0]} {c[1]} {c[2]} {c[3]} backend={backend.name}{extra}\n")
    f.flush()
    n = 0
    for raw in rf:
        t_recv = time.monotonic()                  # the request line fully read (go-rtt-diagnostic-session 3.1)
        line = raw.decode()
        parts = line.split()
        if not parts:
            continue
        if len(parts) != N_IN:
            f.write(f"error expected {N_IN} values, got {len(parts)}\nend\n")
            f.flush()
            continue
        vals = [float(v) for v in parts]
        vals[0] = int(vals[0])
        t0 = time.perf_counter_ns()
        try:
            u, J = backend.solve(vals)
        except TimeoutError as e:                  # the PL did not finish: stop serving (do not touch it again)
            f.write(f"error {e}\nend\n")
            f.flush()
            raise
        dt_us = (time.perf_counter_ns() - t0) / 1e3
        if inject and n % inject[0] == inject[0] - 1:
            time.sleep(inject[1])                  # PLUMBING TEST ONLY (--inject-delay): a deliberately late reply
            dt_us = (time.perf_counter_ns() - t0) / 1e3
        hw_us = 1e6 * getattr(backend, "t_hw_s", float("nan"))
        hw = f"t_hw_us {hw_us:.1f}\n" if hw_us == hw_us else ""
        body = "u " + " ".join(f"{v:.9g}" for v in u) + f"\nJrecomputed {J:.6f}\nt_compute_us {dt_us:.1f}\n{hw}"
        if stamps:
            body += f"t_srv {t_recv:.6f} {time.monotonic():.6f}\n"
        f.write(body + "end\n")
        f.flush()
        n += 1
        if log:
            log.write(f"{time.time():.6f},{n},{dt_us:.1f},{hw_us:.1f}\n")
    return n


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--backend", choices=("echo", "cmodel", "overlay"), default="echo")
    ap.add_argument("--binary", default=None, help="cmodel: the serve binary")
    ap.add_argument("--bind", default="127.0.0.1", help="address to listen on (the KV260's wired address for HIL)")
    ap.add_argument("--port", type=int, default=5760)
    ap.add_argument("--log", default=None, help="CSV of per-solve compute times (wall time, n, t_compute_us)")
    ap.add_argument("--once", action="store_true", help="exit after the first connection closes")
    ap.add_argument("--overlay-dir", default=None, help="overlay: the overlay-px4cl folder (programmed by prep_px4cl.sh)")
    ap.add_argument("--hw-timeout", type=float, default=1.0, help="overlay: s; a PL solve longer than this stops the server")
    ap.add_argument("--no-stamps", action="store_true",
                    help="leave out the reply's t_srv line (the server-side monotonic receive/send stamps)")
    ap.add_argument("--inject-delay", default=None, metavar="N:S",
                    help="PLUMBING TEST ONLY (echo/cmodel): every Nth reply is delayed by S seconds")
    a = ap.parse_args(argv)
    inject = None
    if a.inject_delay:
        if a.backend == "overlay":
            raise SystemExit("--inject-delay is for plumbing tests (echo/cmodel), never with the overlay")
        n_, s_ = a.inject_delay.split(":")
        inject = (int(n_), float(s_))
    # Bind first: a server that cannot get its port must exit before it creates an NmpcOverlay (which writes the
    # PL's argument registers) - H2, 2026-12-05.
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((a.bind, a.port))
    srv.listen(1)
    try:
        backend = make_backend(a)
    except BaseException:
        srv.close()
        raise
    log = open(a.log, "a", buffering=1) if a.log else None
    print(f"px4cl_server: backend {backend.name}, listening on {a.bind}:{a.port}", flush=True)
    try:
        while True:
            conn, peer = srv.accept()
            print(f"connection from {peer[0]}:{peer[1]}", flush=True)
            with conn:
                try:
                    n = serve_connection(conn, backend, log, inject, stamps=not a.no_stamps)
                except (ConnectionResetError, BrokenPipeError):
                    n = -1
                except TimeoutError as e:
                    print(f"PL timeout, stopping: {e}", flush=True)
                    break
            print(f"connection closed after {n} solves", flush=True)
            if a.once:
                break
    except KeyboardInterrupt:
        pass
    finally:
        srv.close()
        backend.close()
        if log:
            log.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
