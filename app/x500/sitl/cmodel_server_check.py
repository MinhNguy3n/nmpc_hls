#!/usr/bin/env python3
"""The PC-side link server for the C++ node's SIL (go-cpp-node 2.3): app/kria-pynq/px4cl_server.py --backend cmodel
relays each request to the C model's serve binary (the binary the Python SIL node runs in-process, planner_cl.Solver).
Shown here: its replies, as the link client reads them (hil_link.RemoteSolver), are identical to the in-process
solver's (planner_cl.Solver: useq and J) on the slice's requests (the committed identity reference's request texts,
in order; the first one carries the seed). Label: SIL tooling check (PC).

    python3 cmodel_server_check.py [--weights 8] [--point x500_est_h0] [--port 5791]
Prints "SERVER CHECK PASS" or "SERVER CHECK FAIL: ..." (exit 0 / 1).
"""
from __future__ import annotations

import argparse
from pathlib import Path
import subprocess
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parent
APP = HERE.parent
sys.path.insert(0, str(APP))
import hil_link as HL  # noqa: E402
import planner_cl as PC  # noqa: E402

REF = APP / "params/replay/slice_R1_seed6_60_identity_ref.npz"
SERVER = APP.parent / "kria-pynq" / "px4cl_server.py"


def parse(req: str):
    v = [float(x) for x in req.split()]
    seed = int(v[0])
    i = 1
    x = np.array(v[i:i + 12]); i += 12
    xref = np.array(v[i:i + 300]).reshape(25, 12); i += 300
    u = np.array(v[i:i + 3]); i += 3
    warm = np.array(v[i:i + 75]).reshape(25, 3)
    return seed, x, xref, u, warm


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--weights", type=int, default=8)
    ap.add_argument("--point", default="x500_est_h0")
    ap.add_argument("--port", type=int, default=5791)
    a = ap.parse_args(argv)
    PC.use_point(a.point)
    binary = PC.solver_binary(a.weights)
    reqs = [str(r) for r in np.load(REF)["req"]]
    seed = parse(reqs[0])[0]
    local = PC.Solver(binary, seed)
    srv = subprocess.Popen([sys.executable, "-s", str(SERVER), "--backend", "cmodel", "--binary", str(binary),
                            "--port", str(a.port), "--once"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        srv.stdout.readline()                          # "px4cl_server: backend cmodel, listening on ..."
        for _ in range(50):
            try:
                remote = HL.RemoteSolver("127.0.0.1", a.port, seed, timeout_s=5.0)
                break
            except OSError:
                time.sleep(0.1)
        fails = []
        for j, req in enumerate(reqs):
            _, x, xref, u, warm = parse(req)
            ul, Jl = local.solve(x, xref, u, warm)
            ur, Jr = remote.solve(x, xref, u, warm)
            if ul.tobytes() != ur.tobytes() or np.float64(Jl).tobytes() != np.float64(Jr).tobytes():
                fails.append(j)
        remote.close()
    finally:
        local.close()
        srv.wait(timeout=10)
    print(f"cmodel server vs in-process solver: {len(reqs)} requests (W{a.weights}, {a.point}), {len(fails)} differ")
    print("SERVER CHECK PASS" if not fails else f"SERVER CHECK FAIL: requests {fails[:10]}")
    return 0 if not fails else 1


if __name__ == "__main__":
    raise SystemExit(main())
