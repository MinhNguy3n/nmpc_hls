"""Plan Task 4 replay test: on the C++ node's 19 replay cases, the C++ SQP backend's first-stage v_sp matches the
Python reference (sqp_reference.py, Python acados) to <= 1e-6 m/s, request by request, for every arm the node runs.

The request sequences are the node's own (x500_replay OUT/requests.txt from the 19 identity cases). Make them, then
run the test (offline only; never during a Gazebo run):

    . app/x500/nmpc27/env.sh
    cmake -S app/x500/cpp -B BUILD -DX500_SQP=ON && make -C BUILD x500_replay x500_sqp_replay
    $ACADOS_PY app/x500/sitl/cpp_identity_all.py IDENT --replay BUILD/x500_replay --perturbed
    X500_SQP_REPLAY=BUILD/x500_sqp_replay NMPC27_REQUESTS=IDENT \\
        systemd-run --user --scope -p MemoryMax=4G $ACADOS_PY -m pytest -q app/x500/nmpc27/test_sqp_backend.py
"""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import sqp_reference as S    # noqa: E402

TOL = 1e-6                   # m/s, plan Task 4
ARMS = [("B", False, "W8m"), ("A", False, "W8m"), ("B", True, "W8m"), ("B", False, "W8m-rhalf"), ("B", False, "W8m-r2")]
BIN = os.environ.get("X500_SQP_REPLAY")
REQ = os.environ.get("NMPC27_REQUESTS")
CASES = sorted(Path(REQ).glob("*/cpp/requests.txt")) if REQ else []

pytestmark = pytest.mark.skipif(not (BIN and CASES), reason="set X500_SQP_REPLAY and NMPC27_REQUESTS (see docstring)")


def test_there_are_19_cases():
    assert len(CASES) == 19, [c.parent.parent.name for c in CASES]


def read(path):
    rows = [ln.split() for ln in Path(path).read_text().splitlines() if ln.strip()]
    k = np.array([int(r[0]) for r in rows])
    ok = np.array([int(r[1]) for r in rows])
    u0 = np.array([[float(x) for x in r[3:6]] for r in rows])
    return k, ok, u0


@pytest.mark.parametrize("variant,conv,weights", ARMS, ids=lambda a: str(a))
def test_cpp_backend_matches_python_reference(variant, conv, weights, tmp_path):
    worst, n, rejected = 0.0, 0, 0
    for req in CASES:
        name = req.parent.parent.name
        out_c, out_p = tmp_path / f"{name}_cpp.txt", tmp_path / f"{name}_py.txt"
        args = ["--variant", variant, "--weights", weights] + (["--conv"] if conv else [])
        subprocess.run([BIN, str(req), str(out_c), *args], check=True, capture_output=True)
        ref = S.SqpReference(variant, conv, weights)
        with open(req) as f, open(out_p, "w") as o:
            for line in f:
                k, text = line.split(" ", 1)
                ok, useq, _ = ref.solve(text)
                u0 = useq[0] * S.O.U_SCALE
                o.write(f"{k} {int(ok)} 0 {float(u0[0])!r} {float(u0[1])!r} {float(u0[2])!r}\n")
        kc, okc, uc = read(out_c)
        kp, okp, up = read(out_p)
        assert np.array_equal(kc, kp) and np.array_equal(okc, okp), name
        d = np.abs(uc - up).max()
        worst = max(worst, d)
        n += len(kc)
        rejected += int((okc == 0).sum())
        assert d <= TOL, f"{name}: max |dv_sp| {d:.2e} m/s"
    print(f"\n{variant}{' conv' if conv else ''} {weights}: {n} requests in {len(CASES)} cases, "
          f"max |v_sp(C++) - v_sp(Python)| = {worst:.2e} m/s, not accepted: {rejected}")


def _python_run(ref, lines):
    out = []
    for line in lines:
        k, text = line.split(" ", 1)
        ok, useq, d = ref.solve(text)
        out.append((int(k), int(ok), d["status"], useq[0] * S.O.U_SCALE))
    return out


@pytest.mark.parametrize("variant,conv", [("B", False), ("A", False), ("B", True)])
def test_injected_failure_resets_and_recovers_identically(variant, conv, tmp_path):
    """The failure branch: a request with a NaN state is rejected (no plan), the solver is reset, the next request
    starts cold and is accepted again; C++ and Python agree on every request, the rejected one included."""
    lines = [ln for ln in CASES[0].read_text().splitlines() if ln.strip()][:120]
    k, text = lines[60].split(" ", 1)
    v = text.split()
    v[1] = "nan"                                              # x[0] (the request's first number is the seed)
    lines[60] = f"{k} {' '.join(v)}"
    req = tmp_path / "requests_nan.txt"
    req.write_text("\n".join(lines) + "\n")
    out_c = tmp_path / "cpp.txt"
    subprocess.run([BIN, str(req), str(out_c), "--variant", variant, "--weights", "W8m-rhalf"] + (["--conv"] if conv else []),
                   check=True, capture_output=True)
    kc, okc, uc = read(out_c)
    py = _python_run(S.SqpReference(variant, conv, "W8m-rhalf"), lines)
    okp = np.array([r[1] for r in py])
    up = np.array([r[3] for r in py])
    assert okc[60] == 0 and okp[60] == 0, "the NaN request must be rejected"
    assert okc[59] == 1 and okc[61:].all() and np.array_equal(okc, okp)
    good = okc == 1
    assert np.abs(uc[good] - up[good]).max() <= TOL
    print(f"\n{variant}{' conv' if conv else ''}: NaN request rejected (status {py[60][2]}), "
          f"{int(good[61:].sum())} following requests accepted, C++ = Python")


def test_runtime_weights_equal_build_time_weights():
    """The node sets the weight set at runtime over the generated default; the same set generated into the solver
    gives the same plans (W8m-r2, SQP-B RTI, the first 300 requests of one case)."""
    lines = [ln for ln in CASES[0].read_text().splitlines() if ln.strip()][:300]
    runtime = _python_run(S.SqpReference("B", False, "W8m-r2"), lines)

    class BuildTime(S.SqpReference):
        def __init__(self):
            self.variant, self.mode = "B", "rti"
            self.s = S.O.make_solver("B", "rti", "W8m-r2", build=True)    # weights generated into the solver
            self.sl = S.O.slack_layout("B")
            self.warm = False
            self.failed = False

    built = _python_run(BuildTime(), lines)
    d = max(np.abs(a[3] - b[3]).max() for a, b in zip(runtime, built))
    assert all(a[1] == b[1] for a, b in zip(runtime, built)) and d <= 1e-12, d
    print(f"\nruntime vs build-time W8m-r2: max |dv_sp| {d:.1e} m/s over {len(lines)} requests")
