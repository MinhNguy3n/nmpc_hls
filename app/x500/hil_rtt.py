"""H2 bench (handoff 2026-12-04): round-trip time and server compute time of the HIL link, no Gazebo. Replays
recorded solver inputs (a PX4CL run's solves.npz: x_pred, xref, u_curr, warm) through RemoteSolver to a running
px4cl_server.py, paced at the control rate (Ts = 50 ms) or back to back, and reports median / p99 / max of the
round-trip time (PC wall clock), of the server's compute time and of the PL run time (overlay backend), separately,
plus missed deadlines: replies later than --deadline (50 ms = Ts) and timeouts (no reply within --timeout).
Label: bench (link only with --backend echo on the server; no closed loop).

    /usr/bin/python3 app/x500/hil_rtt.py --host 10.42.0.29 --n 10000 [--records RUN_DIR] [--rate 20]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_s5b as A5  # noqa: E402
import hil_link as HL  # noqa: E402

LOGS = Path.home() / "nmpc_sim/logs/x500_sitl"


def records(run: Path) -> list:
    S = A5.unpack_solves(np.load(run / "solves.npz")["a"], 3)
    return [(S["x_pred"][j], S["xref"][j].reshape(HL.NH, HL.NX), S["u_curr"][j], S["warm"][j].reshape(HL.NH, HL.NU))
            for j in range(len(S["k"]))]


def stats(x) -> dict:
    x = np.asarray([v for v in x if np.isfinite(v)], float)
    if not x.size:
        return {"n": 0}
    return {"n": int(x.size), "median_ms": 1e3 * float(np.median(x)), "p99_ms": 1e3 * float(np.percentile(x, 99)),
            "max_ms": 1e3 * float(x.max()), "mean_ms": 1e3 * float(x.mean())}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", required=True)
    ap.add_argument("--port", type=int, default=5760)
    ap.add_argument("--n", type=int, default=10000)
    ap.add_argument("--rate", type=float, default=20.0, help="solves per second (0 = back to back)")
    ap.add_argument("--deadline", type=float, default=0.05, help="s; a reply later than this is a missed deadline")
    ap.add_argument("--timeout", type=float, default=1.0,
                    help="s; the client gives up on a reply after this (default 1 s, so the RTT tail past the "
                         "deadline is measured, not cut off)")
    ap.add_argument("--records", default=None, help="a px4cl run folder (default: the latest H0 SIL W3 R1 seed-1 run)")
    ap.add_argument("--expect-model", default=None,
                    help="refuse unless the server reports this model= (e.g. px4cl_x500_est_h0_W8_axis)")
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    run = Path(a.records) if a.records else sorted(LOGS.glob("h0_sil_w3_R1_seed1_*"))[-1]
    recs = records(run)
    rs = HL.RemoteSolver(a.host, a.port, seed=1, timeout_s=a.timeout)
    if a.expect_model and rs.model != a.expect_model:
        rs.close()
        raise SystemExit(f"the server reports model={rs.model}, not {a.expect_model}: nothing sent")
    print(f"server backend {rs.backend}, model {rs.model}, config {rs.config}; {len(recs)} records from {run.name}; {a.n} solves at "
          f"{a.rate:g}/s", flush=True)
    t_next = time.monotonic()
    for i in range(a.n):
        x, xref, uc, warm = recs[i % len(recs)]
        try:
            rs.solve(x, xref, uc, warm)
        except HL.SolveTimeout:
            pass
        if a.rate > 0:
            t_next += 1.0 / a.rate
            time.sleep(max(0.0, t_next - time.monotonic()))
        if (i + 1) % 2000 == 0:
            print(f"  {i + 1} solves, {rs.timeouts} timeouts", flush=True)
    rs.close()
    rtt, comp, hw = zip(*rs.timing) if rs.timing else ((), (), ())
    res = {"label": f"bench, HIL link, server backend {rs.backend}", "host": a.host, "model": rs.model, "records": run.name, "n": a.n,
           "rate_hz": a.rate, "deadline_ms": 1e3 * a.deadline, "timeout_ms": 1e3 * a.timeout, "timeouts": rs.timeouts,
           "rtt": stats(rtt), "server_compute": stats(comp), "pl_run": stats(hw),
           "missed_deadlines": int(np.sum(np.asarray(rtt) > a.deadline)) + rs.timeouts,
           "rtt_minus_compute": stats(np.asarray(rtt) - np.asarray(comp)) if rtt else {"n": 0}}
    out = Path(a.out or (LOGS / f"hil_rtt_{rs.backend}_{time.strftime('%Y%m%d_%H%M%S')}.json"))
    out.write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
