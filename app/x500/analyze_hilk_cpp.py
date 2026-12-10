#!/usr/bin/env python3
"""HIL-K with the C++ node (go-cpp-board section 4; label: HIL in Gazebo SITL, node and solver on the KV260; no flight
claim). Builds on analyze_hilk.evaluate (the stage table, the split, late counts at RTF 1, stalls, RSS, per-topic loss,
the smallest tilt margin; primary: the block against SIL C3N-F2) and adds:
  vs_python_hilk   descriptive: the paired 3-D RMSE difference against the Python HIL-K block (stage hilk2), labelled
                   "same charge, Python node"
  late_ticks       every late tick (ready > the 42 ms solve charge) with its stages: the tick's own work (request sent
                   after the tick start), the job start, the legs out / server text / back, the server's compute, the
                   post-processing, and which leg exceeds its run's median by the most (the attribution)
  threads          per run, each thread's CPU share of one core during the active phase (raw/threads.csv; the executor
                   = the process's main thread, the lowest tid), instead of the Python node's GIL tables
  node             every run's arena.json "node" (must be x500_cpp_node) and the writer's figures
Writes ~/nmpc_sim/logs/x500_sitl/<stage>_eval.json.

    python3 analyze_hilk_cpp.py [--stage hilkC] [--sil c3nf2] [--py hilk2] [--charge-solve 0.042]
"""
from __future__ import annotations

import argparse
import collections
import csv
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "sitl"))
import analyze_hilk as H  # noqa: E402

LOGS = Path.home() / "nmpc_sim/logs/x500_sitl"


def thread_shares(run: Path) -> dict:
    a = json.loads((run / "arena.json").read_text())
    ev = {e["event"]: e["wall"] for e in a["events"]}
    t0, t1 = ev.get("phase active"), ev.get("phase hold_end")
    f = run / "raw" / "threads.csv"
    if t0 is None or t1 is None or not f.exists():
        return {}
    rows = collections.defaultdict(list)
    for r in csv.DictReader(open(f)):
        rows[(int(r["tid"]), r["name"])].append((float(r["t_mono"]), int(r["utime_ticks"]) + int(r["stime_ticks"]),
                                                 int(r["clk_tck"])))
    if not rows:
        return {}
    main_tid = min(t for t, _ in rows)
    out = {}
    for (tid, name), v in rows.items():
        w = [x for x in v if t0 <= x[0] <= t1]
        if len(w) < 2 or w[-1][0] <= w[0][0]:
            continue
        share = (w[-1][1] - w[0][1]) / w[0][2] / (w[-1][0] - w[0][0])
        label = "executor (main thread)" if tid == main_tid else name
        if share > 0.0005 or label in ("x500_solver", "x500_writer"):
            out[label if label not in out else f"{label}#{tid}"] = round(100 * share, 2)
    out["total"] = round(sum(v for k, v in out.items()), 2)
    return out


def late_ticks(run: Path, charge_s: float) -> list:
    st = np.load(run / "stages.npz")["a"]
    k, m0, n2b, m1, j0, snt, rep, rdy, rtt, comp = (st[:, i] for i in range(10))
    srv_r, srv_s = st[:, 12], st[:, 13]
    ready = rdy - m0
    legs = {"tick_until_sent": snt - m0, "out": srv_r - snt, "server_text": (srv_s - srv_r) - comp,
            "server_compute": comp, "back": rep - srv_s, "post_processing": rdy - rep, "job_start": j0 - m0}
    med = {n: float(np.nanmedian(v)) for n, v in legs.items()}
    out = []
    for i in np.where(ready > charge_s)[0]:
        d = {n: 1e3 * float(v[i]) for n, v in legs.items()}
        excess = {n: d[n] - 1e3 * med[n] for n in d if n != "job_start"}
        out.append({"k": int(k[i]), "ready_ms": 1e3 * float(ready[i]), "stages_ms": d,
                    "excess_over_median_ms": excess, "attributed_to": max(excess, key=excess.get)})
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--stage", default="hilkC")
    ap.add_argument("--sil", default="c3nf2")
    ap.add_argument("--py", default="hilk2")
    ap.add_argument("--charge-solve", type=float, default=0.042)
    a = ap.parse_args(argv)
    H.CHARGE_SOLVE_S = a.charge_solve
    ev = H.evaluate(a.stage, a.sil)
    H.PC.use_point(H.AH0.POINT)
    H.A5.validated_params = H.AH0.h0_params
    runs, py = {}, {}
    for r in H.REF.NAMES:
        for s in H.SEEDS:
            p = H.A5.A3.latest(f"{a.stage}_c3n_{r}_seed{s}_*")
            q = H.A5.A3.latest(f"{a.py}_c3n_{r}_seed{s}_*")
            if p:
                runs[(r, s)] = p
            if q:
                py[(r, s)] = q
    R = {("c", *k): H.AC.safe_analyze(v) for k, v in runs.items()}
    R.update({("p", *k): H.AC.safe_analyze(v) for k, v in py.items()})
    d = {r: [R[("c", r, s)]["rmse_3d_m"] - R[("p", r, s)]["rmse_3d_m"] for s in H.SEEDS
             if ("c", r, s) in R and ("p", r, s) in R] for r in H.REF.NAMES}
    ev["vs_python_hilk"] = {"label": "same charge, Python node (descriptive)", "median_diff_m":
                            {r: float(np.median(x)) if x else None for r, x in d.items()}, "diffs_m": d,
                            "positive_pairs": {r: int(np.sum(np.array(x) > 0)) for r, x in d.items()},
                            "rmse_median_m": {f"{arm}_{r}": float(np.median([R[(arm, r, s)]["rmse_3d_m"] for s in H.SEEDS
                                                                             if (arm, r, s) in R]))
                                              for arm in ("c", "p") for r in H.REF.NAMES}}
    ev["late_ticks"] = {f"{r}_seed{s}": late_ticks(p, a.charge_solve) for (r, s), p in runs.items()}
    ev["late_ticks"] = {k: v for k, v in ev["late_ticks"].items() if v}
    ev["threads"] = {f"{r}_seed{s}": thread_shares(p) for (r, s), p in runs.items()}
    nodes = {f"{r}_seed{s}": json.loads((p / "arena.json").read_text()) for (r, s), p in runs.items()}
    ev["node"] = {"all_cpp": all(v.get("node") == "x500_cpp_node" for v in nodes.values()),
                  "dropped_log_rows": sum(sum(x["dropped_rows"] for x in (v.get("logs") or {}).values())
                                          for v in nodes.values()),
                  "writer_max_flush_ms": max((v.get("writer") or {}).get("max_flush_ms", 0) for v in nodes.values())}
    (LOGS / f"{a.stage}_eval.json").write_text(json.dumps(ev, indent=1, default=float))
    print(json.dumps({k: ev[k] for k in ("runs_present", "per_run_failing", "outcome_HILK_vs_SIL_C3NF", "late_rtf1",
                                         "min_tilt_margin_deg", "vs_python_hilk", "node") if k in ev},
                     default=float)[:6000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
