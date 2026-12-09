#!/usr/bin/env python3
"""The vehicle-rate bench's evaluation (2026-12-07, go-callbacks-vehicle-bench section 3; label: bench, board,
replayed inputs at vehicle rates, no plant; a timing test, no tracking claim).

Per run (a c3n_<ref>_seed<s> folder of an unpacked bench_board.sh archive):
  gates          complete, >= 800 active ticks, ready p99 <= 37 ms, late (ready > 37 ms) <= 8, < 3 consecutive,
                 d_node p99 <= 12 ms
  stages         the wall-time stage table (node_replay.stage_table), the split (out / server text / back) and the
                 callbacks in the solve window (analyze_hilk.rtt_split), the callback cost by kind (wall and CPU)
  rates          what the publisher sent and the node received (odometry, local position, mocap), what the node
                 published (the sink), the stream's own rate
  stalls, RSS, board CPU (bench_pub's sampler)
  python3 analyze_bench.py DIR [DIR2]     (DIR = <mode>_<time>; with DIR2 also the per-callback table DIR vs DIR2)
Writes DIR/bench_eval.json.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "sitl"))
import analyze_hilk as AK  # noqa: E402
import node_replay as NR  # noqa: E402

CHARGE_MS, LATE_MAX, D_NODE_MS = 37.0, 8, 12.0     # (CHARGE_MS: set by --charge-ms; 42 since go-charge46-hilk)


def rate(t) -> float | None:
    t = np.asarray(t, float)
    t = t[np.isfinite(t)]
    return float((len(t) - 1) / (t[-1] - t[0])) if len(t) > 1 else None


CHARGE_MS_OVERRIDE = None


def run_eval(d: Path) -> dict:
    a = json.loads((d / "arena.json").read_text())
    C = CHARGE_MS_OVERRIDE if CHARGE_MS_OVERRIDE is not None else 1e3 * float(a.get("charge_fixed") or CHARGE_MS / 1e3)
    st = np.load(d / "stages.npz")["a"]
    st = st[np.argsort(st[:, 0])]
    rdy = 1e3 * (st[:, 7] - st[:, 1])
    dn = 1e3 * ((st[:, 5] - st[:, 1]) + (st[:, 7] - st[:, 6]))
    late = rdy > C
    best = run = 0
    for x in late:
        run = run + 1 if x else 0
        best = max(best, run)
    g = {"outcome": a["result"]["outcome"], "ticks": int(len(st)), "ready_p99_ms": float(np.percentile(rdy, 99)),
         "late": int(late.sum()), "late_frac": float(late.mean()), "longest_consecutive_late": int(best),
         "d_node_p99_ms": float(np.percentile(dn, 99)), "d_node_max_ms": float(dn.max())}
    g["charge_solve_ms"] = C
    g["pass"] = bool(g["outcome"] == "complete" and g["ticks"] >= 800 and g["ready_p99_ms"] <= C
                     and g["late"] <= LATE_MAX and best < 3 and g["d_node_p99_ms"] <= D_NODE_MS)
    ev = {e["event"]: e["wall"] for e in a["events"]}
    out = {"run": d.name, "label": "bench (board, replayed inputs at vehicle rates, no plant); timing only",
           "lean_callbacks": (a.get("diag_config") or {}).get("lean_callbacks"), "gates": g, "stages_wall": NR.stage_table(st),
           "rtt_split": AK.rtt_split(d), "rss": a.get("rss"), "diag_config": a.get("diag_config"),
           "stalls": {k: v for k, v in (a.get("stalls") or {}).items() if k != "label"},
           "hil": {k: a["hil"][k] for k in ("missed_ticks", "timeouts", "rtt", "server_compute", "pl_run")
                   if k in (a.get("hil") or {})}}
    rec = {}
    for k, col in (("odom", 1), ("mocap", 1), ("lpos", 0), ("stream", 1)):
        f = d / f"{k}.npz"
        if f.exists():
            x = np.load(f)["a"]
            if len(x):
                tt = x[:, col]
                if "phase active" in ev and k in ("odom", "mocap", "stream"):     # monotonic columns: the active phase
                    tt = tt[(tt >= ev["phase active"]) & (tt < ev.get("phase hold_end", np.inf))]
                rec[k] = {"n": int(len(x)), "rate_hz_active" if k != "lpos" else "rate_hz": rate(tt)}
    out["node_received"] = rec
    bp = d / "bench_pub.json"
    if bp.exists():
        b = json.loads(bp.read_text())
        out["publisher"] = {"sent": b.get("sent"), "sink": b.get("sink"), "board_load": b.get("board_load")}
        od = (b.get("sent") or {}).get("odom") or {}
        out["inputs_on_time"] = bool(od) and od.get("rate_hz", 0) >= 98.0 and (od.get("late_ms_p99") or 1e9) <= 5.0
    else:
        out["inputs_on_time"] = False
    if not out["inputs_on_time"]:                             # (the node's timing is not judged on late inputs)
        g["pass"] = False
        g["invalid"] = "the inputs did not run on time (odometry rate < 98 Hz or publisher late p99 > 5 ms)"
    return out


def callback_table(evals: dict) -> list[str]:
    names = list(evals)
    kinds = sorted({k for e in evals.values() for r in e["runs"] for k in
                    ((r["rtt_split"] or {}).get("callback_cost_active") or {})})
    lines = [f"{'callback':44s} " + " | ".join(f"{n[:22]:>22s} cpu mean/p99 ms, share" for n in names)]
    for k in kinds:
        cells = []
        for n in names:
            v = [(r["rtt_split"] or {}).get("callback_cost_active", {}).get(k) for r in evals[n]["runs"]]
            v = [x for x in v if x]
            if not v:
                cells.append(" " * 40)
                continue
            m = "cpu_mean_ms" if "cpu_mean_ms" in v[0] else "wall_mean_ms"
            p = "cpu_p99_ms" if "cpu_p99_ms" in v[0] else "wall_p99_ms"
            sh = "cpu_share" if "cpu_share" in v[0] else "wall_share"
            cells.append(f"{np.mean([x[m] for x in v]):9.3f} / {np.mean([x[p] for x in v]):7.3f}, "
                         f"{100 * np.mean([x[sh] for x in v]):5.2f} %")
        lines.append(f"{k[:44]:44s} " + " | ".join(cells))
    return lines


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dirs", nargs="+")
    ap.add_argument("--charge-ms", type=float, default=None,
                    help="the solve charge (ms) for the late threshold and the ready gate (default: the run's own "
                         "charge_fixed from arena.json)")
    a = ap.parse_args(argv)
    global CHARGE_MS_OVERRIDE
    CHARGE_MS_OVERRIDE = a.charge_ms
    evals = {}
    for dd in a.dirs:
        d = Path(dd)
        runs = [run_eval(r) for r in sorted(d.glob("c3n_*")) if (r / "arena.json").exists()]
        e = {"dir": d.name, "runs": runs, "all_pass": bool(runs and all(r["gates"]["pass"] for r in runs))}
        (d / "bench_eval.json").write_text(json.dumps(e, indent=1, default=float))
        evals[d.name] = e
        for r in runs:
            gg, s = r["gates"], r["rtt_split"] or {}
            sp = {k: round((s.get("all") or {}).get(k, {}).get("p99_ms", float("nan")), 2) for k in ("out", "server_text", "back")}
            print(f"{d.name}/{r['run']}: {gg['outcome']}, ticks {gg['ticks']}, ready p99 {gg['ready_p99_ms']:.2f} ms, late "
                  f"{gg['late']} (consec {gg['longest_consecutive_late']}), d_node p99 {gg['d_node_p99_ms']:.2f} ms -> "
                  f"{'PASS' if gg['pass'] else 'FAIL'}; split p99 {sp}; received {r['node_received']}")
        print(f"{d.name}: {'ALL PASS' if e['all_pass'] else 'NOT ALL PASS'}")
    if len(evals) > 1:
        print("\n".join(callback_table(evals)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
