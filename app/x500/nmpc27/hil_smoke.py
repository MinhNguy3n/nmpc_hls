#!/usr/bin/env python3
"""NMPC 2027 (plan Task 7): the HIL smoke's timing and scheduling report for one run folder (PC side, after the board
returned the run). H1's timing half is analyze_nmpc27.py's own (sqp_columns / result_ready_ms / timing_summary,
unchanged): per tick, result ready = m_ready - m_tick0 + t_diag (wall, the board's CLOCK_MONOTONIC); late > 42 ms;
pass = p99 <= 42 ms and no late tick. Added here, description only:
  the split per tick (ms):  wait   = m_job0 - m_tick0          (tick start -> the solver thread starts the job)
                            prep, fb, total, diag              (the sqp log: acados preparation, feedback = QP)
                            other  = m_ready - m_job0 - total  (request parsing, rollout, storing the plan)
                            so result ready = wait + total + other + diag
  the board replay's solver-only reference (results/board_replay_run1.json: total+diag p99 26.63 ms) next to it,
  the scheduling record (the runner's sched_settings.json / threads_sched.json, the helper's sched_helper.jsonl):
  x500_solver at SCHED_FIFO 80 on CPU 3 before the first tick, no other node thread allowed on CPU 3, the governor
  `performance` before and after, sched_rt_runtime_us / period_us;
  the plan's smoke rule: p99 > 42 ms -> rebuild once with HPIPM SPEED and repeat; still > 42 ms -> H1 refuted on
  timing (skip the block, record the timing distribution).

    python3 app/x500/nmpc27/hil_smoke.py RUN_DIR [--json OUT.json] [--attempt 1|2]
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_nmpc27 as AN  # noqa: E402

REPLAY_REF = HERE / "results/board_replay_run1.json"
SOLVER, CPU_SOLVER, PRIO = "x500_solver", 3, 80


def split_ms(run: Path) -> dict:
    """The per-tick split (ms) over the requests that have both a stages and an sqp row."""
    a = split_arrays(run)
    out = {"n": a["n"], **{k: AN.stats(a[k]) for k in ("wait", "total", "other", "diag", "result_ready", "prep", "fb")}}
    out["first_tick0_mono"] = a["first_tick0_mono"]
    return out


def split_arrays(run: Path) -> dict:
    """split_ms's per-tick arrays (ms), for pooling over runs (the HIL block)."""
    st = np.load(run / "stages.npz")
    st = st[list(st.keys())[0]]
    sq = np.load(run / "sqp.npz")["a"]
    S = AN.SQ
    srow = {int(r[S["k"]]): r for r in sq}
    rows = [(r, srow[int(r[AN.ST_K])]) for r in st if int(r[AN.ST_K]) in srow]
    tick0 = np.array([r[AN.ST_TICK0] for r, _ in rows])
    job0 = np.array([r[AN.ST_JOB0] for r, _ in rows])
    ready = np.array([r[AN.ST_READY] for r, _ in rows])
    total = np.array([q[S["t_total_us"]] for _, q in rows]) * 1e-3
    diag = np.array([q[S["t_diag_us"]] for _, q in rows]) * 1e-3
    wait = 1e3 * (job0 - tick0)
    other = 1e3 * (ready - job0) - total
    rr = 1e3 * (ready - tick0) + diag
    out = {"n": len(rows), "wait": wait, "total": total, "other": other, "diag": diag, "result_ready": rr,
           "prep": np.array([q[S["t_prep_us"]] for _, q in rows]) * 1e-3,
           "fb": np.array([q[S["t_fb_us"]] for _, q in rows]) * 1e-3}
    out["first_tick0_mono"] = float(np.nanmin(tick0)) if len(rows) else None
    return out


def sched_check(run: Path, first_tick0: float | None) -> dict:
    """The scheduling record of a HIL run; missing files are reported, not guessed (a SIL run has none)."""
    res: dict = {}
    f = run / "sched_settings.json"
    if f.exists():
        s = json.loads(f.read_text())
        res["node_cpus_at_start"] = s.get("node_cpus_at_start")
        for when in ("before", "after"):
            cf = s[when]["cpufreq"]
            res[f"governor_{when}"] = sorted({v["governor"] for v in cf.values()})
            res[f"cur_khz_{when}"] = sorted({v["cur_khz"] for v in cf.values()})
            res[f"min_max_khz_{when}"] = sorted({(v["min_khz"], v["max_khz"]) for v in cf.values()})
            res[f"sched_rt_{when}"] = (s[when]["sched_rt_runtime_us"], s[when]["sched_rt_period_us"])
        res["governor_performance"] = res["governor_before"] == res["governor_after"] == ["performance"]
    else:
        res["sched_settings"] = "missing"
    f = run / "threads_sched.json"
    if f.exists():
        t = json.loads(f.read_text())
        rows = t["rows"]
        last = {}
        for r in rows:
            last[r["tid"]] = r
        solver = [r for r in last.values() if r["comm"] == SOLVER]
        others = [r for r in last.values() if r["comm"] != SOLVER]
        res["solver_final"] = [{k: r[k] for k in ("tid", "policy", "rt_priority", "cpus_allowed")} for r in solver]
        res["solver_fifo_cpu3"] = bool(solver) and all(r["policy"] == "SCHED_FIFO" and r["rt_priority"] == PRIO
                                                        and r["cpus_allowed"] == str(CPU_SOLVER) for r in solver)
        on3 = [r for r in others if str(CPU_SOLVER) in AN_cpus(r["cpus_allowed"])]
        res["other_threads"] = len(others)
        res["other_threads_allowed_on_cpu3"] = [f"{r['comm']} ({r['tid']}): {r['cpus_allowed']}" for r in on3]
        res["other_threads_not_fifo"] = all(r["policy"] == "SCHED_OTHER" for r in others)
    else:
        res["threads_sched"] = "missing"
    f = run / "sched_helper.jsonl"
    if f.exists():
        ev = [json.loads(ln) for ln in f.read_text().splitlines() if ln.strip()]
        ts = [e for e in ev if e.get("ev") == "thread_set"]
        res["helper_thread_set"] = [{k: e.get(k) for k in ("tid", "policy", "priority", "cpus", "ok", "errors")}
                                    for e in ts]
        if ts and first_tick0 is not None:
            res["fifo_set_before_first_tick_s"] = float(first_tick0 - max(e["t_mono"] for e in ts))
        res["fifo_before_first_tick"] = bool(ts) and all(e["ok"] for e in ts) and \
            first_tick0 is not None and max(e["t_mono"] for e in ts) < first_tick0
    else:
        res["sched_helper"] = "missing"
    keys = ("governor_performance", "solver_fifo_cpu3", "fifo_before_first_tick")
    res["settings_as_planned"] = all(res.get(k) is True for k in keys) and \
        not res.get("other_threads_allowed_on_cpu3") and res.get("other_threads_not_fifo") is True
    return res


def AN_cpus(spec: str) -> set:
    out = set()
    for part in str(spec).split(","):
        if not part:
            continue
        lo, _, hi = part.partition("-")
        out.update(str(c) for c in range(int(lo), int(hi or lo) + 1))
    return out


def smoke_rule(t: dict, attempt: int) -> str:
    if t.get("n", 0) == 0:
        return "no timing (run incomplete): diagnose before anything else"
    if t["p99"] <= AN.LATE_MS:
        return ("p99 <= 42 ms: go on to the HIL block" + ("" if t["late_42"] == 0 else
                f" (but {t['late_42']} late ticks: H1 needs 0 late ticks in the block)"))
    return ("p99 > 42 ms: rebuild once with HPIPM SPEED and repeat the smoke" if attempt == 1 else
            "p99 > 42 ms after the SPEED rebuild: H1 refuted on timing; skip the block, record the timing distribution")


def report(run: Path, attempt: int) -> dict:
    if not (run / "sqp.npz").exists():
        raise SystemExit(f"{run}: no sqp.npz (not an SQP run, or cpp_arena.py did not run)")
    if np.load(run / "sqp.npz")["a"].ndim != 2 or np.load(run / "ticks.npz")[list(np.load(run / "ticks.npz").keys())[0]].ndim != 2:
        return {"run": str(run), "attempt": attempt, "h1_timing": {"n": 0}, "requests": 0,
                "scheduling": sched_check(run, None), "smoke_rule": smoke_rule({"n": 0}, attempt)}
    q = AN.sqp_columns(run)
    sp = split_ms(run)
    ref = json.loads(REPLAY_REF.read_text()) if REPLAY_REF.exists() else None
    ref_t = (ref or {}).get("timing_all", {}).get("t_total_plus_diag_ms")
    return {
        "run": str(run), "attempt": attempt,
        "h1_timing": q["result_ready_ms"], "node_late_total": q["node_late_total"],
        "requests": q["requests"], "accepted": q["accepted"], "nlp_status_other": q["nlp_status_other"],
        "qp_status_nonzero": q["qp_status_nonzero"],
        "split_ms": sp, "board_replay_total_plus_diag_ms_reference": ref_t,
        "scheduling": sched_check(run, sp.get("first_tick0_mono")),
        "smoke_rule": smoke_rule(q["result_ready_ms"], attempt),
    } | ({} if (sc := sched_check(run, sp.get("first_tick0_mono")))["settings_as_planned"] else
         {"smoke_rule": smoke_rule(q["result_ready_ms"], attempt) + "; SCHEDULING NOT AS PLANNED (see scheduling): "
          "fix and repeat the smoke before the block"})


def fmt(r: dict) -> str:
    L = [f"run {r['run']} (attempt {r['attempt']})"]
    t = r["h1_timing"]
    if t.get("n"):
        L.append(f"H1 result ready (ms): n {t['n']}  median {t['median']:.2f}  p99 {t['p99']:.2f}  max {t['max']:.2f}"
                 f"  late>42 {t['late_42']}  (>46 context {t['late_46_context']})  pass {t['pass']}")
    if not t.get("n"):
        L.append("no solves in this run")
        L.append("scheduling: " + json.dumps(r["scheduling"]))
        L.append("SMOKE RULE: " + r["smoke_rule"])
        return "\n".join(L)
    L.append(f"requests {r['requests']}, accepted {r['accepted']}, NLP status other {r['nlp_status_other']}, "
             f"QP status != 0 {r['qp_status_nonzero']}, node late (skipped/late ticks) {r['node_late_total']}")
    L.append("split (ms)       median     p99     max")
    for k in ("wait", "prep", "fb", "total", "other", "diag", "result_ready"):
        s = r["split_ms"].get(k)
        if s:
            L.append(f"  {k:<13} {s['median']:8.3f} {s['p99']:7.3f} {s['max']:7.3f}")
    ref = r["board_replay_total_plus_diag_ms_reference"]
    if ref:
        L.append(f"board replay (solver only) total+diag: median {ref['median']:.2f}  p99 {ref['p99']:.2f}  "
                 f"max {ref['max']:.2f}")
    L.append("scheduling: " + json.dumps(r["scheduling"]))
    L.append("SMOKE RULE: " + r["smoke_rule"])
    return "\n".join(L)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    ap.add_argument("--json")
    ap.add_argument("--attempt", type=int, default=1, choices=(1, 2), help="2 = after the HPIPM SPEED rebuild")
    a = ap.parse_args(argv)
    r = report(Path(a.run).expanduser(), a.attempt)
    print(fmt(r))
    if a.json:
        Path(a.json).write_text(json.dumps(r, indent=1, default=str))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
