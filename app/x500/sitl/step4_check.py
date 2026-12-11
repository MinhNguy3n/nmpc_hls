#!/usr/bin/env python3
"""Verdicts on one x500_node --dry run folder (after cpp_arena.py), for the step-4 scripts on the board
(go-step4-lab 2.2, 2.3; go-session0-fixes 2.3; go-session0-logging 3.3, fixed before any new data). Runs on the board
(numpy only) and on the PC. A required input that is missing or unreadable is a FAIL, never a pass.

    python3 step4_check.py RUN --mode smoke|run|rehearsal --node-exit RC [--expect-sysid 2] [--charge-ms 42]
                           [--json OUT]

Every mode (the same rules in the lab as in the rehearsal):
  the run: node exit 0; completed as a dry run; vehicle_commands 0 (raw/counts.csv, final totals); dds_decode_errors 0;
    the vehicle's ID from vehicle_status = --expect-sysid; no "solver thread" error.
  the ticks, from the node's in-memory counters (node_summary.json hil_counts, nmpc): missed ticks <= 1 %; cross-checked
    against records that do not depend on the chunk logs: the final row of counts.csv (the tick-timer count = ticks + the
    firings the node returned from outside the dry phase, nmpc.ticks_outside_phase: at most 1 before, 1 after)
    and the server's CSV (server_solves.csv; this run = its last connection, where the server's per-connection sequence
    n restarts at 1; its rows = the requests the node sent (ticks - skipped), less at most 1 + the missed ticks).
    The stages log against the counters: every tick without a stages row is one the counters report missed.
  the timers (cbspans): the stream timer's largest gap <= 60 ms, the tick timer's <= 100 ms; the stream rate from the
    stream timer's starts, 50 Hz +- 1 %, and the final setpoint count within 2 of those starts; offboard modes =
    setpoints = stream rows + stream dropped rows.
  the timing gates over all ticks, a tick the counters report unsolved (no stages row) counted as late: ready p99 <=
    charge, late <= 1 %, fewer than 3 consecutive late, d_node p99 <= 12 ms; the largest callback wall time <= 20 ms.
  completeness, each a FAIL: log rows dropped = 0 (every log, cbspans included); writer errors = 0; dropped events = 0;
    dropped console lines = 0; every raw/<log>.f64 whole (its size a multiple of a row, its rows = the rows the node
    counted); the stages log sane (unique, increasing tick numbers within the ticks; no NaN in its timing columns;
    tick start times in order).
smoke and run (with the 6C): received > 0 on odometry, local position, vehicle_status, timesync_status and failsafe;
  PX4 never armed and never in Offboard. The fixed-hover ticks (no valid position indoors without mocap) are reported
  (INFO), never gated: the solve's cost does not depend on its input (cpp_node_plan.md 4.7).
rehearsal (bench_pub.py stands in for PX4): every PX4-side subscription receives (also land detected); fixed-hover
  ticks 0 while the bench odometry is valid. (The replayed status is a recorded flight's: no armed/Offboard check.)
Reported, not gated (INFO): the writer's step times; the chunks' high-water marks and margins; the console queue's
  peak; the node's memory and swap; page faults per thread (raw/threads.csv); open files at mid-run (fd_midrun.txt);
  the I/O maxima (io.csv); the server's largest gap between consecutive solves.
Prints one line per check (PASS / FAIL / INFO) and a last line "STEP4 CHECK PASS" or "STEP4 CHECK FAIL: ...";
exit 0 / 1.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import re

import numpy as np

PX4_SUBS_SMOKE = {"odometry": "vehicle_odometry", "local position": "vehicle_local_position",
                  "vehicle_status": "vehicle_status", "timesync_status": "timesync_status",
                  "failsafe_flags": "failsafe_flags"}
PX4_SUBS_ALL = {**PX4_SUBS_SMOKE, "land detected": "vehicle_land_detected"}
NOT_STEP4 = ("mocap_pose", "odometry_gt")          # subscriptions that step 4 does not feed (listed, not checked)
NAV_OFFBOARD, ARMED = 14, 2
TICK_KIND, STREAM_KIND = "timer 50 ms (tick)", "timer 20 ms (stream)"
GAP_STREAM_MS, GAP_TICK_MS, CALLBACK_MS, DNODE_MS = 60.0, 100.0, 20.0, 12.0


def load(run: Path, name: str) -> np.ndarray:
    p = run / f"{name}.npz"
    a = np.load(p)["a"] if p.exists() else np.zeros((0, 1))
    return a if a.ndim == 2 else np.zeros((0, 1))


def counts(run: Path) -> dict:
    f = run / "raw" / "counts.csv"
    rows = list(csv.reader(open(f)))
    if len(rows) < 2:
        raise ValueError("counts.csv has no data row")
    return {h: float(v) for h, v in zip(rows[0], rows[-1])}


def sub_count(c: dict, key: str) -> float | None:
    hits = [v for h, v in c.items() if h.startswith("sub ") and re.search(rf"/{key}(_v\d+)?$", h)]
    return hits[0] if hits else None


def server_segment(run: Path) -> list:
    """This run's rows of the server's CSV (wall, n, t_compute_us, t_hw_us): its last connection, from the last row
    whose per-connection sequence n is 1."""
    rows = [r for r in csv.reader(open(run / "server_solves.csv")) if r]
    ns = [int(float(r[1])) for r in rows]
    starts = [i for i, n in enumerate(ns) if n == 1]
    if not starts:
        raise ValueError("no connection start (n = 1) in server_solves.csv")
    seg = rows[starts[-1]:]
    if [int(float(r[1])) for r in seg] != list(range(1, len(seg) + 1)):
        raise ValueError("the server's sequence numbers are not 1..N in the last connection")
    return seg


def io_maxima(run: Path) -> dict:
    f = run / "io.csv"
    if not f.exists():
        return {}
    rows = list(csv.DictReader(open(f)))
    out = {}
    for k in ("psi_some_avg10", "psi_full_avg10", "nr_dirty", "nr_writeback", "dirty_plus_writeback"):
        v = [float(r[k]) for r in rows if r.get(k) not in (None, "", "nan")]
        out[k] = max(v) if v else None
    out["samples"] = len(rows)
    return out


def thread_faults(run: Path) -> dict:
    f = run / "raw" / "threads.csv"
    if not f.exists():
        return {}
    first, last = {}, {}
    for r in csv.DictReader(open(f)):
        if "minflt" not in r:
            return {}
        key = (r["tid"], r["name"])
        first.setdefault(key, r)
        last[key] = r
    return {f"{n}#{t}": {"minflt": int(last[(t, n)]["minflt"]) - int(first[(t, n)]["minflt"]),
                         "majflt": int(last[(t, n)]["majflt"]) - int(first[(t, n)]["majflt"])} for (t, n) in last}


def check(run: Path, mode: str, node_exit: int, expect_sysid: int, charge_ms: float) -> list:
    out = []

    def add(ok, name, detail):
        out.append(((("PASS" if ok else "FAIL") if ok is not None else "INFO"), name, detail))

    def guarded(name, fn):                       # a check whose input is broken is a FAIL, never a crash or a pass
        try:
            fn()
        except Exception as e:                   # noqa: BLE001
            add(False, name, f"input missing or unreadable: {type(e).__name__}: {e}")

    add(node_exit == 0, "node exit", f"{node_exit} (must be 0)")
    try:
        info = json.loads((run / "arena.json").read_text())
        summ = json.loads((run / "node_summary.json").read_text())
    except (OSError, ValueError) as e:
        add(False, "arena.json and node_summary.json", f"missing or unreadable ({e})")
        return out
    res = info.get("result") or {}
    add(res.get("outcome") == "complete" and str(res.get("reason", "")).startswith("dry run"), "completed as a dry run",
        f"{res}")
    try:
        c = counts(run)
    except Exception as e:                       # noqa: BLE001
        add(False, "counts.csv", f"missing or unreadable: {e}")
        c = {}
    vc = c.get("out vehicle_command")
    add(vc == 0, "vehicle_commands published", f"{vc} (must be 0)")
    dde = (info.get("dds_decode_errors") or {}).get("n")
    add(dde == 0, "dds_decode_errors", f"{dde} (must be 0)")
    ids = [m.groups() for e in info.get("events", [])
           for m in [re.match(r"vehicle_status: system (\d+) component (\d+)", e.get("event", ""))] if m]
    add(bool(ids) and all(int(s) == expect_sysid for s, _ in ids), "the vehicle's ID from vehicle_status",
        f"{['system %s component %s' % x for x in ids] or 'none logged'} (expected system {expect_sysid})")
    logf = run / "arena.log"
    log = logf.read_text(errors="replace") if logf.exists() else ""
    dead = [e.get("event", "") for e in info.get("events", []) if e.get("event", "").startswith("solver thread")]
    dead += [ln for ln in log.splitlines() if "solver thread:" in ln]
    add(not dead, "solver thread", (dead[0][:140] + " (the solve chain stopped)") if dead else "no error")

    # ---- the ticks: the node's counters, cross-checked
    nm, hc = summ.get("nmpc") or {}, summ.get("hil_counts") or {}
    n_t, miss, skipped = nm.get("ticks"), hc.get("missed_ticks"), nm.get("overruns_skipped")
    ok_counters = isinstance(n_t, int) and n_t > 0 and isinstance(miss, int) and isinstance(skipped, int)
    add(ok_counters and miss <= 0.01 * n_t, "missed ticks (the node's counters)",
        f"{miss} of {n_t} ({100 * miss / n_t:.2f} %, <= 1 %); timeouts {hc.get('timeouts')}, "
        f"max consecutive {hc.get('max_consecutive_missed')}" if ok_counters else f"counters missing: {nm} {hc}")
    if not ok_counters:
        return out
    tt = c.get("timer 50 ms (tick)")
    # go session0-tickcount 3: the tick-timer firings the node returns from without a tick (before the first stream
    # call starts the dry phase, after "done") are its own counts, nmpc.ticks_outside_phase; at most 1 before and 1
    # after; "in_phase" (flight mode only: supervisor failed or no valid state) must be 0 in a dry run. A summary
    # without the field (a node from before this go) is a FAIL.
    op = nm.get("ticks_outside_phase")
    okf = (isinstance(op, dict) and all(isinstance(op.get(k), int) and op.get(k) >= 0 for k in ("before", "after"))
           and isinstance(op.get("in_phase", 0), int))
    if okf:
        b, a, ip = op["before"], op["after"], op.get("in_phase", 0)
        add(tt == n_t + b + a + ip and b <= 1 and a <= 1 and ip == 0,
            "cross-check: the tick-timer count (counts.csv) = ticks + firings outside the dry phase",
            f"{tt} vs {n_t} + {b} before + {a} after" + (f" + {ip} in phase (must be 0)" if ip else "")
            + "; at most 1 before and 1 after")
    else:
        add(False, "cross-check: the tick-timer count (counts.csv) = ticks + firings outside the dry phase",
            f"nmpc.ticks_outside_phase missing or malformed in node_summary.json: {op!r} (tick-timer count {tt}, "
            f"ticks {n_t})")

    def server():
        seg = server_segment(run)
        req = n_t - skipped
        ok = req - 1 - miss <= len(seg) <= req
        w = np.array([float(r[0]) for r in seg])
        gap = 1e3 * float(np.max(np.diff(w))) if len(w) > 1 else float("nan")
        add(ok, "cross-check: the server's rows (its last connection) = the requests sent",
            f"{len(seg)} rows; requests {req} (ticks {n_t} - skipped {skipped}); allowed {req - 1 - miss}..{req}")
        add(None, "the server's largest gap between consecutive solves", f"{gap:.1f} ms")
    guarded("cross-check: the server's rows (its last connection) = the requests sent", server)

    # ---- completeness and integrity
    logs = summ.get("logs") or {}
    w = summ.get("writer") or {}
    drops = {k: v.get("dropped_rows") for k, v in logs.items() if v.get("dropped_rows")}
    if w.get("cbspans_dropped"):
        drops["cbspans"] = w.get("cbspans_dropped")
    add(bool(logs) and not drops and "cbspans_dropped" in w, "log rows dropped = 0", f"{drops or 0}")
    add(w.get("write_errors") == 0, "writer errors",
        f"{w.get('write_errors')} {w.get('files_with_errors') or ''}".strip())
    add(summ.get("events_dropped") == 0, "dropped events", f"{summ.get('events_dropped')}")
    add(w.get("console_lines_dropped") == 0, "dropped console lines", f"{w.get('console_lines_dropped')}")

    def raw_integrity():
        meta = json.loads((run / "raw" / "logs.json").read_text())["logs"]
        bad = []
        for name, m in meta.items():
            f = run / "raw" / f"{name}.f64"
            size = f.stat().st_size if f.exists() else -1
            row = 8 * int(m["cols"])
            want = (logs.get(name) or {}).get("rows") if name != "cbspans" else w.get("cbspans_rows")
            if size < 0 or size % row or (want is not None and size // row != want):
                bad.append(f"{name}: {size} B, {size / row:.2f} rows, expected {want}")
        add(not bad, "raw logs whole (.f64 size and rows)", "; ".join(bad) if bad else f"{len(meta)} files")
    guarded("raw logs whole (.f64 size and rows)", raw_integrity)

    st = load(run, "stages")

    def stages_sane():
        if st.shape[1] < 8:
            raise ValueError("no stages log")
        k = st[:, 0]
        t = st[:, [1, 5, 6, 7]]
        problems = []
        if np.any(~np.isfinite(k)) or np.any(k != np.round(k)):
            problems.append("non-integer tick numbers")
        ki = np.nan_to_num(k, nan=-1).astype(int)              # the node numbers its ticks 1..n
        if len(ki) and (np.any(np.diff(ki) <= 0) or ki[0] < 1 or ki[-1] > n_t):
            problems.append("tick numbers not unique, increasing, within the ticks")
        if np.any(~np.isfinite(t)):
            problems.append(f"NaN in a timing column ({int(np.sum(~np.isfinite(t)))} values)")
        if np.any(np.diff(st[:, 1]) < 0):
            problems.append("tick start times out of order")
        add(not problems, "stages log sane", "; ".join(problems) or f"{len(st)} rows")
        dropped_st = (logs.get("stages") or {}).get("dropped_rows", 0)
        # (+1: the last request may still be in flight when the run ends, as in the server cross-check)
        add(n_t - len(st) - dropped_st <= miss + 1, "stages vs counters (every tick without a row, other than a dropped "
            "row, is a reported miss)", f"{n_t - len(st)} ticks without a row ({dropped_st} dropped rows); "
            f"the counters report {miss} missed (+1 in flight at the end allowed)")
    guarded("stages log sane", stages_sane)

    # ---- received topics, armed/Offboard, fixed hover
    subs = PX4_SUBS_ALL if mode == "rehearsal" else PX4_SUBS_SMOKE
    for name, key in subs.items():
        n = sub_count(c, key)
        add(n is not None and n > 0, f"received: {name}", f"{n}")
    for h, v in c.items():
        if h.startswith("sub ") and any(k in h for k in NOT_STEP4):
            add(None, f"not part of step 4: {h[4:]}", f"{v}")
    if mode in ("smoke", "run"):
        stt = load(run, "status")
        bad = stt[(stt[:, 1] == NAV_OFFBOARD) | (stt[:, 2] == ARMED)] if stt.shape[1] >= 3 else stt[:0]
        add(stt.shape[1] >= 3 and len(stt) > 0 and len(bad) == 0, "PX4 never armed, never Offboard",
            f"status changes {stt[:, :3].round(2).tolist() if stt.shape[1] >= 3 else 'none'}")
    if mode in ("smoke", "run"):                 # (go-step4-lab-session 3.1) indoors without mocap EKF2 has no position:
        dry = load(run, "dry")                   # the node solves from the fixed hover state; reported, never gated
        if dry.ndim == 2 and dry.shape[1] >= 3:
            add(None, "fixed-hover ticks (no valid position; labelled in dry.npz, included in the gates, not gated)",
                f"{int(dry[:, 2].sum())} of {len(dry)} ticks")
    if mode == "rehearsal":
        od, dry = load(run, "odom"), load(run, "dry")
        if len(od) > 1 and dry.shape[1] >= 3:
            lo, hi = od[0, 0] + 0.5, od[-1, 0] - 0.5
            win = (dry[:, 1] >= lo) & (dry[:, 1] <= hi)
            add(int(win.sum()) > 0 and int(dry[win, 2].sum()) == 0, "fixed-hover ticks while the bench odometry is valid",
                f"{int(dry[win, 2].sum())} of {int(win.sum())} ticks (outside the window: {int(dry[~win, 2].sum())} "
                f"of {int((~win).sum())}, labelled)")
        else:
            add(False, "fixed-hover ticks while the bench odometry is valid", "no odometry or dry log")

    # ---- the timers (cbspans) and the stream
    def timers():
        z = np.load(run / "cbspans.npz")
        a, kinds = z["a"], [str(k) for k in z["kinds"]]
        ti, si = kinds.index(TICK_KIND), kinds.index(STREAM_KIND)
        ts, ss = np.sort(a[a[:, 2] == ti, 0]), np.sort(a[a[:, 2] == si, 0])
        gt, gs = 1e3 * float(np.max(np.diff(ts))), 1e3 * float(np.max(np.diff(ss)))
        add(gs <= GAP_STREAM_MS, "stream timer: largest gap", f"{gs:.2f} ms (<= {GAP_STREAM_MS:g})")
        add(gt <= GAP_TICK_MS, "tick timer: largest gap", f"{gt:.2f} ms (<= {GAP_TICK_MS:g})")
        rate = (len(ss) - 1) / (ss[-1] - ss[0])
        add(abs(rate - 50.0) <= 0.5, "stream rate (the stream timer's starts)", f"{rate:.2f} Hz (50 +- 1 %)")
        sp, ocm = c.get("out trajectory_setpoint"), c.get("out offboard_control_mode")
        add(sp is not None and abs(sp - len(ss)) <= 2, "cross-check: setpoints (counts.csv) = stream timer starts",
            f"{sp} vs {len(ss)} (within 2)")
        srow = (logs.get("stream") or {})
        rows = srow.get("rows", -1) + srow.get("dropped_rows", 0)
        add(ocm == sp == rows, "offboard modes = setpoints = stream rows + stream dropped rows", f"{ocm}, {sp}, {rows}")
        wcb = 1e3 * (a[:, 1] - a[:, 0])
        i = int(np.argmax(wcb))
        add(wcb[i] <= CALLBACK_MS, "largest callback wall time",
            f"{wcb[i]:.1f} ms (cpu {1e3 * a[i, 3]:.2f} ms, {kinds[int(a[i, 2])]}; <= {CALLBACK_MS:g})")
    guarded("the timers (cbspans)", timers)

    # ---- the timing gates (go-session0-logging 3.3): over the logged ticks, with every tick the counters report
    # unsolved and that has no row counted as late (a dropped row is unobserved: "log rows dropped" fails it)
    def gates():
        if st.shape[1] < 8:
            raise ValueError("no stages log")
        rdy = 1e3 * (st[:, 7] - st[:, 1])
        dn = 1e3 * ((st[:, 5] - st[:, 1]) + (st[:, 7] - st[:, 6]))
        dropped_st = (logs.get("stages") or {}).get("dropped_rows", 0)
        unsolved = max(0, n_t - len(st) - dropped_st)                # ticks without a reply (timeouts, skipped)
        late_logged = ~(rdy <= charge_ms)                            # NaN counts as late
        n_late = int(late_logged.sum()) + unsolved
        k = np.nan_to_num(st[:, 0], nan=-1).astype(int)
        run_, best, prev = 0, 0, None
        for kk, x in zip(k, late_logged):                            # consecutive late among the logged ticks
            if not x:
                run_ = 0
            elif run_ and prev is not None and kk == prev + 1:
                run_ += 1
            else:
                run_ = 1
            best = max(best, run_)
            prev = kk
        best = max(best, int(hc.get("max_consecutive_missed") or 0))  # ... and the counters' unsolved runs
        UNSOLVED = 1e6
        allr = np.concatenate([np.nan_to_num(rdy, nan=UNSOLVED), np.full(unsolved, UNSOLVED)])
        p99 = np.percentile(allr, 99) if len(allr) else UNSOLVED
        add(p99 <= charge_ms, "ready p99 (logged ticks + unsolved)",
            ("unsolved" if p99 >= UNSOLVED else f"{p99:.2f} ms") + f" (<= {charge_ms:g})")
        n_all = len(st) + unsolved
        add(n_all > 0 and n_late <= 0.01 * n_all, "late (logged ticks + unsolved)",
            f"{n_late} of {n_all} ({100 * n_late / max(n_all, 1):.2f} %, <= 1 %)")
        add(best < 3, "consecutive late", f"{best} (< 3)")
        dp = np.percentile(np.nan_to_num(dn, nan=1e6), 99) if len(dn) else math.inf
        add(dp <= DNODE_MS, "d_node p99", f"{dp:.2f} ms (<= {DNODE_MS:g})")
    guarded("solve-chain gates", gates)

    # ---- reported (INFO)
    add(None, "writer: step maxima (ms)", json.dumps(w.get("step_max_ms")))
    dur = None
    try:
        dur = float(st[-1, 1] - st[0, 1]) if len(st) > 1 else None
    except Exception:                            # noqa: BLE001
        pass
    marg = {}
    for name, v in logs.items():
        cap, hwm, rows = v.get("bounded_chunk_rows"), v.get("hwm_rows"), v.get("rows")
        if cap and dur and rows and hwm is not None:
            rate = rows / dur
            marg[name] = {"hwm_rows": hwm, "cap_rows": cap, "margin_s": round((cap - hwm) / rate, 1)}
    if w.get("cbspans_chunk_rows") and dur and w.get("cbspans_rows"):
        rate = w["cbspans_rows"] / dur
        marg["cbspans"] = {"hwm_rows": w.get("cbspans_hwm_rows"), "cap_rows": w["cbspans_chunk_rows"],
                           "margin_s": round((w["cbspans_chunk_rows"] - (w.get("cbspans_hwm_rows") or 0)) / rate, 1)}
    if marg:
        least = min(marg, key=lambda k: marg[k]["margin_s"])
        add(None, "chunks: the smallest margin left (s at the measured rate)", f"{least}: {marg[least]}")
    add(None, "console queue peak", f"{w.get('console_queue_peak')} of {w.get('console_queue_cap')}")
    add(None, "memory", json.dumps(summ.get("memory")))
    tf = thread_faults(run)
    if tf:
        add(None, "page faults per thread over the run (minor, major)", json.dumps(tf))
    fdf = run / "fd_midrun.txt"
    if fdf.exists():
        sd = [ln for ln in fdf.read_text().splitlines() if ln.startswith("SD ")]
        add(None, "open files at mid-run on the SD card (other than raw/)", "; ".join(sd) if sd else "none")
    io = io_maxima(run)
    add(None, "I/O pressure and dirty pages (max)", json.dumps(io) if io else "no io.csv")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    ap.add_argument("--mode", required=True, choices=("smoke", "run", "rehearsal"))
    ap.add_argument("--node-exit", type=int, required=True)
    ap.add_argument("--expect-sysid", type=int, default=2)
    ap.add_argument("--charge-ms", type=float, default=42.0)
    ap.add_argument("--json", default=None)
    a = ap.parse_args(argv)
    res = check(Path(a.run), a.mode, a.node_exit, a.expect_sysid, a.charge_ms)
    for v, name, detail in res:
        print(f"    {v:4s} {name}: {detail}")
    fails = [name for v, name, _ in res if v == "FAIL"]
    if a.json:
        Path(a.json).write_text(json.dumps({"mode": a.mode, "checks": res, "pass": not fails}, indent=1))
    print("STEP4 CHECK PASS" if not fails else f"STEP4 CHECK FAIL: {fails}")
    return 0 if not fails else 1


if __name__ == "__main__":
    raise SystemExit(main())
