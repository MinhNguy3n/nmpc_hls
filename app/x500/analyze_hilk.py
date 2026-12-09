"""HIL-K (X500; fixed in .copilot/chats/2026-12-06-claude-to-claude-x500-go-k2-hilk-delay-stress.md section 5; real-link
plan section 1.3). Label: HIL in Gazebo SITL with the node AND the solver on the KV260 (node over DDS on the cable,
solver on the same board), n = 10 per reference. Not a flight claim.

Set-up: on the KV260, hilk_runner.py (one per session, started by the user) runs arena_node.py C3N (W8, --ref-start,
--state-est n2b, --remote 10.42.0.29:5760 (the board itself) --remote-model px4cl_x500_est_h0_W8_axis) on each run command from the PC;
px4cl_server.py serves overlay-px4cl-w8 on the same board. On the PC: Gazebo SITL, PX4 SITL, the agent, /clock, the
mocap node (arena_session.sh with HILK=1: hilk_client.py replaces the local arena_node). Stress emulation off.
  spec      writes sitl/specs/hilk_plumb.txt (C3N R1 seed 6) and sitl/specs/hilk.txt (the other 19 runs)
  plumb     the plumbing check: complete, 0 missed ticks, node CPU time logged, N2b on every tick (0 fallbacks), the W8
            model reported
  evaluate  outcome (fixed): HIL-K C3N vs the HIL W8 block's C3N (hilw8_c3n_*), same seeds: "matches" if |median
            paired difference| <= 1 cm per reference, otherwise the difference and its sign. Also: zero missed deadlines;
            the node's per-tick CPU and wall time on the A53 (median, p99, max; N2b included) and its RSS; the PL time
            with the node on the same board; the board's CPU load; whether p99 node time + the solve fits the deadline.

    /usr/bin/python3 -s app/x500/analyze_hilk.py spec|plumb|evaluate
"""

from __future__ import annotations

import argparse
import json
import re
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_c as AC  # noqa: E402
import analyze_h0 as AH0  # noqa: E402
import analyze_hil_w8 as HW  # noqa: E402
import analyze_n1 as N1  # noqa: E402
import analyze_s5b as A5  # noqa: E402
import d_model_error as D  # noqa: E402
import link_stress as LS  # noqa: E402
import planner_cl as PC  # noqa: E402
import references as REF  # noqa: E402

LOGS = A5.LOGS
SPECS = HERE / "sitl/specs"
SEEDS = tuple(range(6, 16))
MODEL = "px4cl_x500_est_h0_W8_axis"
DELTA_M = 0.01
TS = 0.05
HEADER = ["# Run with HILK=1 MODEL=x500_est_mocap PX4CL_POINT=x500_est_h0 REMOTE=10.42.0.29:5760 "
          f"REMOTE_MODEL={MODEL} (REMOTE is the server",
          "# on the board itself, at the address serve_px4cl.sh binds; a local connection for the board-side node), with the board running serve_px4cl.sh overlay-px4cl-w8",
          "# and hilk_start.sh, the 6C off or TELEM2 unplugged, no uXRCE-DDS agent on the board. Stress emulation off.",
          "# STAGE TAG MODE REF SEED LEAD_S WEIGHTS REFSTART STATEEST"]


CHARGE_SOLVE_S = 0.037          # go-fixed-charge-hilk 2: the fixed solve part (+ T_HOST_PX4 4 ms = 41 ms per tick);
#                                 go-charge46-hilk 2: 0.042 (46 ms) - set by the CLI's --charge-solve
LATE_MAX_FRAC = 0.01


def spec() -> None:
    c3n = "px4cl {ref} {s} 0.0 8 1 n2b c3n_f"
    fixed = ["# Charge (go-fixed-charge-hilk section 2): fixed, 37 ms solve part + T_HOST_PX4 4 ms = 41 ms on every tick",
             "# (args/c3n_f.args: --charge-fixed 0.037 --gc-pause-active; the GC pause changes timing only)."]
    (SPECS / "hilk_plumb.txt").write_text("\n".join(
        ["# HIL-K plumbing run (go-k2-hilk-delay-stress section 5): C3N R1 seed 6; must be complete, 0 missed ticks,",
         "# node CPU time logged, N2b on every tick (analyze_hilk.py plumb); plus (go-fixed-charge-hilk 3.3) from the",
         "# run's wall-time stages: ready p99 <= 37 ms, and at RTF 1 a late fraction (ready > 37 ms) <= 1 %, no 3",
         "# consecutive. If it fails: stop; the charge is not adjusted after seeing data.",
         "# Configuration (go-node-speed-hilk section 1): HILK_CHECK=15 GT_OFF=1 (the decode check at the session's",
         "# start, the board's ground-truth subscription off), the PC recorder on (always with HILK=1), no clock relay;",
         "# on the board the receive buffers >= 26214400 (hilk_start.sh refuses otherwise) and the runner's best-effort",
         "# clock. The earlier attempts are kept in hilk_attempt1/ and hilk_attempt2/.", *fixed,
         *HEADER,
         "hilk c3n_R1_seed6 " + c3n.format(ref="R1", s=6)]) + "\n")
    lines = ["# HIL-K block: C3N on R1 seeds 7-15 and R2 seeds 6-15 (R1 seed 6 is the plumbing run).",
             "# With the plumbing run's configuration: GT_OFF=1 (no decode check), buffers as set.", *fixed, *HEADER]
    for s in SEEDS:
        for ref in REF.NAMES:
            if (ref, s) != ("R1", 6):
                lines.append(f"hilk c3n_{ref}_seed{s} " + c3n.format(ref=ref, s=s))
    (SPECS / "hilk.txt").write_text("\n".join(lines) + "\n")
    lines = ["# SIL C3N-F (go-fixed-charge-hilk 3.2): C3N (W8, --ref-start, --state-est n2b), node on the PC with the float",
             "# solver, the fixed 41 ms charge, stress off; R1, R2 x seeds 6-15, interleaved by seed. The comparator of",
             "# HIL-K at the same charge. Stop checks: 20 runs present and complete, 0 missed, N2b on every tick.", *fixed,
             "# Run with MODEL=x500_est_mocap PX4CL_POINT=x500_est_h0 (no REMOTE: the node's own float solver).",
             "# STAGE TAG MODE REF SEED LEAD_S WEIGHTS REFSTART STATEEST EXTRA"]
    for s in SEEDS:
        for ref in (REF.NAMES if s % 2 == 0 else REF.NAMES[::-1]):
            lines.append(f"c3nf c3n_{ref}_seed{s} " + c3n.format(ref=ref, s=s))
    (SPECS / "c3nf.txt").write_text("\n".join(lines) + "\n")
    print(SPECS / "hilk_plumb.txt", SPECS / "hilk.txt", SPECS / "c3nf.txt")


def late_rtf1(runs) -> dict | None:
    """go-fixed-charge-hilk 3.3: at RTF 1 equivalent, from the wall-time stages: the share of ticks whose ready
    (setpoint ready - tick start) exceeds the 37 ms solve charge, and the longest run of consecutive late ticks."""
    out, n, late, longest, per = [], 0, 0, 0, {}
    for p in runs or []:
        f = p / "stages.npz"
        if not f.exists():
            continue
        st = np.load(f)["a"]
        if not len(st):
            continue
        st = st[np.argsort(st[:, 0])]
        rdy = st[:, 7] - st[:, 1]
        lt = rdy > CHARGE_SOLVE_S
        run = best = 0
        prev_k = None
        for k, x in zip(st[:, 0], lt):
            if not x:
                run = 0
            elif run > 0 and prev_k is not None and k == prev_k + 1:
                run += 1
            else:
                run = 1
            best = max(best, run)
            prev_k = k
        n, late, longest = n + len(st), late + int(lt.sum()), max(longest, best)
        per[p.name] = {"ticks": int(len(st)), "late": int(lt.sum()), "late_frac": float(lt.mean()),
                       "longest_consecutive_late": int(best)}
    if not n:
        return None
    return {"ticks": n, "late": late, "late_frac": late / n, "longest_consecutive_late": longest,
            "late_allowed": int(LATE_MAX_FRAC * n), "charge_solve_ms": 1e3 * CHARGE_SOLVE_S,
            "pass": late / n <= LATE_MAX_FRAC and longest < 3, "per_run": per}


def cpuidle_usage(path: Path) -> dict | None:
    """hilk_check.sh's cpuidle lines -> {cpu: {state name: usage count}} (go-replay-rule-hilk 2.1)."""
    if not path.exists():
        return None
    out, cpu = {}, None
    for ln in path.read_text().splitlines():
        m = re.match(r"^(cpu\d+): governor", ln)
        if m:
            cpu = m.group(1)
            continue
        m = re.match(r"^\s+idle state\d+: (\S+) latency (\d+) us .* usage (\d+)", ln)
        if m and cpu:
            out.setdefault(cpu, {})[m.group(1)] = {"latency_us": int(m.group(2)), "usage": int(m.group(3))}
    return out or None


def cpuidle_delta(before: Path, after: Path) -> dict | None:
    """The per-CPU, per-state idle entries over the HIL-K session (after - before), and each state's share."""
    b, a = cpuidle_usage(before), cpuidle_usage(after)
    if not b or not a:
        return {"before": str(before) if b else None, "after": str(after) if a else None, "note": "read-out missing"}
    d = {c: {st: a[c][st]["usage"] - b[c][st]["usage"] for st in a[c] if st in b.get(c, {})} for c in a}
    tot = {st: sum(d[c].get(st, 0) for c in d) for st in {s for c in d for s in d[c]}}
    n = sum(tot.values()) or 1
    return {"delta_per_cpu": d, "delta_total": tot, "share": {st: v / n for st, v in tot.items()},
            "latency_us": {st: next(a[c][st]["latency_us"] for c in a if st in a[c]) for st in tot}}


def _q(v) -> dict | None:
    v = np.asarray(v, float)
    v = v[np.isfinite(v)]
    if not v.size:
        return None
    return {"n": int(v.size), "median_ms": 1e3 * float(np.median(v)), "p90_ms": 1e3 * float(np.percentile(v, 90)),
            "p99_ms": 1e3 * float(np.percentile(v, 99)), "max_ms": 1e3 * float(v.max())}


def rtt_split(p) -> dict | None:
    """go-rtt-diagnostic-session 3.1: per tick, with the server's stamps (stages columns 12-13, the board's monotonic
    clock): out = t_srv_recv - t_send, server text = t_srv_send - t_srv_recv - compute, back = t_reply_parsed -
    t_srv_send (kernel wake + GIL wait); and the main-thread callbacks overlapping each solve window (send -> reply
    parsed) from cbspans.npz: count and overlap time, all callbacks and without the tick's own. Also the callback
    rate per wall second by kind over the active phase. For all ticks and for the late ones (ready > 37 ms)."""
    f = p / "stages.npz"
    if not f.exists():
        return None
    st = np.load(f)["a"]
    if st.shape[1] < 14:
        return {"note": "no server stamps in this run's stages (older log)"}
    w0, w1, comp = st[:, 5], st[:, 6], st[:, 9]
    out, srv, back = st[:, 12] - w0, st[:, 13] - st[:, 12] - comp, w1 - st[:, 13]
    late = (st[:, 7] - st[:, 1]) > CHARGE_SOLVE_S
    r = {"stamped_ticks": int(np.isfinite(st[:, 12]).sum()), "ticks": int(len(st)), "late": int(late.sum())}
    r["all"] = {"out": _q(out), "server_text": _q(srv), "back": _q(back), "compute": _q(comp),
                "rtt_overhead": _q(w1 - w0 - comp)}
    r["late_ticks"] = {"out": _q(out[late]), "server_text": _q(srv[late]), "back": _q(back[late]),
                       "rtt_overhead": _q((w1 - w0 - comp)[late])} if late.any() else None
    cf = p / "cbspans.npz"
    if cf.exists():
        z = np.load(cf)
        sp, kinds = z["a"], [str(k) for k in z["kinds"]]
        if len(sp):
            sp = sp[np.argsort(sp[:, 0])]
            tick_k = [i for i, k in enumerate(kinds) if "(tick)" in k]
            n_all, t_all, n_x, t_x = (np.zeros(len(st)) for _ in range(4))
            ends = np.maximum.accumulate(sp[:, 1])          # main-thread callbacks run one after another
            for i, (a0, a1) in enumerate(zip(w0, w1)):
                if not (np.isfinite(a0) and np.isfinite(a1)):
                    continue
                j0, j1 = np.searchsorted(ends, a0, "right"), np.searchsorted(sp[:, 0], a1, "left")
                seg = sp[j0:j1]
                ov = np.clip(np.minimum(seg[:, 1], a1) - np.maximum(seg[:, 0], a0), 0, None)
                notick = ~np.isin(seg[:, 2], tick_k)
                n_all[i], t_all[i], n_x[i], t_x[i] = len(seg), ov.sum(), notick.sum(), ov[notick].sum()
            def cnt(v):
                v = v[np.isfinite(v)]
                return {"median": float(np.median(v)), "p90": float(np.percentile(v, 90)), "max": float(v.max())} \
                    if v.size else None
            r["callbacks_in_window"] = {
                "all_ticks": {"count": cnt(n_all), "time": _q(t_all), "count_no_tick": cnt(n_x), "time_no_tick": _q(t_x)},
                "late_ticks": {"count": cnt(n_all[late]), "time": _q(t_all[late]), "count_no_tick": cnt(n_x[late]),
                               "time_no_tick": _q(t_x[late])} if late.any() else None}
            a = info(p)
            ev = {e["event"]: e["wall"] for e in a.get("events", [])}
            if "phase active" in ev:
                e1 = ev.get("phase hold_end", sp[-1, 1])
                m = (sp[:, 0] >= ev["phase active"]) & (sp[:, 0] < e1)
                dur = e1 - ev["phase active"]
                r["callback_rate_active_per_wall_s"] = {kinds[int(k)]: float(np.sum(sp[m, 2] == k) / dur)
                                                        for k in np.unique(sp[m, 2])}
                r["callback_busy_frac_active"] = float((sp[m, 1] - sp[m, 0]).sum() / dur)
                r["callback_cost_active"] = {kinds[int(k)]: {
                    "rate_per_wall_s": float(np.sum(sp[m, 2] == k) / dur),
                    "wall_mean_ms": 1e3 * float(np.mean(sp[m & (sp[:, 2] == k), 1] - sp[m & (sp[:, 2] == k), 0])),
                    "wall_p99_ms": 1e3 * float(np.percentile(sp[m & (sp[:, 2] == k), 1] - sp[m & (sp[:, 2] == k), 0], 99)),
                    "wall_share": float(np.sum(sp[m & (sp[:, 2] == k), 1] - sp[m & (sp[:, 2] == k), 0]) / dur),
                    **({"cpu_mean_ms": 1e3 * float(np.mean(sp[m & (sp[:, 2] == k), 3])),
                        "cpu_p99_ms": 1e3 * float(np.percentile(sp[m & (sp[:, 2] == k), 3], 99)),
                        "cpu_share": float(np.sum(sp[m & (sp[:, 2] == k), 3]) / dur)} if sp.shape[1] > 3 else {})}
                    for k in np.unique(sp[m, 2])}
    r["diag_config"] = info(p).get("diag_config")
    return r


def rss_stalls(p) -> dict:
    """go-gc-freeze-hilk-rerun 2 (reports, not gates): the node's RSS points and the stall report from arena.json,
    with the largest gaps per phase and the node's own full collections (go-replay-rule-hilk 2.2)."""
    a = info(p)
    st = a.get("stalls") or {}
    out = {k: v for k, v in st.items() if not k.endswith("_phase") and k != "label"}
    for k in ("callback_gap_per_phase", "stream_gap_per_phase"):
        out[k] = {ph: round(m["gap_ms"], 2) for ph, m in (st.get(k) or {}).items()}
    return {"rss": a.get("rss"), "stalls": out}


def c3nf(stage: str = "c3nf") -> dict:
    """SIL C3N-F (stage c3nf, 41 ms) or C3N-F2 (stage c3nf2, 46 ms; go-charge46-hilk 3.2): stop checks and the
    descriptive comparison with N1 C3N (30.4 ms) and, for c3nf2, with C3N-F (41 ms)."""
    PC.use_point(AH0.POINT)
    A5.validated_params = AH0.h0_params
    cf = {(r, s): A5.A3.latest(f"{stage}_c3n_{r}_seed{s}_*") for r in REF.NAMES for s in SEEDS}
    n1 = {(r, s): A5.A3.latest(f"n1_c3n_{r}_seed{s}_*") for r in REF.NAMES for s in SEEDS}
    f1 = {(r, s): A5.A3.latest(f"c3nf_c3n_{r}_seed{s}_*") for r in REF.NAMES for s in SEEDS} if stage != "c3nf" else {}
    present = [k for k, v in cf.items() if v]
    infos = {k: info(cf[k]) for k in present}
    chg = sorted({v.get("charge_fixed") for v in infos.values()}, key=str)
    out = {"label": f"SIL {stage}: C3N, node on the PC (float solver), fixed charge {chg} s + 4 ms; n = 10 per reference",
           "runs_present": len(present), "runs_expected": 20,
           "complete": all(v["result"]["outcome"] == "complete" for v in infos.values()),
           "missed": {f"{k[0]}_seed{k[1]}": v["nmpc"]["missed_deadlines"] for k, v in infos.items()
                      if v["nmpc"]["missed_deadlines"]},
           "n2b_not_every_tick": [f"{k[0]}_seed{k[1]}" for k, v in infos.items()
                                  if (v.get("state_est_ticks") or {}).get("fallback", 1) != 0],
           "charge_fixed": sorted({v.get("charge_fixed") for v in infos.values()}, key=str)}
    out["stops_ok"] = (len(present) == 20 and out["complete"] and not out["missed"] and not out["n2b_not_every_tick"])
    R = {("cf", *k): AC.safe_analyze(cf[k]) for k in present}
    R.update({("n1", *k): AC.safe_analyze(v) for k, v in n1.items() if v})
    R.update({("f1", *k): AC.safe_analyze(v) for k, v in f1.items() if v})
    if out["stops_ok"]:
        for other, key in (("n1", "minus_N1_C3N"), ("f1", "minus_C3NF_41ms")):
            if not all((other, r, s) in R for r in REF.NAMES for s in SEEDS):
                continue
            d = {r: [R[("cf", r, s)]["rmse_3d_m"] - R[(other, r, s)]["rmse_3d_m"] for s in SEEDS] for r in REF.NAMES}
            out[("C3NF" if stage == "c3nf" else stage.upper()) + "_" + key] = {
                "median_diff_m": {r: float(np.median(x)) for r, x in d.items()}, "diffs_m": d,
                "positive_pairs": {r: int(np.sum(np.array(x) > 0)) for r, x in d.items()}}
    out["per_arm"] = {f"{arm}_{r}": {"rmse_3d_median_m": float(np.median([R[(arm, r, s)]["rmse_3d_m"] for s in SEEDS
                                                                       if (arm, r, s) in R])),
                                     "min_tilt_margin_deg": float(min(10 - R[(arm, r, s)]["max_tilt_deg"] for s in SEEDS
                                                                     if (arm, r, s) in R))}
                      for arm in ("cf", "n1", "f1") for r in REF.NAMES if any((arm, r, s) in R for s in SEEDS)}
    (LOGS / f"{stage}_eval.json").write_text(json.dumps(out, indent=1, default=float))
    return out


def info(p: Path) -> dict:
    return json.loads((p / "arena.json").read_text())


def topic_loss(run: Path) -> dict | None:
    """go-dstress-hilk-retry 3.2 step 3: per topic, the PC recording (pc_recorder.npz) against the board's logs over the
    same stamp window: messages on the PC (the reference: same host as the publishers), messages at the board, the
    largest stamp gap on each side. /clock at the board: its sim clock is sampled by the 50 Hz stream (stream.npz sim,
    wall); a freeze = sim time not advancing while wall time does, a jump = a sim step > 50 ms between stream calls."""
    f = run / "pc_recorder.npz"
    if not f.exists():
        return None
    pc = np.load(f)
    out = {}

    def gaps(st):
        st = np.sort(np.asarray(st, float))
        return 1e3 * float(np.diff(st).max()) if len(st) > 1 else None
    board = {}
    if (run / "gt.npz").exists() and not json.loads((run / "arena.json").read_text()).get("gt_off"):
        board["gt"] = np.load(run / "gt.npz")["a"][:, 0]
    elif (run / "gt_board.npz").exists():
        b = np.load(run / "gt_board.npz")["a"]
        board["gt"] = b[:, 0] if len(b) else np.zeros(0)
    if (run / "mocap.npz").exists():
        m = np.load(run / "mocap.npz")["a"]
        board["mocap"] = m[:, 2] if len(m) else np.zeros(0)
    for k in ("gt", "mocap"):
        p_st = pc[k][:, 1] if len(pc[k]) else np.zeros(0)
        if k in board and len(board[k]) and len(p_st):
            lo, hi = max(p_st.min(), board[k].min()), min(p_st.max(), board[k].max())
            pw, bw = p_st[(p_st >= lo) & (p_st <= hi)], board[k][(board[k] >= lo) & (board[k] <= hi)]
            out[k] = {"pc": int(len(pw)), "board": int(len(np.unique(bw))), "lost": int(len(np.setdiff1d(
                np.round(pw, 6), np.round(bw, 6)))), "pc_largest_gap_ms": gaps(pw), "board_largest_gap_ms": gaps(bw)}
        else:
            out[k] = {"pc": int(len(p_st)), "board": None if k not in board else int(len(board[k]))}
    st = np.load(run / "stream.npz")["a"]
    dsim, dwall = np.diff(st[:, 0]), np.diff(st[:, 1])
    c = pc["clock"][:, 1] if len(pc["clock"]) else np.zeros(0)
    out["clock"] = {"pc": int(len(c)), "pc_largest_gap_ms": gaps(c),
                    "board_sim_freezes_over_50ms_wall": int(np.sum((dsim <= 1e-9) & (dwall > 0.05))),
                    "board_sim_jumps_over_50ms": int(np.sum(dsim > 0.05)),
                    "board_largest_sim_step_ms": 1e3 * float(dsim.max()) if len(dsim) else None}
    return out


TARGETS_MS = {"d_node_p99": 12.0, "ready_p99": 40.0, "rtt_overhead_p99": 3.0}   # go-node-speed-hilk 3.3


def stages(runs) -> dict | None:
    """go-node-speed-hilk 3.6: the board's wall-time stages per tick from the runs' stages.npz (node_replay's
    format), and whether they meet the 3.3 targets (judged in wall ms; at RTF 0.5 the sim deadline is lenient)."""
    sys.path.insert(0, str(HERE / "sitl"))
    import node_replay as NR
    rows = [np.load(p / "stages.npz")["a"] for p in (runs or []) if (p / "stages.npz").exists()]
    rows = [r for r in rows if len(r)]
    if not rows:
        return None
    t = NR.stage_table(np.vstack(rows))
    t["targets_ms"] = TARGETS_MS
    t["meets"] = {"d_node_p99": t["d_node"]["p99_ms"] <= TARGETS_MS["d_node_p99"],
                  "ready_p99": t["ready"]["p99_ms"] <= TARGETS_MS["ready_p99"],
                  "rtt_overhead_p99": t["rtt_overhead"]["p99_ms"] <= TARGETS_MS["rtt_overhead_p99"]}
    return t


def plumb(stage: str = "hilk", tag: str = "c3n_R1_seed6") -> dict:
    """The plumbing criteria for one run (default the plumbing run; go-rtt-diagnostic-session: the diagnostic runs
    hilkA/B/C and the acceptance runs hilkacc, by --stage/--tag)."""
    p = A5.A3.latest(f"{stage}_{tag}_*")
    if p is None or not (p / "arena.json").exists():
        return {"pass": False, "reason": "no plumbing run (or no arena.json)"}
    a = info(p)
    h = a.get("hil") or {}
    t = a.get("state_est_ticks") or {}
    r = {"run": p.name, "outcome": a["result"]["outcome"], "model": h.get("model"), "missed_ticks": h.get("missed_ticks"),
         "state_est_ticks": t, "tick_cpu": a.get("tick_cpu"), "tick_wall": a.get("tick_wall"),
         "board_load": json.loads((p / "board_load.json").read_text()) if (p / "board_load.json").exists() else None}
    r["topic_loss"] = topic_loss(p)
    r["board_stages_wall"] = stages([p])
    tc = p / "topic_check" / "topic_check.json"
    r["topic_check"] = json.loads(tc.read_text()) if tc.exists() else None
    pcm = LOGS / "hilk_pc_msg_md5.json"                # the PC image's .msg md5s (computed 2026-12-06, Jazzy image)
    if r["topic_check"] and pcm.exists():
        pc = json.loads(pcm.read_text())["msg_md5"]
        tt = r["topic_check"]["topics"]
        r["definition_check"] = {
            "mismatch": [t["type"] for t in tt if t["type"] in pc and t["md5"] != pc[t["type"]]],
            "decode_errors": {t["topic"]: [t["errors"], t["first_error"]] for t in tt if t["errors"]},
            "received": {t["topic"]: t["n"] for t in tt}}
    r["node_log_decode_errors"] = sum("sequence size exceeds" in ln for ln in (p / "arena.log").read_text().splitlines()) \
        if (p / "arena.log").exists() else None
    if r["board_load"]:
        r["board_load"] = {k: v for k, v in r["board_load"].items() if k != "samples"}
    r["charge_fixed"] = a.get("charge_fixed")
    r["late_rtf1"] = late_rtf1([p])
    r.update(rss_stalls(p))
    r["rtt_split"] = rtt_split(p)
    bs = r["board_stages_wall"] or {}
    r["ready_p99_ms"] = (bs.get("ready") or {}).get("p99_ms")
    r["pass_base"] = bool(r["outcome"] == "complete" and r["missed_ticks"] == 0 and r["model"] == MODEL
                          and t.get("fallback") == 0 and t.get("n2b", 0) > 0 and (r["tick_cpu"] or {}).get("n", 0) > 0)
    r["pass_timing"] = bool(r["ready_p99_ms"] is not None and r["ready_p99_ms"] <= 1e3 * CHARGE_SOLVE_S
                            and (r["late_rtf1"] or {}).get("pass"))
    r["pass"] = bool(r["pass_base"] and r["pass_timing"] and r["charge_fixed"] == CHARGE_SOLVE_S)
    return r


def evaluate(stage: str = "hilk", sil: str = "c3nf") -> dict:
    PC.use_point(AH0.POINT)
    A5.validated_params = AH0.h0_params
    hk = {(r, s): A5.A3.latest(f"{stage}_c3n_{r}_seed{s}_*") for r in REF.NAMES for s in SEEDS}
    hw = {(r, s): A5.A3.latest(f"hilw8_c3n_{r}_seed{s}_*") for r in REF.NAMES for s in SEEDS}
    cf = {(r, s): A5.A3.latest(f"{sil}_c3n_{r}_seed{s}_*") for r in REF.NAMES for s in SEEDS}
    R = {("hilk", *k): AC.safe_analyze(v) for k, v in hk.items() if v and (v / "arena.json").exists()}
    R.update({("hilw8", *k): AC.safe_analyze(v) for k, v in hw.items() if v})
    R.update({("c3nf", *k): AC.safe_analyze(v) for k, v in cf.items() if v})
    present = [k for k, v in hk.items() if v and (v / "arena.json").exists()]
    per = [HW.hil_ok(hk[k]) for k in present]
    out = {"label": "HIL in Gazebo SITL, node and solver on the KV260 (HIL-K), C3N W8; n = 10 per reference",
           "runs_present": len(present), "runs_expected": 20, "per_run_failing": [x for x in per if not x["ok"]],
           "missed_deadlines": {f"{k[0]}_seed{k[1]}": info(hk[k])["nmpc"]["missed_deadlines"] for k in present
                                if info(hk[k])["nmpc"]["missed_deadlines"]}}
    def paired(b):
        d = {r: [R[("hilk", r, s)]["rmse_3d_m"] - R[(b, r, s)]["rmse_3d_m"] for s in SEEDS] for r in REF.NAMES}
        return d, {r: float(np.median(x)) for r, x in d.items()}
    if len(present) == 20 and all(("c3nf", r, s) in R for r in REF.NAMES for s in SEEDS):
        d, meds = paired("c3nf")                         # primary (go-fixed-charge-hilk 3.3): the same charge
        out["outcome_HILK_vs_SIL_C3NF"] = {
            "category": "matches" if all(abs(m) <= DELTA_M for m in meds.values()) else "differs",
            "median_diff_m": meds, "diffs_m": d, "positive_pairs": {r: int(np.sum(np.array(x) > 0)) for r, x in d.items()}}
    if len(present) == 20:
        d, meds = paired("hilw8")                        # descriptive: HIL C3N at 30.4 ms
        out["HILK_vs_HIL_C3N_different_charge"] = {"median_diff_m": meds, "diffs_m": d,
                                                   "label": f"different charge ({1e3 * CHARGE_SOLVE_S + 4:.0f} vs 30.4 ms)"}
    out["late_rtf1"] = late_rtf1([hk[k] for k in present])
    out["min_tilt_margin_deg"] = {r: float(min(10 - R[("hilk", r, s)]["max_tilt_deg"] for s in SEEDS
                                               if ("hilk", r, s) in R)) for r in REF.NAMES
                                  if any(("hilk", r, s) in R for s in SEEDS)}
    gov = LOGS / "board_replay" / "hilk_check3.txt"
    out["governor_readout"] = gov.read_text() if gov.exists() else None
    out["cpuidle_usage"] = cpuidle_delta(LOGS / "board_replay" / "hilk_check4_before.txt",
                                         LOGS / "board_replay" / "hilk_check4_after.txt")
    tx = [np.load(hk[k] / "tickx.npz")["a"] for k in present]
    tx = np.vstack(tx) if tx else np.zeros((0, 14))
    solved = tx[np.isfinite(tx[:, 12])] if len(tx) else tx
    hil = [np.load(hk[k] / "hil.npz")["a"] for k in present if (hk[k] / "hil.npz").exists()]
    hil = np.vstack(hil) if hil else np.zeros((0, 8))
    loads = [json.loads((hk[k] / "board_load.json").read_text()) for k in present if (hk[k] / "board_load.json").exists()]
    out["node_cpu_per_tick"] = LS.chain_summary(solved[:, 7]) if len(solved) else None
    out["node_wall_per_tick"] = LS.chain_summary(solved[:, 13]) if len(solved) and solved.shape[1] > 13 else None
    out["n2b_wall_per_tick"] = LS.chain_summary(solved[solved[:, 8] > 0, 8]) if len(solved) else None
    out["rtt"] = LS.chain_summary(hil[:, 5]) if len(hil) else None
    out["pl_run"] = LS.chain_summary(hil[:, 7]) if len(hil) else None
    out["server_compute"] = LS.chain_summary(hil[:, 6]) if len(hil) else None
    out["node_rss_kb_max"] = max((x["node_rss_kb_max"] for x in loads), default=None)
    out["board_cpu_busy"] = {"median_of_run_medians": float(np.median([x["cpu_busy_median"] for x in loads])) if loads else None,
                             "max": max((x["cpu_busy_max"] for x in loads), default=None), "ncpu": loads[0]["ncpu"] if loads else None}
    if out["node_wall_per_tick"] and out["rtt"]:
        p99 = (out["node_wall_per_tick"]["p99_ms"] + out["rtt"]["p99_ms"]) / 1e3
        out["deadline_fit"] = {"p99_node_wall_plus_p99_solve_ms": 1e3 * p99, "Ts_ms": 1e3 * TS,
                               "margin_ms": 1e3 * (TS - p99),
                               "note": "the measured node time replaces the plan's 12 ms d_node in its budget"}
    out["live_start_errors_steady"] = {"hilk_c3n": N1.start_errors([hk[k] for k in present])} if present else None
    out["board_stages_wall"] = stages(present and [hk[k] for k in present])
    out["topic_loss_per_run"] = {f"{k[0]}_seed{k[1]}": topic_loss(hk[k]) for k in present}
    out["rss_stalls_per_run"] = {f"{k[0]}_seed{k[1]}": rss_stalls(hk[k]) for k in present}
    out["rtt_split_per_run"] = {f"{k[0]}_seed{k[1]}": rtt_split(hk[k]) for k in present}
    gaps = [(f"{k[0]}_seed{k[1]}", x["stalls"].get(g)) for k, x in zip(present, out["rss_stalls_per_run"].values())
            for g in ("callback_gap", "stream_gap") if x["stalls"].get(g)]
    out["largest_stall"] = max(gaps, key=lambda t: t[1]["gap_ms"]) if gaps else None
    rep = {}
    for arm, dct in (("hilk", hk), ("hilw8", hw)):
        for r in REF.NAMES:
            rows = []
            for s in SEEDS:
                v = R.get((arm, r, s))
                if not v:
                    continue
                lo, hi = AC.split_rmse(D.load(dct[(r, s)]))
                rows.append({"seed": s, "rmse_3d_m": v["rmse_3d_m"], "rmse_t_lt5_m": lo, "rmse_t_ge5_m": hi,
                             "cross_rms_m": v["cross_rms_m"], "along_rms_m": v["along_rms_m"], "peak_m": v["peak_m"],
                             "max_tilt_deg": v["max_tilt_deg"], "tilt_margin_deg": 10 - v["max_tilt_deg"]})
            rep[f"{arm}_{r}"] = rows
    out["report"] = rep
    out["stages"] = {"hilk": stage, "sil": sil, "charge_solve_s": CHARGE_SOLVE_S}
    (LOGS / ("hilk_eval.json" if stage == "hilk" else f"{stage}_eval.json")).write_text(
        json.dumps(out, indent=1, default=float))
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("spec", "plumb", "evaluate", "c3nf"))
    ap.add_argument("--stage", default=None, help="plumb: the run's stage (hilk, hilkA/B/C, hilkacc, hilkL2, hilkacc2); "
                    "evaluate: the block's stage (hilk, hilk2); c3nf: the SIL stage (c3nf, c3nf2)")
    ap.add_argument("--tag", default="c3n_R1_seed6", help="plumb: the run's tag")
    ap.add_argument("--sil-stage", default="c3nf", help="evaluate: the SIL comparator's stage (c3nf, c3nf2)")
    ap.add_argument("--charge-solve", type=float, default=0.037,
                    help="s: the fixed solve charge the timing gates use (0.037; 0.042 since go-charge46-hilk)")
    a = ap.parse_args(argv)
    global CHARGE_SOLVE_S
    CHARGE_SOLVE_S = a.charge_solve
    if a.what == "spec":
        spec()
        return 0
    if a.what == "c3nf":
        res = c3nf(a.stage or "c3nf")
    else:
        res = plumb(a.stage or "hilk", a.tag) if a.what == "plumb" else evaluate(a.stage or "hilk", a.sil_stage)
    print(json.dumps({k: v for k, v in res.items() if k != "report"}, indent=1, default=float)[:8000])
    return 0 if a.what != "plumb" or res.get("pass") else 1


if __name__ == "__main__":
    raise SystemExit(main())
