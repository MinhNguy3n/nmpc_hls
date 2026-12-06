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


def spec() -> None:
    c3n = "px4cl {ref} {s} 0.0 8 1 n2b"
    (SPECS / "hilk_plumb.txt").write_text("\n".join(
        ["# HIL-K plumbing run (go-k2-hilk-delay-stress section 5): C3N R1 seed 6; must be complete, 0 missed ticks,",
         "# node CPU time logged, N2b on every tick (analyze_hilk.py plumb).",
         "# Configuration (go-node-speed-hilk section 1): HILK_CHECK=15 GT_OFF=1 (the decode check at the session's",
         "# start, the board's ground-truth subscription off), the PC recorder on (always with HILK=1), no clock relay;",
         "# on the board the receive buffers >= 26214400 (hilk_start.sh refuses otherwise) and the runner's best-effort",
         "# clock. NODE_ARGS: the sped-up node's options as fixed before the run (--charge-times if ready p99 > 30.4 ms,",
         "# --switch-interval if chosen). The earlier attempts are kept in hilk_attempt1/ and hilk_attempt2/.",
         *HEADER,
         "hilk c3n_R1_seed6 " + c3n.format(ref="R1", s=6)]) + "\n")
    lines = ["# HIL-K block: C3N on R1 seeds 7-15 and R2 seeds 6-15 (R1 seed 6 is the plumbing run).",
             "# With the plumbing run's configuration: GT_OFF=1 and its NODE_ARGS (no decode check), buffers as set.", *HEADER]
    for s in SEEDS:
        for ref in REF.NAMES:
            if (ref, s) != ("R1", 6):
                lines.append(f"hilk c3n_{ref}_seed{s} " + c3n.format(ref=ref, s=s))
    (SPECS / "hilk.txt").write_text("\n".join(lines) + "\n")
    print(SPECS / "hilk_plumb.txt", SPECS / "hilk.txt")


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


def plumb() -> dict:
    p = A5.A3.latest("hilk_c3n_R1_seed6_*")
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
    r["pass"] = bool(r["outcome"] == "complete" and r["missed_ticks"] == 0 and r["model"] == MODEL
                     and t.get("fallback") == 0 and t.get("n2b", 0) > 0 and (r["tick_cpu"] or {}).get("n", 0) > 0)
    return r


def evaluate() -> dict:
    PC.use_point(AH0.POINT)
    A5.validated_params = AH0.h0_params
    hk = {(r, s): A5.A3.latest(f"hilk_c3n_{r}_seed{s}_*") for r in REF.NAMES for s in SEEDS}
    hw = {(r, s): A5.A3.latest(f"hilw8_c3n_{r}_seed{s}_*") for r in REF.NAMES for s in SEEDS}
    R = {("hilk", *k): AC.safe_analyze(v) for k, v in hk.items() if v and (v / "arena.json").exists()}
    R.update({("hilw8", *k): AC.safe_analyze(v) for k, v in hw.items() if v})
    present = [k for k, v in hk.items() if v and (v / "arena.json").exists()]
    per = [HW.hil_ok(hk[k]) for k in present]
    out = {"label": "HIL in Gazebo SITL, node and solver on the KV260 (HIL-K), C3N W8; n = 10 per reference",
           "runs_present": len(present), "runs_expected": 20, "per_run_failing": [x for x in per if not x["ok"]],
           "missed_deadlines": {f"{k[0]}_seed{k[1]}": info(hk[k])["nmpc"]["missed_deadlines"] for k in present
                                if info(hk[k])["nmpc"]["missed_deadlines"]}}
    if len(present) == 20:
        d = {r: [R[("hilk", r, s)]["rmse_3d_m"] - R[("hilw8", r, s)]["rmse_3d_m"] for s in SEEDS] for r in REF.NAMES}
        meds = {r: float(np.median(x)) for r, x in d.items()}
        out["outcome_HILK_vs_HIL"] = {
            "category": "matches" if all(abs(m) <= DELTA_M for m in meds.values()) else "differs",
            "median_diff_m": meds, "diffs_m": d, "positive_pairs": {r: int(np.sum(np.array(x) > 0)) for r, x in d.items()}}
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
    (LOGS / "hilk_eval.json").write_text(json.dumps(out, indent=1, default=float))
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("spec", "plumb", "evaluate"))
    a = ap.parse_args(argv)
    if a.what == "spec":
        spec()
        return 0
    res = plumb() if a.what == "plumb" else evaluate()
    print(json.dumps({k: v for k, v in res.items() if k != "report"}, indent=1, default=float)[:8000])
    return 0 if a.what != "plumb" or res.get("pass") else 1


if __name__ == "__main__":
    raise SystemExit(main())
