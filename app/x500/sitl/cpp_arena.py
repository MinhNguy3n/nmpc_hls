#!/usr/bin/env python3
"""The C++ node's run directory -> the Python node's layout (go-cpp-node 2.1.5; docs/x500/cpp_node_plan.md 2.5), so
that analyze_hilk.py, analyze_bench.py and the other tools run on it unchanged:
  raw/<log>.f64 (the node's writer thread, chunks appended each second; columns in raw/logs.json) or raw/<log>.npy
                 (the harness) -> <log>.npz (np.savez_compressed, key "a", as arena_node writes them); a partial last
                 row (a kill mid-write) is dropped
  no node_summary.json (the node was killed: SIGKILL, power): a summary rebuilt from the logs and raw/events.jsonl,
                 outcome "incomplete" with that reason; the counters it cannot know are marked as rebuilt
  raw/odom_raw.npy -> odom.npz: the raw VehicleOdometry fields converted by state_bridge.odometry_to_state after the
                   run, exactly as arena_node --lean-callbacks converts its own odom_raw
  raw/cbspans.npy + raw/cbspans_kinds.txt -> cbspans.npz (a, kinds)
  node_summary.json -> arena.json: the same fields as arena_node's, the summaries by the same functions
                   (link_stress.chain_summary; arena_node.hil_summary's arithmetic)
Python-only fields: rss.*.gc_freeze_count = 0; stalls.gc_full.n = 0 ("C++ node: no garbage collector").

    python3 cpp_arena.py RUN_DIR          (writes the files next to raw/; raw/ is kept)
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import link_stress as LS  # noqa: E402
import state_bridge as B  # noqa: E402

LOGS = ("stream", "ticks", "status", "fs", "solves", "tickx", "lpos", "timesync", "mocap", "stages", "hil", "gt",
        "uplink", "rx", "dry")   # rx, dry: go-step4-readiness 3.3 / 3.2
LABEL_BASE = "SITL, model {model} (see app/x500/params/ for its source), PX4CL point {point}"


def odom_rows(raw: np.ndarray) -> np.ndarray:
    """odom_raw rows (t_avail mono ts tss pf vf position(3) q(4) velocity(3) angular_velocity(3)) -> the odom log
    rows (t_recv_sim t_recv_wall t_px4 t_px4_sample valid x(12)), by state_bridge.odometry_to_state as arena_node does
    after a --lean-callbacks run (the fields as float32, as the messages hold them)."""
    raw = np.asarray(raw, float)
    if raw.ndim != 2 or not len(raw):
        return np.array([], float)
    uw = B.YawUnwrapper()
    out = []
    for r in raw:
        ts, tss = int(r[2]), int(r[3])
        f = r[6:19].astype(np.float32)
        s = B.odometry_to_state(int(r[4]), f[0:3], f[3:7], int(r[5]), f[7:10], f[10:13], uw, ts, tss)
        out.append([r[0], r[1], ts * 1e-6, tss * 1e-6, float(s.valid), *s.x])
    return np.array(out, float)


def load_raw(raw: Path, name: str) -> np.ndarray:
    """A log as rows: raw/<name>.npy, else raw/<name>.f64 with its columns from raw/logs.json (whole rows only)."""
    if (raw / f"{name}.npy").exists():
        return np.load(raw / f"{name}.npy")
    f, meta = raw / f"{name}.f64", raw / "logs.json"
    if not f.exists() or not meta.exists():
        return np.array([], float)
    cols = json.loads(meta.read_text())["logs"][name]["cols"]
    a = np.fromfile(f, dtype="<f8")
    a = a[: (len(a) // cols) * cols]
    return a.reshape(-1, cols) if len(a) else np.array([], float)


def rebuilt_summary(raw: Path, logs: dict) -> dict:
    """node_summary.json's fields from the logs and raw/events.jsonl, for a run that ended without one (killed)."""
    ev = []
    if (raw / "events.jsonl").exists():
        for ln in (raw / "events.jsonl").read_text().splitlines():
            try:
                ev.append(json.loads(ln))
            except ValueError:
                pass                                       # a partial last line
    names = [e["event"] for e in ev]
    sup = [n[len("supervisor: "):] for n in names if n.startswith("supervisor: ")]
    tx, tk, hl = (logs[k] if logs[k].ndim == 2 else np.zeros((0, c)) for k, c in (("tickx", 14), ("ticks", 44),
                                                                                      ("hil", 8)))
    hil0 = next((n for n in names if n.startswith("HIL: solver ")), "")
    miss = [n for n in names if n.startswith("HIL miss k ")]
    consec = [int(n.rsplit("; ", 1)[1].split()[0]) for n in miss] or [0]
    act = next((e["t_sim"] for e in ev if e["event"] == "phase active"), None)
    n2b = int(np.sum((tx[:, 6] == 1) & (tx[:, 5] == 0))) if len(tx) else 0
    return {
        "rebuilt": "no node_summary.json: the node did not exit normally (killed); this summary is rebuilt from the "
                   "logs and raw/events.jsonl up to the last flush (the counters below are derived, not the node's)",
        "result": {"outcome": "incomplete", "reason": "node killed: no node summary (logs up to the last flush)"},
        "events": ev,
        "supervisor": {"failed": bool(sup), "reasons": sup[:1], "counts": None, "min_fence_margin": None,
                       "min_safety_margin": None, "max_tilt_deg": None},
        "nmpc": {"ticks": int(tx[:, 0].max()) if len(tx) else 0, "missed_deadlines": None, "overruns_skipped": None,
                 "solves": int(len(tk))},
        "hil_counts": {"backend": hil0.split("backend ")[1].split(",")[0] if "backend " in hil0 else "?",
                       "model": hil0.split("model ")[1].split(",")[0] if "model " in hil0 else "?",
                       "config": [10, 40, 25, 25], "ticks": int(tx[:, 0].max()) if len(tx) else 0,
                       "missed_ticks": len(miss), "timeouts": int(np.sum(hl[:, 4] == 1)) if len(hl) else 0,
                       "late_after_t_apply": sum("(late)" in n for n in miss), "max_consecutive_missed": max(consec)},
        "state_est_ticks": {"n2b": n2b, "fallback": int(np.sum(tx[:, 5] == 1)) if len(tx) else 0},
        "staleness_counts": {"odom": int(np.sum(np.isnan(tx[:, 12]))) if len(tx) else 0,
                             "acc": int(np.sum(tx[:, 5] == 1)) if len(tx) else 0, "consecutive_max": None},
        "start": None, "active_t0": act,
        "net_contacts": {"n_samples": sum(n.startswith("NET CONTACT") for n in names), "first": None},
        "gaps": {}, "first_callback_wall": None, "rss_points": {},
        "args": json.loads((raw / "args.json").read_text()) if (raw / "args.json").exists() else []}


def dds_errors(run: Path) -> dict | None:
    f = run / "arena.log"
    if not f.exists():
        return None
    txt = f.read_text(errors="replace").splitlines()
    pats = ("sequence size exceeds", "RTPS_MSG_IN Error", "RTPS_PDP Error", "deserializ", "Gid")
    hits = [ln for ln in txt if any(p in ln for p in pats)]
    return {"n": len(hits), "first": hits[0][:200] if hits else None, "patterns": list(pats)}


def _st(x):
    x = np.asarray(x, float)
    x = x[np.isfinite(x)]
    return {"n": int(x.size), "median_ms": 1e3 * float(np.median(x)), "p99_ms": 1e3 * float(np.percentile(x, 99)),
            "max_ms": 1e3 * float(x.max())} if x.size else {"n": 0}


def _args(argv: list) -> dict:
    """The node's flags (the C3N-F2 subset), as the C++ node parsed them."""
    a = {"ref": "R1", "yaw_mode": "tangent", "seed": 1, "weights": 1, "px4cl_point": "mockup_s5a", "state_est": "node",
         "ref_start": False, "charge_fixed": None, "charge_mode": "board_distribution", "remote": None,
         "remote_model": None, "remote_deadline": 0.05, "hil_max_consecutive": 3, "hil_max_miss_frac": 0.01,
         "stale_odom": 0.030, "stale_acc": 0.080, "stale_ticks": 3, "gt_off": False, "system_time": False,
         "gc_pause_active": False, "gt_topic": "/model/x500_sniff_mocap_0/odometry_gt", "lean_callbacks": False,
         "mode": "px4cl", "variant": "B", "conv": False, "sqp_weights": None}   # mode..sqp_weights: NMPC 2027
    conv = {"seed": int, "weights": int, "charge_fixed": float, "remote_deadline": float, "hil_max_consecutive": int,
            "hil_max_miss_frac": float, "stale_odom": float, "stale_acc": float, "stale_ticks": int}
    flat = []
    for s in argv:
        flat += s.split("=", 1) if s.startswith("--") and "=" in s else [s]
    i = 0
    while i < len(flat):
        k = flat[i][2:].replace("-", "_") if flat[i].startswith("--") else None
        if k in ("ref_start", "gt_off", "system_time", "gc_pause_active", "lean_callbacks", "conv"):
            a[k] = True
        elif k in a and i + 1 < len(flat):
            i += 1
            a[k] = conv.get(k, str)(flat[i])
        i += 1
    return a


def convert(run: Path) -> dict:
    raw = run / "raw"
    logs = {name: load_raw(raw, name) for name in LOGS}
    if (run / "node_summary.json").exists():
        s = json.loads((run / "node_summary.json").read_text())
    else:
        s = rebuilt_summary(raw, logs)
        (run / "node_summary_rebuilt.json").write_text(json.dumps(s, indent=1, default=float))
    if not s.get("args") and (raw / "args.json").exists():
        s["args"] = json.loads((raw / "args.json").read_text())
    a = _args(s.get("args", []))
    for name in LOGS:
        np.savez_compressed(run / f"{name}.npz", a=logs[name])
    np.savez_compressed(run / "odom.npz", a=odom_rows(load_raw(raw, "odom_raw")))
    cb = load_raw(raw, "cbspans")
    if len(cb) or (raw / "cbspans_kinds.txt").exists():
        kinds = (raw / "cbspans_kinds.txt").read_text().splitlines() if (raw / "cbspans_kinds.txt").exists() else []
        np.savez_compressed(run / "cbspans.npz", a=np.asarray(cb, float).reshape(-1, 4), kinds=np.array(kinds))
    tickx, hil, stages = logs["tickx"], logs["hil"], logs["stages"]
    tx = tickx if tickx.ndim == 2 else np.zeros((0, 14))
    hc = s["hil_counts"]
    rows = hil if hil.ndim == 2 else np.zeros((0, 8))
    ticks = max(hc["ticks"], 1)
    n_miss = hc["missed_ticks"]
    hil_sum = {"label": "HIL engineering (KV260 board solver over TCP; no tracking claim)", "remote": a["remote"],
               "backend": hc["backend"], "model": hc["model"], "expected_model": a["remote_model"],
               "config": hc["config"], "deadline_ms": 1e3 * a["remote_deadline"], "ticks": hc["ticks"],
               "missed_ticks": n_miss, "timeouts": hc["timeouts"], "late_after_t_apply": hc["late_after_t_apply"],
               "max_consecutive_missed": hc["max_consecutive_missed"], "miss_frac": n_miss / ticks,
               "limits": {"max_consecutive": a["hil_max_consecutive"], "max_miss_frac": a["hil_max_miss_frac"]},
               "link_fail": bool(n_miss / ticks > a["hil_max_miss_frac"]
                                 or hc["max_consecutive_missed"] >= a["hil_max_consecutive"]),
               "rtt": _st(rows[rows[:, 4] == 0, 5] if len(rows) else []),
               "server_compute": _st(rows[:, 6] if len(rows) else []), "pl_run": _st(rows[:, 7] if len(rows) else [])}
    model = a["gt_topic"].split("/")[2] if a["gt_topic"].count("/") >= 3 else a["gt_topic"]
    sqp = a["mode"] == "sqp"   # NMPC 2027: the SQP backend in the node's own process (no remote server)
    solver = (f"sqp {a['variant']}{' conv' if a['conv'] else ' rti'} {a['sqp_weights']} (in the node process)" if sqp
              else f"board {a['remote']}")
    label = (("Gazebo SITL plant, SQP backend in the C++ node's process (NMPC 2027; SIL when the node runs on the PC, "
              "HIL when it runs on the KV260); " if sqp else
              "HIL engineering (Gazebo SITL plant, KV260 board solver over TCP; no tracking claim); ")
             + LABEL_BASE.format(model=model, point=a["px4cl_point"]) + "; node: x500_cpp_node (C++)")
    if sqp:
        hil_sum["label"] = "the solver link (SQP backend in process): timeouts = solves not accepted (no plan)"
        np.savez_compressed(run / "sqp.npz", a=load_raw(raw, "sqp"))
    gaps = s.get("gaps", {})
    stg = stages if stages.ndim == 2 else np.zeros((0, 14))
    info = {
        "label": label, "node": "x500_cpp_node", "px4cl_point": a["px4cl_point"], "mode": a["mode"], "ref": a["ref"],
        "yaw_mode": a["yaw_mode"], "seed": a["seed"], "solver": solver, "weights": a["weights"],
        "sqp": {"variant": a["variant"], "conv": a["conv"], "weights": a["sqp_weights"]} if sqp else None,
        "nu": 3, "charge_mode": a["charge_mode"], "charge_times": None, "switch_interval": None,
        "charge_fixed": a["charge_fixed"], "gc_pause_active": a["gc_pause_active"], "lead": 0.0, "stall": [0, 1.0],
        "ref_start": a["ref_start"], "state_est": a["state_est"],
        "state_est_L_px4_s": 0.010 if a["state_est"] == "n2b" else None, "state_est_ticks": s["state_est_ticks"],
        "start": s["start"], "active_s": 40.0, "result": s["result"], "supervisor": s["supervisor"],
        "nmpc": s["nmpc"], "hil": hil_sum,
        "staleness": {"limits_s": {"odom": a["stale_odom"], "acc": a["stale_acc"]}, "ticks": a["stale_ticks"],
                      **s["staleness_counts"]},
        "stress": {"active": False, "down_odom": None, "down_lpos": None, "node_s": 0.0, "solve": None, "up": None,
                   "stream_lead_s": 0.0, "realized_down_odom": None, "realized_down_lpos": None, "realized_up": None,
                   "chain_t_apply_minus_t_meas": LS.chain_summary([r[12] for r in tx if np.isfinite(r[12])])},
        "tick_cpu": LS.chain_summary([r[7] for r in tx]), "tick_wall": LS.chain_summary([r[13] for r in tx]),
        "n2b_wall": LS.chain_summary([r[8] for r in tx if r[8] > 0]),
        "events": s["events"], "active_t0": s["active_t0"], "net_contacts": s["net_contacts"], "gt_off": a["gt_off"],
        "summary_rebuilt": s.get("rebuilt"), "node_error": s.get("error"), "logs": s.get("logs"),
        "writer": s.get("writer"),
        # (go-step4-readiness 3.5) Fast DDS's decode/discovery errors in the node's log: a stray participant (e.g. a
        # Jazzy one on the Humble vehicle domain: the Gid size mismatch) shows here
        "dds_decode_errors": dds_errors(run),
        "clock_topic": "/clock",
        "diag_config": {"label": "go-rtt-diagnostic-session 3.3: the run's timing configuration",
                        "switch_interval_s": None, "time_source": "system" if a["system_time"] else "sim (/clock)",
                        "lean_callbacks": True, "cpuidle_disabled": s.get("cpuidle_disabled"),
                        "cpuidle_usage_delta": s.get("cpuidle_usage_delta"),
                        "server_stamps": bool(len(stg) and np.isfinite(stg[:, 12]).any()),
                        "threads": s.get("threads")},
        "rss": {"label": "node process RSS (kB, /proc/self/statm) entering and leaving active and at the end "
                         "(C++ node: no garbage collector; gc_freeze_count 0)", **s.get("rss_points", {}),
                "end": s.get("rss_end")},
        "stalls": {"label": "largest wall-time gaps between executor callback entries and between stream "
                            "publications, overall and per phase (report, not a gate; go-gc-freeze-hilk-rerun 2)",
                   **{f"{k}_gap": max(v.values(), key=lambda m: m["gap_ms"]) if v else None for k, v in gaps.items()},
                   **{f"{k}_gap_per_phase": v for k, v in gaps.items()},
                   "first_callback_wall": s.get("first_callback_wall"),
                   "gc_full": {"label": "C++ node: no garbage collector", "n": 0, "list": []}},
        "log_columns": {
            "odom": "t_recv_sim t_recv_wall t_px4 t_px4_sample valid x(12)",
            "gt": "t_sim x y z qw qx qy qz (ENU / FLU->ENU)",
            "stream": "t_sim t_wall phase source(0 direct,1 plan,2 hold) p(3) v(3) yaw (arena ENU)",
            "ticks": "k t_tick t_meas charge_solve charge t_apply wall_start wall_end sim_start sim_end "
                     "ready_by_t_apply J infeasible_stage_frac w_min w_max pred_over_tilt pred_max_tilt_deg "
                     "x_meas(12) x_pred(12) u0(4)",
            "status": "t_sim nav_state arming_state failsafe", "fs": "t_sim offboard_lost local_pos_invalid",
            "solves": "k t_apply x_pred(12) u_curr(4) warm(25x4) useq(25x4) xref(25x12) plan_xyz(26x3) J",
            "hil": "k t_apply wall_start wall_end timed_out rtt_s t_compute_s t_hw_s",
            "tickx": "k t_tick t_meas odom_age acc_age stale_acc n2b_attempted cpu_tick_s n2b_wall_s charge_node "
                     "charge_solve charge_up chain(t_apply - t_meas) wall_tick_s",
            "lpos": "t_avail t_px4 t_px4_sample", "timesync": "t_sim t_px4 remote observed_offset "
            "estimated_offset rtt (s)", "uplink": "t_release(PX4 receive) t_setpoint_stamp",
            "mocap": "t_recv_sim t_recv_wall_monotonic t_capture",
            "cbspans": "wall_start wall_end kind cpu_s (executor-thread callbacks; kinds in cbspans.npz 'kinds')",
            "stages": "k m_tick0 n2b_s m_tick1 m_job0 m_sent m_reply m_ready rtt_s t_compute_s t_hw_s m_call "
                      "t_srv_recv t_srv_send (monotonic s; the tick sends the request, the solver thread reads the "
                      "reply)",
            "sqp": "k accepted cold nlp_status sqp_iter qp_status qp_iter t_prep_us t_fb_us t_total_us res_stat "
                   "res_eq cost slack_acc slack_az slack_v a_ratio0 m_reply t_diag_us (NMPC 2027, mode sqp only; "
                   "slacks are dimensionless violations of the normalized constraints; t_prep/t_fb: both RTI phases "
                   "run after the state arrives, so t_fb is the QP feedback solve time, not an RTI feedback delay; "
                   "app/x500/cpp/include/x500/sqp_link.hpp)"}}
    (run / "arena.json").write_text(json.dumps(info, indent=1, default=float))
    return info


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    a = ap.parse_args(argv)
    info = convert(Path(a.run))
    print(json.dumps({"result": info["result"], "nmpc": info["nmpc"], "hil": {k: info["hil"][k] for k in (
        "ticks", "missed_ticks", "timeouts")}}, default=float))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
