#!/usr/bin/env python3
"""Real-link step 4 (props-off bench on TELEM2): the delay table of real_link_plan.md section 2 and the bandwidth table of
section 4, from C++ node --dry runs, per run and pooled (go-step4-readiness 3.4; go-step4-lab 4; go-step4-lab-session
3.2; docs/x500/step4_procedure.md). Label: bench (props off; or, for a test of this tool, a SITL dry run, where UDP
stands in for the serial link, or a session-0 rehearsal, where bench_pub.py stands in for PX4).

Inputs:
  RUN [RUN ...]  the node's run folders (x500_node --dry, after cpp_arena.py): odom/lpos/rx/timesync/stream/stages/hil/
                 tickx/dry/cbspans .npz, raw/counts.csv, raw/threads.csv, arena.json, node_summary.json, io.csv,
                 proc_*.txt (step4_board.sh's board and agent snapshots, when present)
  --ulog-csv D   the session's ULog converted by ulog2csv (in the nmpc-jazzy-px4 image:
                 ulog2csv -m offboard_control_mode,trajectory_setpoint,timesync_status -o D LOG.ulg): the up-link.
                 One directory for all runs (one ULog per session with SDLOG_MODE 1), or one per run.
  --synct 0|1    PX4's UXRCE_DDS_SYNCT (1 on the vehicle: the client maps PX4 stamps to the agent's clock by its
                 timesync offset; 0 in SITL: no mapping)
  --payload-tx/--payload-rx B/s[,B/s...]   PX4's `uxrce_dds_client status` "Payload tx / rx" read by the user in the
                 middle of each run, in the order of the runs (tx = PX4 -> agent = down, rx = up): the measured bandwidth
  --fc NAME      the flight controller: 6c (the X500's: step 4 proper), cube-orange or cube-orange-plus (a link
                 rehearsal; go-cube-orange-rehearsal 3.2, go-cube-orange-plus), sitl. Printed in the label and every report.
  --ulog F.ulg   the session's ULog itself: its ver_hw and ver_sw are read and checked against --fc and the pinned PX4
                 v1.17.0 hash; the tool REFUSES (a "REFUSED: ..." line, exit 1) on a mismatch. Without it the board is printed "unverified".
  --out F        the pooled report (default: step4_eval_pooled.json beside the first run); each run gets
                 RUN/step4_eval.json

The clocks (PX4 v1.17.0 source, Tools/msg/templates/ucdr/msg.h.em and uxrce_dds_client.cpp, checked 2026-12-10):
  down   the client writes timestamp, timestamp_sample + time_offset (time_offset = -estimated_offset with SYNCT 1):
         the node sees them on the agent's clock = UTC = the KV260's CLOCK_REALTIME = the node's --system-time clock.
         down = node receive time - timestamp_sample (also - timestamp: PX4's publication)
  up     an incoming timestamp of 0 is replaced by hrt_absolute_time() at reception; the --dry node sends 0, so a
         ULog sample's timestamp is PX4's receive time. offboard_control_mode (10 Hz in the default profile; only the
         DDS input publishes it) carries the sequence number modulo 16 in four flags that PX4 ignores while position
         is set: matched to the latest send with that residue up to 50 ms after the receive time (primary).
         trajectory_setpoint's yawspeed carries the full number, but PX4's flight-mode manager also publishes that
         topic outside Offboard, so it is a secondary, exact cross-check where present.
         up = (ULog timestamp - estimated_offset [timesync_status, interpolated]) - the node's send time. With SYNCT 0
         no offset is applied. A sign or clock error shows as |up| > 1 s and is reported, not hidden.
         Each run uses the ULog samples inside its own send window (first send - 0.05 s .. last send + 0.3 s): one ULog
         spans the session's three runs. Matched share = matched / the window's samples with position set; below 95 %
         the run's up-link is reported and left out of the pooled p99 (go-step4-lab 4.2).
Gates (go-step4-lab 4.4): step4_check.check()'s own verdicts, unchanged (ready p99 <= 42 ms, late <= 1 %, fewer than 3
  consecutive, d_node p99 <= 12 ms, the largest callback <= 20 ms, the timer gaps <= 60 / 100 ms), fixed-hover ticks
  included and labelled.
Charge (go-step4-lab 4.5, descriptive only, never applied): ceil(max over the runs of the ready p99 + 3 ms) + the pooled
  up-link p99 (or the 4 ms T_HOST_PX4 placeholder, labelled, without a ULog), against the 46 ms in force.
Bandwidth: per topic the measured rate (raw/counts.csv) x the CDR size (rclpy serialize_message, px4_msgs 2.0.1,
  measured 2026-12-10) + 20 B of XRCE and serial framing (section 4's assumption) = the estimate; the user's PX4 payload
  figures, if given, are the measurement (payload only: framing not included).
Stop criterion (go-step4-readiness 3): every row of the pooled section 2 table has a p99 (n >= 100), and the bandwidth
  of every run is within the section 4 estimates (down <= 24 kB/s x 1.25, up <= 6.1 kB/s x 1.25 without mocap) and
  below half the link. Without a ULog the up-link row is empty: NOT MET for the up-link.

    python3 analyze_step4.py RUN [RUN ...] [--ulog-csv DIR [DIR ...]] [--synct 1] [--payload-tx B/s,...]
                             [--payload-rx B/s,...] [--out F]
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import math
from pathlib import Path
import struct
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent / "sitl"))
import step4_check as C  # noqa: E402

CDR = {"vehicle_odometry": 120, "vehicle_local_position": 220, "vehicle_status": 84, "failsafe_flags": 96,
       "vehicle_land_detected": 24, "timesync_status": 48, "trajectory_setpoint": 68, "offboard_control_mode": 20,
       "vehicle_command": 60}
FRAMING = 20
LINK_BPS = 92160                       # 921 600 baud 8N1, per direction
EST = {"down": 24000.0, "up": 6100.0}  # section 4 (no mocap on the link)
CHARGE_MS = 42.0                       # the gates' charge (solve part); in force: 42 + T_HOST_PX4 4 = 46 ms
T_HOST_PX4_MS = 4.0
MATCH_MIN = 0.95
GATE_NAMES = ("ready p99 (logged ticks + unsolved)", "late (logged ticks + unsolved)", "consecutive late",
              "d_node p99", "largest callback wall time", "stream timer: largest gap", "tick timer: largest gap")
UP = "up: node send -> PX4 receive"
# go-cube-orange-rehearsal 4.2: the board's identity from the ULog (logger.cpp: ver_hw = px4_board_name(), the build
# target upper-cased with "-" -> "_"; ver_sw = the git hash of the build)
FC = {"6c": ("PX4_FMU_V6C", "Pixhawk 6C"), "cube-orange": ("CUBEPILOT_CUBEORANGE", "CubePilot Cube Orange"),
      "cube-orange-plus": ("CUBEPILOT_CUBEORANGEPLUS", "CubePilot Cube Orange+"),   # board ID 1063 (go-cube-orange-plus)
      "sitl": ("PX4_SITL", "PX4 SITL")}
REHEARSAL_FC = {"cube-orange", "cube-orange-plus"}   # link rehearsals: an expectation for the 6C only, never step 4
PX4_SW = "d6f12ad1c4f70ad3230afd7d86e971421e02fef4"   # v1.17.0, the local tree (~/nmpc_sim/px4/PX4-Autopilot)
NOT_CORE = ("down: vehicle_status", "down: failsafe", "down: timesync_status")


def st(x, scale=1e3) -> dict:
    x = np.asarray(x, float)
    x = x[np.isfinite(x)]
    if not x.size:
        return {"n": 0}
    return {"n": int(x.size), "median_ms": scale * float(np.median(x)), "p95_ms": scale * float(np.percentile(x, 95)),
            "p99_ms": scale * float(np.percentile(x, 99)), "max_ms": scale * float(x.max())}


def load(run: Path, name: str) -> np.ndarray:
    p = run / f"{name}.npz"
    return np.load(p)["a"] if p.exists() else np.zeros((0, 1))


def ulog_csv(d: Path, topic: str) -> dict | None:
    f = sorted(glob.glob(str(d / f"*_{topic}_0.csv")))
    if not f:
        return None
    with open(f[0]) as fh:
        rows = list(csv.DictReader(fh))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]} if rows else None


def uplink(run: Path, d: Path, synct: int) -> tuple[dict, np.ndarray]:
    """PX4's receive time of the node's dry-mode sends, from the ULog: (the report, the up-link samples in s).
    Primary: offboard_control_mode, whose flags velocity, acceleration, attitude and body_rate carry the sequence number
    modulo 16: each sample in this run's window with position set is matched to the latest send with that residue up to
    50 ms after the receive time (unambiguous for an up-link between -50 and +270 ms). Secondary: trajectory_setpoint
    samples whose yawspeed is a sequence number of this run (exact)."""
    stream = load(run, "stream")
    if stream.ndim != 2 or not len(stream):
        return {"n": 0, "note": "no stream log"}, np.zeros(0)
    send = stream[:, 0]                                   # dry: the i-th send carries sequence number i + 1
    lo, hi = send[0] - 0.05, send[-1] + 0.3               # this run's window (one ULog spans the session)
    ts = ulog_csv(d, "timesync_status")
    have_ts = bool(synct and ts is not None and "estimated_offset" in ts)

    def to_node(t_us):                                    # PX4 receive time (hrt) -> the node's clock
        off = np.interp(t_us, ts["timestamp"], ts["estimated_offset"]) if have_ts else np.zeros_like(t_us)
        return (t_us - off) * 1e-6

    out = {"sent": int(len(send)), "synct": synct, "timesync_in_ulog": have_ts}
    up = np.zeros(0)
    ocm = ulog_csv(d, "offboard_control_mode")
    if ocm is not None and "body_rate" in ocm:
        t_all = to_node(ocm["timestamp"])
        win = (t_all >= lo) & (t_all <= hi)
        m = win & (ocm["position"] == 1)
        code = (ocm["velocity"] + 2 * ocm["acceleration"] + 4 * ocm["attitude"] + 8 * ocm["body_rate"])[m].astype(int)
        seq = np.arange(1, len(send) + 1)
        ups = []
        for c, t in zip(code, t_all[m]):
            cand = np.nonzero((seq % 16 == c) & (send <= t + 0.05))[0]
            if len(cand):
                ups.append(t - send[cand[-1]])
        up = np.array(ups)
        share = len(up) / int(win.sum()) if win.sum() else 0.0
        out.update(st(up))
        out["min_ms"] = 1e3 * float(up.min()) if len(up) else None
        out.update({"matched": int(len(up)), "samples_in_window": int(win.sum()),
                    "samples_position_clear": int((win & (ocm["position"] != 1)).sum()),
                    "matched_share": share, "below_95": share < MATCH_MIN,
                    "method": "offboard_control_mode, sequence modulo 16 in the flags (primary)"})
    else:
        out.update({"n": 0, "note": "no offboard_control_mode in the ULog CSVs"})
    tsp = ulog_csv(d, "trajectory_setpoint")
    if tsp is not None and "yawspeed" in tsp:
        q, tq = tsp["yawspeed"], to_node(tsp["timestamp"])
        inw = (tq >= lo) & (tq <= hi)
        ok = inw & np.isfinite(q) & (q >= 1) & (q <= len(send)) & (np.abs(q - np.round(q)) < 1e-6)
        up2 = tq[ok] - send[np.round(q[ok]).astype(int) - 1]
        out["exact (trajectory_setpoint yawspeed)"] = {**st(up2), "matched": int(ok.sum()), "samples": int(inw.sum())}
    out["sign_or_clock_error"] = bool(out.get("n", 0) and abs(out.get("median_ms", 0.0)) > 1000.0)
    out["note"] = ("PX4 replaces a 0 timestamp by its receive time (hrt); mapped to the node's clock by "
                   "timesync_status.estimated_offset when SYNCT = 1 (none in SITL, where both clocks are sim time)")
    return out, up


def ulog_info(path: Path) -> dict:
    """The ULog's information messages ('I') of its definitions section (ver_hw, ver_sw, sys_name, ...), read without
    pyulog: the 16-byte header, then messages of (uint16 size, uint8 type, payload) up to the first 'A'."""
    out = {}
    with open(path, "rb") as f:
        if f.read(16)[:7] != b"ULog\x01\x12\x35":
            raise ValueError(f"{path}: not a ULog file")
        while True:
            hdr = f.read(3)
            if len(hdr) < 3:
                break
            size, typ = struct.unpack("<HB", hdr)
            body = f.read(size)
            if typ == ord("A"):
                break
            if typ == ord("I") and body:
                kl = body[0]
                ftype, _, name = body[1:1 + kl].decode("ascii", "replace").partition(" ")
                val = body[1 + kl:]
                if ftype.startswith("char"):
                    out[name] = val.decode("ascii", "replace").rstrip("\x00")
                elif ftype in ("uint32_t", "int32_t") and len(val) >= 4:
                    out[name] = struct.unpack("<I" if ftype[0] == "u" else "<i", val[:4])[0]
    return out


def board_identity(fc: str | None, ulog: Path | None) -> dict:
    """--fc checked against the ULog's ver_hw and ver_sw (go-cube-orange-rehearsal 4.2). Raises SystemExit("REFUSED: ...") on a
    mismatch (exit 1); without a ULog the board is "unverified"."""
    out = {"fc": fc, "name": FC[fc][1] if fc else "not named", "verified": False}
    if ulog is None:
        out["note"] = "board unverified (no --ulog)"
        return out
    info = ulog_info(ulog)
    out.update({"ver_hw": info.get("ver_hw"), "ver_sw": info.get("ver_sw"), "ulog": str(ulog)})
    if fc is None:
        raise SystemExit(f"REFUSED: --ulog given without --fc (the ULog says ver_hw {info.get('ver_hw')})")
    if info.get("ver_hw") != FC[fc][0]:
        raise SystemExit(f"REFUSED: --fc {fc} expects ver_hw {FC[fc][0]}, the ULog says {info.get('ver_hw')}")
    if info.get("ver_sw") != PX4_SW:
        raise SystemExit(f"REFUSED: the ULog's ver_sw {info.get('ver_sw')} is not the pinned PX4 v1.17.0 {PX4_SW}")
    out["verified"] = True
    return out


def counts_rates(run: Path) -> dict:
    f = run / "raw" / "counts.csv"
    if not f.exists():
        return {}
    with open(f) as fh:
        rows = list(csv.reader(fh))
    hdr, data = rows[0], np.array([[float(x) for x in r] for r in rows[1:]])
    if len(data) < 3:
        return {}
    a, b = data[1], data[-2]                              # whole seconds inside the run
    dt = b[0] - a[0]
    out = {}
    for i, h in enumerate(hdr[1:], start=1):
        topic = h.split("/")[-1].split(" ")[-1]
        topic = topic[:-3] if topic.endswith(("_v1", "_v2", "_v3")) else topic
        out[h] = {"topic": topic, "rate_hz": float((b[i] - a[i]) / dt) if dt > 0 else float("nan")}
    return out


def threads_cpu(run: Path) -> dict:
    """The node's threads over the run (raw/threads.csv): CPU % of one core, by thread name."""
    f = run / "raw" / "threads.csv"
    if not f.exists():
        return {}
    first, last = {}, {}
    for r in csv.DictReader(open(f)):
        k = (r["tid"], r["name"])
        first.setdefault(k, r)
        last[k] = r
    out = {}
    for k in last:
        a, b = first[k], last[k]
        dt = float(b["t_mono"]) - float(a["t_mono"])
        if dt <= 0:
            continue
        ticks = (int(b["utime_ticks"]) + int(b["stime_ticks"])) - (int(a["utime_ticks"]) + int(a["stime_ticks"]))
        name = k[1]
        out[name] = out.get(name, 0.0) + 100.0 * ticks / float(a["clk_tck"]) / dt
    return {k: round(v, 2) for k, v in sorted(out.items(), key=lambda kv: -kv[1])}


def proc_snapshots(run: Path) -> dict:
    """step4_board.sh's board and agent snapshots (proc_before.txt, proc_after.txt; step4_proc_snapshot): the board's
    CPU use and the agent's CPU % and RSS over the run. Absent in older archives."""
    snap = {}
    for tag in ("before", "after"):
        f = run / f"proc_{tag}.txt"
        if not f.exists():
            return {}
        d = {}
        for ln in f.read_text().splitlines():
            k, _, v = ln.partition(" ")
            d[k] = v.split()
        snap[tag] = d
    a, b = snap["before"], snap["after"]
    out = {}
    try:
        dt = float(b["uptime"][0]) - float(a["uptime"][0])
        ca, cb = [int(x) for x in a["cpu"][:8]], [int(x) for x in b["cpu"][:8]]   # (guest is inside user)
        tot, idle = sum(cb) - sum(ca), (cb[3] + cb[4]) - (ca[3] + ca[4])
        out["board_cpu_busy_pct"] = round(100.0 * (tot - idle) / tot, 1) if tot > 0 else None
        out["board_loadavg_1min_after"] = float(b["loadavg"][0])
        out["board_memavailable_kb"] = {"before": int(a["memavailable_kb"][0]), "after": int(b["memavailable_kb"][0])}
        if "agent_stat" in a and "agent_stat" in b and a["agent_pid"] == b["agent_pid"]:
            hz = float(b["clk_tck"][0])
            ua = int(a["agent_stat"][11]) + int(a["agent_stat"][12])   # utime, stime (fields 14, 15 of /proc/PID/stat
            ub = int(b["agent_stat"][11]) + int(b["agent_stat"][12])   #  after the pid and comm)
            out["agent_cpu_pct_of_one_core"] = round(100.0 * (ub - ua) / hz / dt, 2) if dt > 0 else None
            out["agent_rss_kb"] = {"before": int(a["agent_rss_kb"][0]), "after": int(b["agent_rss_kb"][0])}
        else:
            out["agent"] = "no agent process recorded (or it restarted during the run)"
    except (KeyError, IndexError, ValueError) as e:
        out["error"] = f"unreadable snapshot: {e}"
    return out


def analyze_run(run: Path, ulog: Path | None, synct: int, ptx, prx, sysid: int,
                board: dict | None = None) -> tuple[dict, dict]:
    """One run: (the report, the raw samples in s per table row, for pooling)."""
    info = json.loads((run / "arena.json").read_text())
    summ = json.loads((run / "node_summary.json").read_text()) if (run / "node_summary.json").exists() else {}
    od, lp, rx, tsy = load(run, "odom"), load(run, "lpos"), load(run, "rx"), load(run, "timesync")
    stg, hil, tx, dry = load(run, "stages"), load(run, "hil"), load(run, "tickx"), load(run, "dry")
    raw = {}
    if od.ndim == 2 and len(od):
        raw["down: odometry timestamp_sample -> node receive"] = od[:, 0] - od[:, 3]
        raw["down: odometry timestamp (PX4 publication) -> node receive"] = od[:, 0] - od[:, 2]
    if lp.ndim == 2 and len(lp):
        raw["down: local position timestamp_sample -> node receive"] = lp[:, 0] - lp[:, 2]
    if rx.ndim == 2 and len(rx):
        for tid, name in ((1, "vehicle_status"), (3, "failsafe_flags"), (4, "timesync_status")):
            m = (rx[:, 2] == tid) & (rx[:, 3] > 0)
            raw[f"down: {name} timestamp -> node receive"] = rx[m, 0] - rx[m, 3]
    timesync = {"note": "no timesync_status received"}
    if tsy.ndim == 2 and len(tsy):
        raw["timesync RTT (PX4's)"] = tsy[:, 5]
        t, off = tsy[:, 0], tsy[:, 4]
        drift = float(np.polyfit(t - t[0], off, 1)[0]) * 1e6 if len(t) > 10 and np.ptp(t) > 0 else float("nan")
        timesync = {"estimated_offset_drift_ppm": drift, "estimated_offset_span_ms": 1e3 * float(np.ptp(off))}
    if tx.ndim == 2 and len(tx):
        raw["odometry age at the tick start"] = tx[:, 3]
        raw["ax/ay age at the tick start"] = tx[:, 4]
    if stg.ndim == 2 and len(stg):
        m0, snt, rep, rdy, rtt, comp = stg[:, 1], stg[:, 5], stg[:, 6], stg[:, 7], stg[:, 8], stg[:, 9]
        raw["node work (d_node)"] = (snt - m0) + (rdy - rep)
        raw["solve: round trip to the server"] = rtt
        raw["solve: server compute"] = comp
        raw["solve: transport (round trip - server compute)"] = rtt - comp
        raw["setpoint ready after the tick start"] = rdy - m0
    if hil.ndim == 2 and len(hil):
        raw["solve: PL run"] = hil[:, 7]
        raw["solve: server overhead (compute - PL)"] = hil[:, 6] - hil[:, 7]
    up_rep, up_est = {"n": 0, "note": "no --ulog-csv"}, None
    if ulog is not None:
        up_rep, up = uplink(run, ulog, synct)
        raw[UP] = up
    if up_rep.get("n", 0) == 0 and UP not in raw:
        raw[UP] = np.zeros(0)
    if up_rep.get("n", 0) == 0 and tsy.ndim == 2 and len(tsy) and od.ndim == 2 and len(od):
        # no ULog (SDLOG_MODE 0): an estimate, never a measurement, and not counted by the stop criterion
        up_est = st(tsy[:, 5] - float(np.median(od[:, 0] - od[:, 3])))
        up_est["note"] = ("ESTIMATE: PX4's timesync RTT per sample minus the median odometry down-link; the RTT is the "
                          "client <-> agent round trip, so this excludes the agent -> node leg")
    table = {k: st(v) for k, v in raw.items()}
    table[UP] = {**up_rep, **{k: v for k, v in st(raw[UP]).items()}} if ulog is not None else up_rep
    nm, hc = summ.get("nmpc") or {}, summ.get("hil_counts") or {}
    ticks = {"ticks": nm.get("ticks"), "missed (counters)": hc.get("missed_ticks"), "timeouts": hc.get("timeouts"),
             "ticks_outside_phase": nm.get("ticks_outside_phase"),
             "fixed-hover ticks (no valid state; labelled, included in the gates)":
                 int(np.sum(dry[:, 2] == 1)) if dry.ndim == 2 and dry.shape[1] > 2 else None,
             "of": int(len(dry)) if dry.ndim == 2 else None}
    verdicts = C.check(run, "run", 0, sysid, CHARGE_MS)
    gates = {name: {"verdict": v, "detail": d} for v, name, d in verdicts if name in GATE_NAMES}
    for name in GATE_NAMES:
        gates.setdefault(name, {"verdict": "FAIL", "detail": "not computed (input missing)"})
    rdy_all = raw.get("setpoint ready after the tick start", np.zeros(0))
    unsolved = max(0, int(nm.get("ticks") or 0) - len(stg) - int(((summ.get("logs") or {}).get("stages") or {})
                                                                  .get("dropped_rows", 0))) if len(stg) else None
    rates = counts_rates(run)
    bw, per_topic = {"down": 0.0, "up": 0.0}, {}
    for h_, r in rates.items():
        topic = r["topic"]
        if topic not in CDR:
            continue
        d = "up" if h_.startswith("out ") else "down"
        bps = r["rate_hz"] * (CDR[topic] + FRAMING)
        per_topic[topic] = {"dir": d, "rate_hz": r["rate_hz"], "bytes_per_msg_est": CDR[topic] + FRAMING, "B_s_est": bps}
        bw[d] += bps
    meas = {"down": ptx, "up": prx}
    lim = {d: min(1.25 * EST[d], 0.5 * LINK_BPS) for d in ("down", "up")}
    bw_ok = all((meas[d] if meas[d] is not None else bw[d]) <= lim[d] for d in ("down", "up"))
    w = summ.get("writer") or {}
    board = board or board_identity(None, None)
    rep = {"label": label(info, run, board), "board_identity": board, "run": str(run), "node": info.get("node"), "result": info.get("result"),
           "delay_table": table, "up_estimate_without_ulog": up_est, "timesync": timesync, "ticks": ticks,
           "gates": gates, "gates_pass": all(g["verdict"] == "PASS" for g in gates.values()),
           "ready_p99_ms_logged": float(1e3 * np.percentile(rdy_all, 99)) if len(rdy_all) else None,
           "unsolved_ticks": unsolved,
           "bandwidth": {"per_topic_est": per_topic, "estimate_B_s": bw, "measured_payload_B_s": meas,
                         "limit_B_s": lim, "section4_estimate_B_s": EST, "link_B_s": LINK_BPS, "within": bw_ok},
           "board": {"node_threads_cpu_pct_of_one_core": threads_cpu(run), "node_memory": summ.get("memory"),
                     **proc_snapshots(run)},
           "writer": {"max_flush_ms": w.get("max_flush_ms"), "step_max_ms": w.get("step_max_ms"),
                      "write_errors": w.get("write_errors")},
           "io_max": C.io_maxima(run)}
    (run / "step4_eval.json").write_text(json.dumps(rep, indent=1, default=float))
    return rep, raw


def label(info: dict, run: Path, board: dict | None = None) -> str:
    src = str((info.get("diag_config") or {}).get("time_source"))
    board = board or {"fc": None, "name": "not named", "verified": False}
    kind = ("SITL dry run: a test of the tool" if "sim" in src else
            "session-0 rehearsal: bench_pub.py stands in for PX4 (a test of the tool, not a link measurement)"
            if (run / "bench_pub.json").exists() else
            f"bench, props off, {board['name']} under PX4 v1.17.0: a link rehearsal (not the X500's step 4)"
            if board["fc"] in REHEARSAL_FC else "bench")
    return (f"real-link step 4 (props-off bench) analysis; {kind}; board: {board['name']} "
            f"({'verified from the ULog' if board['verified'] else 'unverified'})")


def per_run_list(s: str | None, n: int, name: str) -> list:
    if s is None:
        return [None] * n
    v = [float(x) for x in s.split(",")]
    if len(v) != n:
        raise SystemExit(f"{name}: {len(v)} values for {n} runs")
    return v


def print_table(title: str, table: dict) -> None:
    print(title)
    print("| interval | n | median ms | p95 ms | p99 ms | max ms |\n|---|---|---|---|---|---|")
    for k, v in table.items():
        print(f"| {k} | {v.get('n', 0)} | " + " | ".join(f"{v[c]:.2f}" if c in v else "-"
                                                          for c in ("median_ms", "p95_ms", "p99_ms", "max_ms")) + " |")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--ulog-csv", nargs="+", default=None)
    ap.add_argument("--synct", type=int, default=1, choices=(0, 1))
    ap.add_argument("--payload-tx", default=None, help="B/s per run, comma-separated: PX4 -> agent (down)")
    ap.add_argument("--payload-rx", default=None, help="B/s per run, comma-separated: agent -> PX4 (up)")
    ap.add_argument("--sysid", type=int, default=2)
    ap.add_argument("--fc", choices=sorted(FC), default=None, help="the flight controller (label; checked against --ulog)")
    ap.add_argument("--ulog", default=None, help="the session's .ulg: ver_hw / ver_sw checked against --fc")
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    runs = [Path(r) for r in a.runs]
    if a.ulog_csv is None:
        ulogs = [None] * len(runs)
    elif len(a.ulog_csv) == 1:
        ulogs = [Path(a.ulog_csv[0])] * len(runs)
    elif len(a.ulog_csv) == len(runs):
        ulogs = [Path(u) for u in a.ulog_csv]
    else:
        raise SystemExit(f"--ulog-csv: {len(a.ulog_csv)} directories for {len(runs)} runs (give 1 or one per run)")
    board = board_identity(a.fc, Path(a.ulog) if a.ulog else None)
    print(f"board: {board}")
    ptx, prx = per_run_list(a.payload_tx, len(runs), "--payload-tx"), per_run_list(a.payload_rx, len(runs), "--payload-rx")
    reps, raws = [], []
    for r, u, t_, x_ in zip(runs, ulogs, ptx, prx):
        rep, raw = analyze_run(r, u, a.synct, t_, x_, a.sysid, board)
        reps.append(rep)
        raws.append(raw)
        print_table(f"\n== {rep['label']}: {r}", rep["delay_table"])
        upr = rep["delay_table"][UP]
        if "matched_share" in upr:
            print(f"up-link match: {upr['matched']} of {upr['samples_in_window']} samples in the run's window "
                  f"({100 * upr['matched_share']:.1f} %{', BELOW 95 %: left out of the pooled p99' if upr['below_95'] else ''})"
                  f"; yawspeed cross-check: {upr.get('exact (trajectory_setpoint yawspeed)', {}).get('matched', 0)} exact")
        if rep["up_estimate_without_ulog"] is not None:
            print(f"up-link ESTIMATE (no ULog; not a measurement): {rep['up_estimate_without_ulog']}")
        print(f"ticks {rep['ticks']}; timesync {rep['timesync']}")
        for name, g in rep["gates"].items():
            print(f"    {g['verdict']} {name}: {g['detail']}")
        b = rep["bandwidth"]
        print(f"bandwidth B/s: estimate down {b['estimate_B_s']['down']:.0f}, up {b['estimate_B_s']['up']:.0f}; "
              f"measured {b['measured_payload_B_s']}; within section 4: {b['within']}")
        print(f"board {rep['board']}; writer {rep['writer']}; io {rep['io_max']}")
    # ---- pooled (the up-link of a run below 95 % matched is left out)
    pooled_raw = {}
    for rep, raw in zip(reps, raws):
        excl = rep["delay_table"][UP].get("below_95", False)
        for k, v in raw.items():
            if k == UP and excl:
                continue
            pooled_raw.setdefault(k, []).append(np.asarray(v, float))
    pooled = {k: st(np.concatenate(v)) for k, v in pooled_raw.items()}
    have_ulog = any(u is not None for u in ulogs) and pooled.get(UP, {}).get("n", 0) > 0
    core = [k for k in pooled if not k.startswith(NOT_CORE)]
    filled = {k: pooled[k].get("n", 0) >= 100 for k in core}
    bw_ok = all(r["bandwidth"]["within"] for r in reps)
    p99s = [r["ready_p99_ms_logged"] for r in reps if r["ready_p99_ms_logged"] is not None]
    solve_part = math.ceil(max(p99s) + 3.0) if p99s else None
    up_p99 = pooled[UP]["p99_ms"] if have_ulog else None
    charge = {"solve_part_ms": solve_part,
              "up_link_part_ms": up_p99 if have_ulog else T_HOST_PX4_MS,
              "up_link_source": "the pooled measured up-link p99" if have_ulog else
                                "the 4 ms T_HOST_PX4 placeholder (no ULog: not measured)",
              "unsolved_ticks": [r["unsolved_ticks"] for r in reps],
              "in_force_ms": CHARGE_MS + T_HOST_PX4_MS,
              "note": "descriptive (go-step4-lab 4.5): ceil(max ready p99 over the runs + 3 ms) + the up-link part; "
                      "the charge is not changed by step 4 (plan step 10 re-derives it from flight logs)"}
    charge["recomputed_ms"] = round(solve_part + charge["up_link_part_ms"], 2) if solve_part is not None else None
    res = {"label": reps[0]["label"] + " (pooled)", "runs": [str(r) for r in runs], "pooled_delay_table": pooled,
           "up_link_runs_left_out": [r["run"] for r in reps if r["delay_table"][UP].get("below_95")],
           "gates_per_run": {r["run"]: r["gates_pass"] for r in reps}, "charge": charge,
           "bandwidth_per_run": {r["run"]: r["bandwidth"] for r in reps},
           "stop_criterion": {"rows_with_p99": filled, "table_filled": all(filled.values()),
                              "bandwidth_within_section4": bw_ok, "pass": bool(all(filled.values()) and bw_ok)},
           "board_identity": board}
    if board["fc"] not in (None, "6c"):    # go-cube-orange-rehearsal 3.2: only the X500's 6C can meet step 4's stop criterion
        res["stop_criterion"]["verdict"] = ("rehearsal: not applicable to the X500" if board["fc"] in REHEARSAL_FC
                                            else f"not the X500's controller ({board['name']}): not applicable")
    out = Path(a.out) if a.out else runs[0].parent / "step4_eval_pooled.json"
    out.write_text(json.dumps(res, indent=1, default=float))
    print_table(f"\n== pooled over {len(runs)} run(s)" + (f"; up-link without {res['up_link_runs_left_out']}"
                                                          if res["up_link_runs_left_out"] else ""), pooled)
    print(f"gates per run: {res['gates_per_run']}")
    print(f"charge (descriptive, not applied): {charge['recomputed_ms']} ms = solve part {solve_part} + up-link "
          f"{charge['up_link_part_ms']:.2f} ({charge['up_link_source']}); in force {charge['in_force_ms']:g} ms")
    if "verdict" in res["stop_criterion"]:
        print(f"STOP CRITERION: {res['stop_criterion']['verdict']} (computed as for step 4: table filled "
              f"{res['stop_criterion']['table_filled']}, bandwidth within section 4 {bw_ok})")
        print(f"report: {out}")
        return 0
    print(f"STOP CRITERION {'MET' if res['stop_criterion']['pass'] else 'NOT MET'}: table filled "
          f"{res['stop_criterion']['table_filled']}"
          + ("" if res["stop_criterion"]["table_filled"] else
             f" (empty or n < 100: {[k for k, v in filled.items() if not v]})")
          + f", bandwidth within section 4 {bw_ok}")
    print(f"report: {out}")
    return 0 if res["stop_criterion"]["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
