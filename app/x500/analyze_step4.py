#!/usr/bin/env python3
"""Real-link step 4 (props-off bench on TELEM2): the delay table of real_link_plan.md section 2 and the bandwidth table of
section 4, from a C++ node --dry run (go-step4-readiness 3.4; docs/x500/step4_procedure.md). Label: bench (props off;
or, for a test of this tool, a SITL dry run, where UDP stands in for the serial link).

Inputs:
  RUN            the node's run folder (x500_node --dry, after cpp_arena.py): odom/lpos/rx/timesync/stream/stages/hil/
                 tickx/dry .npz, raw/counts.csv, arena.json
  --ulog-csv D   the ULog of the session converted by ulog2csv (in the nmpc-jazzy-px4 image:
                 ulog2csv -m offboard_control_mode,trajectory_setpoint,timesync_status -o D LOG.ulg): the up-link
  --synct 0|1    PX4's UXRCE_DDS_SYNCT (1 on the vehicle: the client maps PX4 stamps to the agent's clock by its
                 timesync offset; 0 in SITL: no mapping)
  --payload-tx/--payload-rx B/s   PX4's `uxrce_dds_client status` "Payload tx / rx" read by the user during the run
                 (tx = PX4 -> agent = down, rx = up): the measured bandwidth

The clocks (PX4 v1.17.0 source, Tools/msg/templates/ucdr/msg.h.em and uxrce_dds_client.cpp, checked 2026-12-10):
  down   the client writes timestamp, timestamp_sample + time_offset (time_offset = -estimated_offset with SYNCT 1):
         the node sees them on the agent's clock = UTC = the KV260's CLOCK_REALTIME = the node's --system-time clock.
         down = node receive time - timestamp_sample (also - timestamp: PX4's publication)
  up     an incoming timestamp of 0 is replaced by hrt_absolute_time() at reception; the --dry node sends 0, so a
         ULog sample's timestamp is PX4's receive time. offboard_control_mode (10 Hz in the default profile; only the
         DDS input publishes it) carries the sequence number modulo 16 in four flags that PX4 ignores while position
         is set: matched to the latest send with that residue (primary). trajectory_setpoint's yawspeed carries the
         full number, but PX4's flight-mode manager also publishes that topic outside Offboard (the SITL dry run
         2026-12-10: 0 of 614 samples were the node's), so it is a secondary, exact match when present.
         up = (ULog timestamp - estimated_offset [timesync_status, interpolated]) - the node's send time. With SYNCT 0
         no offset is applied. A sign or clock error shows as |up| > 1 s and is reported, not hidden.
Bandwidth: per topic the measured rate (raw/counts.csv) x the CDR size (rclpy serialize_message, px4_msgs 2.0.1,
measured 2026-12-10) + 20 B of XRCE and serial framing (section 4's assumption) = the estimate; the user's PX4 payload
figures, if given, are the measurement (payload only: framing not included).
Stop criterion (go-step4-readiness 3): every row of the section 2 table has a p99 (n >= 100), and the bandwidth is
within the section 4 estimates (down <= 24 kB/s x 1.25, up <= 6.1 kB/s x 1.25 without mocap) and below half the link.
Writes RUN/step4_eval.json.

    python3 analyze_step4.py RUN [--ulog-csv DIR] [--synct 1] [--payload-tx B/s --payload-rx B/s]
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
from pathlib import Path
import sys

import numpy as np

CDR = {"vehicle_odometry": 120, "vehicle_local_position": 220, "vehicle_status": 84, "failsafe_flags": 96,
       "vehicle_land_detected": 24, "timesync_status": 48, "trajectory_setpoint": 68, "offboard_control_mode": 20,
       "vehicle_command": 60}
FRAMING = 20
LINK_BPS = 92160                       # 921 600 baud 8N1, per direction
EST = {"down": 24000.0, "up": 6100.0}  # section 4 (no mocap on the link)


def st(x, scale=1e3) -> dict:
    x = np.asarray(x, float)
    x = x[np.isfinite(x)]
    if not x.size:
        return {"n": 0}
    return {"n": int(x.size), "median_ms": scale * float(np.median(x)), "p99_ms": scale * float(np.percentile(x, 99)),
            "max_ms": scale * float(x.max())}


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


def uplink(run: Path, d: Path, synct: int) -> dict:
    """PX4's receive time of the node's dry-mode sends, from the ULog. Primary: offboard_control_mode (logged at 10 Hz
    by the default profile; only the DDS input publishes it), whose flags velocity, acceleration, attitude and body_rate
    carry the sequence number modulo 16: each sample is matched to the latest send with that residue up to 50 ms after
    the receive time (unambiguous for an up-link delay between -50 and +270 ms; the 50 ms covers a timesync error).
    Secondary: trajectory_setpoint samples whose yawspeed is a sequence number (exact), only where PX4's flight-mode
    manager, which also publishes that topic outside Offboard, did not overwrite it before the logger's sample."""
    stream = load(run, "stream")
    if stream.ndim != 2 or not len(stream):
        return {"n": 0, "note": "no stream log"}
    send = stream[:, 0]                                   # dry: the i-th send carries sequence number i + 1
    ts = ulog_csv(d, "timesync_status")
    have_ts = synct and ts is not None and "estimated_offset" in ts

    def to_node(t_us):                                    # PX4 receive time (hrt) -> the node's clock
        off = np.interp(t_us, ts["timestamp"], ts["estimated_offset"]) if have_ts else np.zeros_like(t_us)
        return (t_us - off) * 1e-6

    out = {"sent": int(len(send)), "synct": synct, "timesync_in_ulog": bool(have_ts)}
    ocm = ulog_csv(d, "offboard_control_mode")
    if ocm is not None and "body_rate" in ocm:
        m = ocm["position"] == 1
        code = (ocm["velocity"] + 2 * ocm["acceleration"] + 4 * ocm["attitude"] + 8 * ocm["body_rate"])[m].astype(int)
        t_rx = to_node(ocm["timestamp"][m])
        seq = np.arange(1, len(send) + 1)
        up = []
        for c, t in zip(code, t_rx):
            cand = np.nonzero((seq % 16 == c) & (send <= t + 0.05))[0]
            if len(cand):
                up.append(t - send[cand[-1]])
        up = np.array(up)
        out.update(st(up))
        out["min_ms"] = 1e3 * float(up.min()) if len(up) else None
        out.update({"matched": int(len(up)), "samples": int(m.sum()), "method": "offboard_control_mode, sequence "
                    "modulo 16 in the flags (primary)"})
    else:
        out.update({"n": 0, "note": "no offboard_control_mode in the ULog CSVs"})
    tsp = ulog_csv(d, "trajectory_setpoint")
    if tsp is not None and "yawspeed" in tsp:
        q = tsp["yawspeed"]
        ok = np.isfinite(q) & (q >= 1) & (q <= len(send)) & (np.abs(q - np.round(q)) < 1e-6)
        up2 = to_node(tsp["timestamp"][ok]) - send[np.round(q[ok]).astype(int) - 1]
        out["exact (trajectory_setpoint yawspeed)"] = {**st(up2), "matched": int(ok.sum()), "samples": int(len(q))}
    out["sign_or_clock_error"] = bool(out.get("n", 0) and abs(out.get("median_ms", 0.0)) > 1000.0)
    out["note"] = ("PX4 replaces a 0 timestamp by its receive time (hrt); mapped to the node's clock by "
                   "timesync_status.estimated_offset when SYNCT = 1 (none in SITL, where both clocks are sim time)")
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


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    ap.add_argument("--ulog-csv", default=None)
    ap.add_argument("--synct", type=int, default=1, choices=(0, 1))
    ap.add_argument("--payload-tx", type=float, default=None, help="B/s, PX4 -> agent (down), from the PX4 shell")
    ap.add_argument("--payload-rx", type=float, default=None, help="B/s, agent -> PX4 (up), from the PX4 shell")
    a = ap.parse_args(argv)
    run = Path(a.run)
    info = json.loads((run / "arena.json").read_text())
    od, lp, rx, tsy = load(run, "odom"), load(run, "lpos"), load(run, "rx"), load(run, "timesync")
    stg, hil, tx, dry = load(run, "stages"), load(run, "hil"), load(run, "tickx"), load(run, "dry")
    table = {}
    if od.ndim == 2 and len(od):
        table["down: odometry timestamp_sample -> node receive"] = st(od[:, 0] - od[:, 3])
        table["down: odometry timestamp (PX4 publication) -> node receive"] = st(od[:, 0] - od[:, 2])
    if lp.ndim == 2 and len(lp):
        table["down: local position timestamp_sample -> node receive"] = st(lp[:, 0] - lp[:, 2])
    if rx.ndim == 2 and len(rx):
        for tid, name in ((1, "vehicle_status"), (3, "failsafe_flags"), (4, "timesync_status")):
            m = (rx[:, 2] == tid) & (rx[:, 3] > 0)
            table[f"down: {name} timestamp -> node receive"] = st(rx[m, 0] - rx[m, 3])
    if tsy.ndim == 2 and len(tsy):
        table["timesync RTT (PX4's)"] = st(tsy[:, 5])
        t, off = tsy[:, 0], tsy[:, 4]
        drift = float(np.polyfit(t - t[0], off, 1)[0]) * 1e6 if len(t) > 10 and np.ptp(t) > 0 else float("nan")
        timesync = {"estimated_offset_drift_ppm": drift, "estimated_offset_span_ms": 1e3 * float(np.ptp(off))}
    else:
        timesync = {"note": "no timesync_status received"}
    if tx.ndim == 2 and len(tx):
        table["odometry age at the tick start"] = st(tx[:, 3])
        table["ax/ay age at the tick start"] = st(tx[:, 4])
    if stg.ndim == 2 and len(stg):
        m0, snt, rep, rdy, rtt, comp = stg[:, 1], stg[:, 5], stg[:, 6], stg[:, 7], stg[:, 8], stg[:, 9]
        table["node work (d_node)"] = st((snt - m0) + (rdy - rep))
        table["solve: round trip to the server"] = st(rtt)
        table["solve: server compute"] = st(comp)
        table["setpoint ready after the tick start"] = st(rdy - m0)
    if hil.ndim == 2 and len(hil):
        table["solve: PL run"] = st(hil[:, 7])
    if a.ulog_csv:
        table["up: node send -> PX4 receive"] = uplink(run, Path(a.ulog_csv), a.synct)
    else:
        table["up: node send -> PX4 receive"] = {"n": 0, "note": "no --ulog-csv"}
    up_est = None
    if table["up: node send -> PX4 receive"].get("n", 0) == 0 and tsy.ndim == 2 and len(tsy) and od.ndim == 2 and len(od):
        # no ULog (SDLOG_MODE 0): an estimate, never a measurement, and not counted by the stop criterion
        up_est = st(tsy[:, 5] - float(np.median(od[:, 0] - od[:, 3])))
        up_est["note"] = ("ESTIMATE: PX4's timesync RTT per sample minus the median odometry down-link; the RTT is the "
                          "client <-> agent round trip, so this excludes the agent -> node leg")
    h = info.get("hil") or {}
    ticks = {"ticks": (info.get("nmpc") or {}).get("ticks"), "missed (held)": h.get("missed_ticks"),
             "timeouts": h.get("timeouts"),
             "fixed-input ticks (no valid state)": int(np.sum(dry[:, 2] == 1)) if dry.ndim == 2 else None}
    rates = counts_rates(run)
    bw = {"down": 0.0, "up": 0.0}
    per_topic = {}
    for h_, r in rates.items():
        topic = r["topic"]
        if topic not in CDR:
            continue
        d = "up" if h_.startswith("out ") else "down"
        bps = r["rate_hz"] * (CDR[topic] + FRAMING)
        per_topic[topic] = {"dir": d, "rate_hz": r["rate_hz"], "bytes_per_msg_est": CDR[topic] + FRAMING, "B_s_est": bps}
        bw[d] += bps
    meas = {"down": a.payload_tx, "up": a.payload_rx}
    bw_ok = all((meas[d] if meas[d] is not None else bw[d]) <= min(1.25 * EST[d], 0.5 * LINK_BPS) for d in ("down", "up"))
    core = [k for k in table if not k.startswith("down: vehicle_status") and not k.startswith("down: failsafe")
            and not k.startswith("down: timesync_status")]
    filled = {k: table[k].get("n", 0) >= 100 for k in core}
    res = {"label": "real-link step 4 (props-off bench) analysis; " + ("SITL dry run: a test of the tool" if
                                                                       "sim" in str((info.get("diag_config") or {})
                                                                                    .get("time_source")) else "bench"),
           "run": run.name, "node": info.get("node"), "result": info.get("result"),
           "delay_table": table, "up_estimate_without_ulog": up_est, "timesync": timesync, "ticks": ticks,
           "bandwidth": {"per_topic_est": per_topic, "estimate_B_s": bw, "measured_payload_B_s": meas,
                         "section4_estimate_B_s": EST, "link_B_s": LINK_BPS, "within": bw_ok},
           "stop_criterion": {"rows_with_p99": filled, "table_filled": all(filled.values()),
                              "bandwidth_within_section4": bw_ok,
                              "pass": bool(all(filled.values()) and bw_ok)}}
    (run / "step4_eval.json").write_text(json.dumps(res, indent=1, default=float))
    print(f"{res['label']}: {run.name}")
    print(f"| interval | n | median ms | p99 ms | max ms |\n|---|---|---|---|---|")
    for k, v in table.items():
        print(f"| {k} | {v.get('n', 0)} | " + " | ".join(f"{v[c]:.2f}" if c in v else "-"
                                                          for c in ("median_ms", "p99_ms", "max_ms")) + " |")
    if up_est is not None:
        print(f"up-link ESTIMATE (no ULog; not a measurement): {up_est}")
    print(f"ticks {ticks}; timesync {timesync}")
    print(f"bandwidth B/s: estimate down {bw['down']:.0f}, up {bw['up']:.0f}; measured {meas}; within section 4: {bw_ok}")
    print(f"STOP CRITERION {'PASS' if res['stop_criterion']['pass'] else 'NOT MET'}: table filled "
          f"{res['stop_criterion']['table_filled']}, bandwidth {bw_ok}")
    return 0 if res["stop_criterion"]["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
