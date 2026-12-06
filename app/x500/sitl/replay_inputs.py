#!/usr/bin/env python3
"""Inputs for the node profiling replay (2026-12-06, go-node-speed-hilk section 3.1), extracted from one recorded run
(HIL W8 C3N, node on the PC: hilw8_c3n_{R1,R2}_seed6_*) into one .npz that node_replay.py feeds through arena_node.py.

Per array (times in the run's sim seconds; the replay plays them at RTF 1):
  odom     the node's odometry as it arrived: t_recv_sim, t_px4, t_px4_sample, valid, x(12) (odom.npz), from 2 s before
           the active phase to the last tick
  lpos     PX4's acceleration estimate as the node would have held it: t_avail, t_px4_sample, ax, ay, az (NED).
           RECONSTRUCTED: the HIL W8 node did not log ax/ay. Values: the run's PX4 log (.ulg -> s_vlp/*.csv, 125 Hz),
           every 3rd 8 ms sample; available with the first odometry message sampled at or after it (the 12-06 runs,
           which log lpos stamps, show 16/24 ms steps and a median delay of 8 ms, as for odometry)
  stream0  the node's stream log rows up to the active phase's start (the N2b setpoint history)
  stream_t the recorded 50 Hz stream call times in the active phase
  ticks    k, t_tick (ticks.npz)
  replies  k, useq(75), J, t_compute_us, t_hw_us (solves.npz, hil.npz): the server's recorded replies (stub mode)
  rec_xpred k, x_pred(12) as the run solved (for the reconstruction's effect; not the identity reference)
  meta     JSON: the run, its arena_node arguments, active_t0, model

    python3 replay_inputs.py RUN_DIR OUT.npz [--ticks N]      (N: only the first N ticks, e.g. a test slice)
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np

LOGS = Path.home() / "nmpc_sim/logs/x500_sitl"


def node_args(info: dict) -> list:
    """The run's arena_node arguments (HIL W8 C3N: px4cl W8 --ref-start --state-est n2b on the board's W8 server)."""
    p = ["--mode", info["mode"], "--ref", info["ref"], "--yaw-mode", info["yaw_mode"], "--seed", str(info["seed"]),
         "--weights", str(info["weights"]), "--charge-mode", info["charge_mode"], "--px4cl-point", info["px4cl_point"],
         "--state-est", info["state_est"], "--gt-off"]
    if info.get("ref_start"):
        p.append("--ref-start")
    return p


def extract(run: Path, n_ticks: int | None = None) -> dict:
    info = json.loads((run / "arena.json").read_text())
    t0 = float(info["active_t0"])
    ticks = np.load(run / "ticks.npz")["a"][:, 0:2]
    if n_ticks:
        ticks = ticks[:n_ticks]
    t_end = float(ticks[-1, 1]) + 0.15
    od = np.load(run / "odom.npz")["a"]
    odom = od[(od[:, 0] >= t0 - 2.0) & (od[:, 0] <= t_end)][:, [0, 2, 3, 4, *range(5, 17)]]
    f = sorted((LOGS / "s_vlp" / run.name).glob("*_vehicle_local_position_0.csv"))
    if not f:
        raise SystemExit(f"no s_vlp CSV for {run.name} (ulog2csv the run's .ulg first)")
    rows = list(csv.DictReader(open(f[0])))
    ts = np.array([float(r["timestamp_sample"]) for r in rows]) * 1e-6
    acc = np.array([[float(r["ax"]), float(r["ay"]), float(r["az"])] for r in rows])
    sel = np.arange(0, len(ts), 3)
    ts, acc = ts[sel], acc[sel]
    o_samp, o_recv = od[:, 3], od[:, 0]
    i = np.searchsorted(o_samp, ts - 1e-9)
    ok = i < len(o_samp)
    t_av = np.where(ok, o_recv[np.minimum(i, len(o_samp) - 1)], np.inf)
    m = (t_av >= t0 - 2.0) & (t_av <= t_end)
    lpos = np.c_[t_av[m], ts[m], acc[m]]
    st = np.load(run / "stream.npz")["a"]
    stream0 = st[st[:, 0] <= t0 + 1e-9][-60:]
    stream_t = st[(st[:, 0] > t0 + 1e-9) & (st[:, 0] <= t_end), 0]
    so, hl = np.load(run / "solves.npz")["a"], np.load(run / "hil.npz")["a"]
    keep = np.isin(so[:, 0], ticks[:, 0])
    so, hl = so[keep], hl[np.isin(hl[:, 0], ticks[:, 0])]
    replies = np.c_[so[:, 0], so[:, 92:167], so[:, 545], 1e6 * hl[:, 6], 1e6 * hl[:, 7]]
    meta = {"run": run.name, "args": node_args(info), "active_t0": t0, "model": info["hil"]["model"],
            "n_ticks": int(len(ticks)), "label": "replay inputs (recorded HIL W8 run; lpos reconstructed, see doc)"}
    return {"odom": odom, "lpos": lpos, "stream0": stream0, "stream_t": stream_t, "ticks": ticks, "replies": replies,
            "rec_xpred": so[:, [0, *range(2, 14)]], "meta": np.array(json.dumps(meta))}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    ap.add_argument("out")
    ap.add_argument("--ticks", type=int, default=None)
    a = ap.parse_args(argv)
    d = extract(Path(a.run), a.ticks)
    np.savez_compressed(a.out, **d)
    print(a.out, {k: v.shape for k, v in d.items() if k != "meta"})
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
