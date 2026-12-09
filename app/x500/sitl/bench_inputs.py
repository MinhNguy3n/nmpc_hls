#!/usr/bin/env python3
"""Inputs for the vehicle-rate bench (2026-12-07, go-callbacks-vehicle-bench section 3), built on the PC from a recorded
HIL W8 run (Gazebo SITL with the board's solver; the whole flight, preflight to landing). One file per run:
params/bench/bench_<run tag>.npz. Times are the run's sim seconds; the board's publisher (bench_pub.py) plays them
in real time (RTF 1), re-stamped to its wall clock, so the node sees the vehicle's message rates.

  odom    t_pub t_px4 t_px4_sample valid x(12)  the node's recorded odometry arrivals (100 Hz; x in arena ENU, the
                                                 node's state vector; the publisher rebuilds VehicleOdometry as the
                                                 profiling replay does, state_bridge.state_to_odometry)
  odom_f  the VehicleOdometry fields per odom row, float32: position(3) q(4) velocity(3) angular_velocity(3) (NED/FRD;
          state_bridge.state_to_odometry, done here once so that the board only builds messages; NaN if invalid)
  lpos    t_pub t_sample ax ay az (NED)         PX4's vehicle_local_position from the run's PX4 log (s_vlp/*.csv,
                                                 125 Hz) on a 20 ms grid (50 Hz, the real link's rate), arriving with
                                                 the first odometry of the same or a later sample (as replay_inputs)
  status  t_pub nav_state arming_state failsafe  the recorded values, held, at 2 Hz (+ each change at its time)
  fs      t_pub offboard_lost local_pos_invalid  the same, 2 Hz
  land    t_pub landed                           1 Hz: landed until 2 s after arming and from the disarm on (the
                                                 HIL W8 node did not log land_detected; this is reconstructed)
  mocap   t_pub t_capture p(3) q(4) (ENU)        the run's ground truth at 100 Hz (the emulated OptiTrack's rate),
                                                 published 5 ms after capture (PC side, bench_mocap.py)
  meta    JSON: the run, ref, seed, the recorded phase times, t0 / t_end, labels

    python3 bench_inputs.py RUN_DIR [RUN_DIR ...]      (writes app/x500/params/bench/bench_<stage>_<tag>.npz)
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
OUT = HERE.parent / "params" / "bench"
LOGS = Path.home() / "nmpc_sim" / "logs" / "x500_sitl"


def held(times: np.ndarray, rows: np.ndarray, t0: float, t1: float, hz: float) -> np.ndarray:
    """Rows (t, values...) held from each change, sampled at hz over [t0, t1], plus each change at its own time."""
    grid = np.arange(t0, t1, 1.0 / hz)
    out = []
    for t in np.unique(np.r_[grid, times[(times >= t0) & (times <= t1)]]):
        i = np.searchsorted(times, t, side="right") - 1
        if i >= 0:
            out.append([t, *rows[i]])
    return np.array(out, float)


def extract(run: Path) -> dict:
    info = json.loads((run / "arena.json").read_text())
    ev = {e["event"].split(":")[0]: e["t_sim"] for e in info["events"]}
    od = np.load(run / "odom.npz")["a"]                      # t_recv_sim t_recv_wall t_px4 t_px4_sample valid x(12)
    odom = od[:, [0, 2, 3, 4, *range(5, 17)]]
    import sys
    sys.path.insert(0, str(HERE.parent))
    import state_bridge as B
    odom_f = np.full((len(odom), 13), np.nan, np.float32)
    for j, r in enumerate(odom):
        if r[3] > 0.5 and np.all(np.isfinite(r[4:16])):
            o = B.state_to_odometry(r[4:16])
            odom_f[j] = np.r_[o["position"], o["q"], o["velocity"], o["angular_velocity"]].astype(np.float32)
    t0, t1 = float(odom[0, 0]), float(odom[-1, 0])
    f = sorted((LOGS / "s_vlp" / run.name).glob("*_vehicle_local_position_0.csv"))
    if not f:
        raise SystemExit(f"no s_vlp CSV for {run.name} (ulog2csv the run's .ulg first)")
    rows = list(csv.DictReader(open(f[0])))
    ts = np.array([float(r["timestamp_sample"]) for r in rows]) * 1e-6
    acc = np.array([[float(r["ax"]), float(r["ay"]), float(r["az"])] for r in rows])
    grid = np.arange(t0, t1, 0.02)                           # 50 Hz: the CSV row nearest each grid point
    j = np.unique(np.clip(np.searchsorted(ts, grid), 0, len(ts) - 1))
    ts, acc = ts[j], acc[j]
    o_samp, o_recv = od[:, 3], od[:, 0]
    i = np.searchsorted(o_samp, ts - 1e-9)
    ok = i < len(o_samp)
    t_av = o_recv[np.minimum(i, len(o_samp) - 1)]
    lpos = np.c_[t_av, ts, acc][ok & (t_av >= t0) & (t_av <= t1)]
    stt = np.load(run / "status.npz")["a"]                   # t nav arming failsafe
    status = held(stt[:, 0], stt[:, 1:4], t0, t1, 2.0)
    fs_ = np.load(run / "fs.npz")["a"]                       # t offboard_lost local_pos_invalid
    fs = held(fs_[:, 0], fs_[:, 1:3], t0, t1, 2.0)
    armed = stt[stt[:, 2] == 2, 0]                           # arming_state 2 = armed
    t_arm = float(armed[0]) if len(armed) else t0
    dis = stt[(stt[:, 0] > t_arm) & (stt[:, 2] == 1), 0]     # 1 = disarmed, after arming
    t_dis = float(dis[0]) if len(dis) else np.inf
    lg = np.arange(t0, t1, 1.0)
    land = np.c_[lg, ((lg < t_arm + 2.0) | (lg >= t_dis)).astype(float)]
    land = np.r_[land, [[t_dis, 1.0]]] if np.isfinite(t_dis) else land
    land = land[np.argsort(land[:, 0])]
    gt = np.load(run / "gt.npz")["a"]                        # t x y z qw qx qy qz
    mg = np.arange(t0, t1, 0.01)
    k = np.unique(np.clip(np.searchsorted(gt[:, 0], mg), 0, len(gt) - 1))
    mocap = np.c_[gt[k, 0] + 0.005, gt[k, 0], gt[k, 1:8]]
    meta = {"run": run.name, "ref": info["ref"], "seed": info["seed"], "t0": t0, "t_end": t1,
            "phases": {k_: v for k_, v in ev.items() if k_.startswith("phase")}, "t_armed": t_arm, "t_disarmed": t_dis,
            "label": "vehicle-rate bench inputs (recorded HIL W8 run; lpos from the PX4 log, land reconstructed)",
            "rates_hz": {"odom": float(len(odom) / (t1 - t0)), "lpos": float(len(lpos) / (t1 - t0)),
                         "mocap": float(len(mocap) / (t1 - t0))}}
    return {"odom": odom, "odom_f": odom_f, "lpos": lpos, "status": status, "fs": fs, "land": land, "mocap": mocap,
            "meta": np.array(json.dumps(meta))}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+")
    a = ap.parse_args(argv)
    OUT.mkdir(parents=True, exist_ok=True)
    for r in a.runs:
        run = Path(r)
        d = extract(run)
        tag = "_".join(run.name.split("_")[:4])              # hilw8_c3n_R1_seed6
        f = OUT / f"bench_{tag}.npz"
        np.savez_compressed(f, **d)
        m = json.loads(str(d["meta"]))
        print(f"{f.name}: {m['t_end'] - m['t0']:.1f} s, rates {m['rates_hz']}, {f.stat().st_size / 1e6:.2f} MB")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
