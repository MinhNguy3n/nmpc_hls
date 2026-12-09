#!/usr/bin/env python3
"""The vehicle-rate bench's mocap pose, from the PC over the cable as the ground station would send it (2026-12-07,
go-callbacks-vehicle-bench section 3). Runs on the PC (the Jazzy container, ROS_DOMAIN_ID 42) for a whole bench
session; it sends nothing until the board's bench_pub.py announces a run on /bench/sync, then publishes that run's
recorded mocap (bench_inputs.py file, 100 Hz) on /x500/mocap_pose in real time, aligned to the board's playback.

The capture stamps are in the board's system time (the node's clock): the PC-board clock offset is estimated from
/bench/sync as min(PC receive time - board send time) over the messages so far (it includes the link's smallest
one-way delay, ~0.1-0.3 ms). Logs per run to OUT/<run>_mocap.json.

    python3 bench_mocap.py --inputs DIR --out DIR [--idle-exit 0]
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import time

import numpy as np


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--inputs", required=True, help="the folder with the bench_*.npz files")
    ap.add_argument("--out", required=True)
    ap.add_argument("--idle-exit", type=float, default=0.0, help="exit after this many s without a run (0 = never)")
    a = ap.parse_args(argv)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node("bench_mocap")
    pub = node.create_publisher(PoseStamped, "/x500/mocap_pose", 50)
    st = {"run": None, "sync": None, "offsets": []}

    def on_sync(m):
        d = json.loads(m.data)
        st["offsets"].append(time.time() - d["board_time"])
        if d["run"] != st["run"] or st["sync"] is None or d["w0"] != st["sync"]["w0"]:
            st["run"], st["sync"], st["offsets"] = d["run"], d, [time.time() - d["board_time"]]
    node.create_subscription(String, "/bench/sync", on_sync, 10)
    print("bench_mocap: waiting for /bench/sync", flush=True)
    t_idle = time.monotonic()
    done = set()
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        if st["sync"] is None or (st["run"], st["sync"]["w0"]) in done:
            if a.idle_exit and time.monotonic() - t_idle > a.idle_exit:
                break
            continue
        d = st["sync"]
        key = (st["run"], d["w0"])
        tag = "_".join(st["run"].split("_")[:4])
        z = np.load(Path(a.inputs) / f"bench_{tag}.npz")
        mo = z["mocap"]                                       # t_pub t_capture p(3) q(4)
        n, late, offs = 0, [], []
        print(f"bench_mocap: run {st['run']}: {len(mo)} poses", flush=True)
        for r in mo:
            off = min(st["offsets"])                          # PC time = board time + off
            target_pc = d["w0"] + (r[0] - d["t0_rec"]) + off
            while True:
                dt = target_pc - time.time()
                if dt <= 0:
                    break
                rclpy.spin_once(node, timeout_sec=min(dt, 0.005))   # (keeps /bench/sync and the offset fresh)
            if st["sync"] is not d:                           # a new run started: stop this one
                break
            m = PoseStamped()
            c = d["w0"] + (r[1] - d["t0_rec"])                # the capture, in board system time
            m.header.stamp.sec, m.header.stamp.nanosec = int(c), int(round((c - int(c)) * 1e9)) % 1_000_000_000
            m.header.frame_id = "map"
            m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in r[2:5])
            m.pose.orientation.w, m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z = (float(v) for v in r[5:9])
            pub.publish(m)
            late.append(time.time() - target_pc)
            offs.append(off)
            n += 1
        done.add(key)
        t_idle = time.monotonic()
        rep = {"run": st["run"], "n": n, "rate_hz": n / max(mo[-1, 0] - mo[0, 0], 1e-9) if n else 0.0,
               "late_ms_p50": 1e3 * float(np.median(late)) if late else None,
               "late_ms_p99": 1e3 * float(np.percentile(late, 99)) if late else None,
               "offset_pc_minus_board_s": {"first": offs[0] if offs else None, "last": offs[-1] if offs else None}}
        (out / f"{st['run']}_{int(d['w0'])}_mocap.json").write_text(json.dumps(rep, indent=1))
        print(f"bench_mocap: run {st['run']} done: {json.dumps(rep)}", flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
