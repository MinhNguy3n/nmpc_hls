#!/usr/bin/env python3
"""HIL-K retry, PC side (2026-12-06, go-dstress-hilk-retry section 3.2 step 3): record, on the PC, the three streams that
stopped at the board in the failed plumbing run, with the same QoS as the board-side node, so that each message's
fate can be compared across the cable:
  /clock                rosgraph_msgs/Clock      best effort, depth 1  (rclpy's TimeSource)
  ground truth          nav_msgs/Odometry        sensor-data QoS       (arena_node's subscription)
  /x500/mocap_pose      geometry_msgs/PoseStamped  depth 50, reliable  (arena_node's subscription)
Per message: the PC receive time (monotonic wall) and the message's own stamp (the clock value, or header.stamp; for the
mocap pose this is the CAPTURE time). Writes <out>/pc_recorder.npz (one array per topic: wall, stamp) and
<out>/pc_recorder.json (per topic: count, rate, largest stamp gap, gaps > 50 ms). The ground-truth rows also keep
the pose (wall, stamp, x, y, z, qw, qx, qy, qz), so with the board's ground-truth subscription off (arena_node
--gt-off) hilk_client.py writes them as the run's gt.npz and judges net contact from them. Runs until SIGINT (arena_session.sh
starts it before the run and stops it after). The board's node logs the same topics (gt.npz, mocap.npz, and the
stream's sim/wall times for /clock), so analyze_hilk.py can line them up.

    python3 hilk_recorder.py --gt-topic /model/x500_est_mocap_0/odometry_gt --out DIR
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import signal
import time

import numpy as np


def summary(rows) -> dict:
    a = np.asarray(rows, float)
    if len(a) < 2:
        return {"n": int(len(a))}
    st = np.sort(a[:, 1])
    g = np.diff(st)
    return {"n": int(len(a)), "rate_hz_wall": float(len(a) / max(a[-1, 0] - a[0, 0], 1e-9)),
            "stamp_span_s": float(st[-1] - st[0]), "largest_stamp_gap_ms": 1e3 * float(g.max()),
            "gaps_over_50ms": [[float(st[i]), 1e3 * float(g[i])] for i in np.where(g > 0.05)[0]]}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--gt-topic", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--clock-topic", default="/clock", help="the clock topic the board's node takes (/clock_thin with "
                    "the relay)")
    a = ap.parse_args(argv)
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock

    rec = {"clock": [], "gt": [], "mocap": []}

    class Rec(Node):
        def __init__(self):
            super().__init__("hilk_pc_recorder")              # wall-clock node: no use_sim_time
            self.create_subscription(Clock, a.clock_topic, lambda m: rec["clock"].append(
                [time.monotonic(), m.clock.sec + m.clock.nanosec * 1e-9]),
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            def on_gt(m):
                pp, o = m.pose.pose.position, m.pose.pose.orientation   # the node's gt log row, after (wall, stamp)
                rec["gt"].append([time.monotonic(), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                                  pp.x, pp.y, pp.z, o.w, o.x, o.y, o.z])
            self.create_subscription(Odometry, a.gt_topic, on_gt, qos_profile_sensor_data)
            self.create_subscription(PoseStamped, "/x500/mocap_pose", lambda m: rec["mocap"].append(
                [time.monotonic(), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9]), 50)

    rclpy.init()
    node = Rec()
    stop = {"flag": False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(flag=True))
    signal.signal(signal.SIGTERM, lambda *_: stop.update(flag=True))
    try:
        while not stop["flag"]:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        out = Path(a.out)
        np.savez_compressed(out / "pc_recorder.npz", **{k: np.asarray(v, float) for k, v in rec.items()})
        (out / "pc_recorder.json").write_text(json.dumps(
            {"label": "PC-side recording of /clock, ground truth and the mocap pose during a HIL-K run",
             "clock_topic": a.clock_topic, "gt_topic": a.gt_topic,
             "columns": "wall_monotonic stamp_s", **{k: summary(v) for k, v in rec.items()}}, indent=1))
        node.destroy_node()
        if rclpy.ok():                                    # (rclpy's SIGINT handler may have shut it down)
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
