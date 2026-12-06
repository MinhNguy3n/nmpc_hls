#!/usr/bin/env python3
"""HIL-K retry, PC side, SWITCHABLE fix (2026-12-06, go-dstress-hilk-retry section 3.2 step 4): a thinned sim clock for
the board. Republishes /clock on /clock_thin at most every --period seconds of sim time (default 4 ms sim = 250 Hz sim,
125 Hz wall at the world's RTF 0.5), so far fewer best-effort messages cross the cable. The board-side node subscribes
to it with arena_node --clock-topic /clock_thin (a ROS remap of its time source). Only used if the dropout is located
on the cable or in the board's receive path (B), which hilk_gt_gaps.json indicates. Nodes on the PC keep /clock.

    python3 clock_relay.py [--period 0.004]
"""

from __future__ import annotations

import argparse


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--period", type=float, default=0.004, help="s of sim time between republished clock messages")
    a = ap.parse_args(argv)
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock

    class Relay(Node):
        def __init__(self):
            super().__init__("clock_relay")
            q = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.pub = self.create_publisher(Clock, "/clock_thin", q)
            self.last = -1e9
            self.n_in = self.n_out = 0
            self.create_subscription(Clock, "/clock", self.on_clock, q)

        def on_clock(self, m):
            self.n_in += 1
            t = m.clock.sec + m.clock.nanosec * 1e-9
            if t - self.last >= a.period - 1e-9 or t < self.last:      # (a reset restarts the thinning)
                self.pub.publish(m)
                self.last = t
                self.n_out += 1

    rclpy.init()
    node = Relay()
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        print(f"clock_relay: {node.n_in} in, {node.n_out} out", flush=True)
        node.destroy_node()
        if rclpy.ok():                                    # (rclpy's SIGINT handler may have shut it down)
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
