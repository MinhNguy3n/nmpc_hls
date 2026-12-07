#!/usr/bin/env python3
"""HIL-K (2026-12-07, go-rtt-diagnostic-session 3.4): is the board's hilk_runner.py visible from the PC over DDS?
Run inside the Jazzy container (hilk_visible.sh). Waits up to --wait s for a publisher on /hilk/status and a
subscriber on /hilk/run_cmd from another participant; exit 0 if both are seen, 1 otherwise. Passive: it sends
nothing to the board."""
import argparse
import sys
import time

import rclpy


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--wait", type=float, default=10.0)
    a = ap.parse_args(argv)
    rclpy.init()
    n = rclpy.create_node("hilk_visible_check")
    t0, pub, sub = time.monotonic(), 0, 0
    while time.monotonic() - t0 < a.wait:
        rclpy.spin_once(n, timeout_sec=0.2)
        pub, sub = n.count_publishers("/hilk/status"), n.count_subscribers("/hilk/run_cmd")
        if pub > 0 and sub > 0:
            break
    print(f"hilk_visible: /hilk/status publishers {pub}, /hilk/run_cmd subscribers {sub} "
          f"after {time.monotonic() - t0:.1f} s", flush=True)
    n.destroy_node()
    rclpy.shutdown()
    return 0 if pub > 0 and sub > 0 else 1


if __name__ == "__main__":
    sys.exit(main())
