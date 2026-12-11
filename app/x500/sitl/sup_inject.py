"""The supervisor and failsafe desk test's SITL rehearsal: the injections outside the node (go-cube-supervisor-desk 2.8).
SITL ONLY; runs in the container next to the C++ node (arena_session.sh with SUP_TEST=T1..T4), on SIM TIME.

Label: SIL (Gazebo SITL, x500_est_mocap; the moving simulated vehicle, emulated mocap by mocap_node.py): a rehearsal of
the desk test's sequences, not the desk itself (no fixed pose: the vehicle flies here).
  - monitors PX4 (desk_mocap.attach_monitor: vehicle_status, vehicle_land_detected, failsafe_flags,
    vehicle_command_ack) into OUT/mocap/px4_monitor.csv, stamped with the sim clock (the node's events are too);
  - anchors on the node's "phase active" line in its console (NODE_LOG), then, AFTER_S sim s later:
      T1 nothing; T2 a mocap cut of 3 s (/x500/mocap_cut [t0, t1) to mocap_node.py, which drops both the EV frames and
      /x500/mocap_pose; marked as desk_mocap's "cut start"/"cut end"); T3 SIGKILL to x500_node; T4 "commander disarm -f"
      in PX4's shell (the user's step on the desk);
  - exits once PX4 has been armed and is disarmed again, plus 3 s (or after --max-s sim s), so the session keeps PX4,
    the mocap and the logger running through PX4's own reaction (T3's failsafe).
Then sup_check.py OUT --test T checks the same sequence as on the board.

    python3 sup_inject.py --test T2 --node-log OUT/arena.log --out OUT --px4-bin BUILD/bin [--after-s 10]
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import desk_mocap as DM  # noqa: E402

CUT_S = 3.0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--test", required=True, choices=("T1", "T2", "T3", "T4"))
    ap.add_argument("--node-log", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--px4-bin", required=True)
    ap.add_argument("--after-s", type=float, default=10.0)
    ap.add_argument("--max-s", type=float, default=400.0)
    a = ap.parse_args(argv)

    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from std_msgs.msg import Float64MultiArray

    out = Path(a.out)
    (out / "mocap").mkdir(parents=True, exist_ok=True)
    mon, marks, mocap_ev = [], [], []
    rclpy.init()
    node = Node("x500_sup_inject", parameter_overrides=[Parameter("use_sim_time", value=True)])
    now = lambda: node.get_clock().now().nanoseconds * 1e-9  # noqa: E731
    last = DM.attach_monitor(node, mon, now)
    pub_cut = node.create_publisher(Float64MultiArray, "/x500/mocap_cut", 10)

    def mark(msg):
        marks.append((now(), msg))
        print(f"sup_inject t={now():.3f} {msg}", flush=True)

    st = {"anchor": None, "done_action": False, "armed_seen": False, "disarmed_at": None}
    t_wall0 = time.time()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            t = now()
            if t <= 0:
                continue
            if st["anchor"] is None:
                try:
                    if "phase active" in Path(a.node_log).read_text(errors="replace"):
                        st["anchor"] = t
                        mark("node phase active seen; anchored")
                except FileNotFoundError:
                    pass
            elif not st["done_action"] and t - st["anchor"] >= a.after_s:
                st["done_action"] = True
                if a.test == "T2":
                    t0 = t
                    m = Float64MultiArray()
                    m.data = [t0, t0 + CUT_S]
                    pub_cut.publish(m)
                    mocap_ev += [[t0, f"cut start (a {a.after_s} s, d {CUT_S} s)"], [t0 + CUT_S, "cut end"]]
                    mark(f"mocap cut [{t0:.3f}, {t0 + CUT_S:.3f}) sent to mocap_node.py")
                elif a.test == "T3":
                    pids = subprocess.run(["pgrep", "-f", "x500_cpp/build_jazzy/x500_node|bin/x500_node"],
                                          capture_output=True, text=True).stdout.split()
                    for p in pids:
                        os.kill(int(p), signal.SIGKILL)
                    mark(f"node killed (SIGKILL) pids {pids}")
                elif a.test == "T4":
                    mark("disarm prompted (SITL: commander disarm -f in PX4's shell)")
                    r = subprocess.run([f"{a.px4_bin}/px4-commander", "disarm", "-f"], capture_output=True, text=True,
                                       cwd=str(Path(a.px4_bin).parent / "rootfs"))
                    mark(f"commander disarm -f: rc {r.returncode} {r.stdout.strip()[:80]}")
            s = last.get("status")
            if s is not None:
                if int(s[1]) == 2:
                    st["armed_seen"], st["disarmed_at"] = True, None
                elif int(s[1]) == 1 and st["armed_seen"] and st["disarmed_at"] is None:
                    st["disarmed_at"] = t
            if st["disarmed_at"] is not None and t - st["disarmed_at"] >= 3.0:
                mark("PX4 disarmed after being armed: done")
                break
            if time.time() - t_wall0 > a.max_s * 4:          # (RTF may be below 1)
                mark("max time reached")
                break
    finally:
        DM.write_monitor(out / "mocap" / "px4_monitor.csv", mon)
        (out / "mocap" / "desk_mocap.json").write_text(json.dumps(
            {"label": "SITL: sup_inject.py (the cut is mocap_node.py's)", "events": mocap_ev}, indent=1))
        (out / "sup_events.txt").write_text("".join(f"{t!r} {m}\n" for t, m in marks))
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
