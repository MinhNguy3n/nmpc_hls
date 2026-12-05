"""Emulated OptiTrack -> companion -> PX4 external vision (S2). SITL ONLY; runs in the container, sim time.
SITL; mockup sniff-drone constants; mocap profile realistic_guess (PLACEHOLDER values, app/x500/mocap3d.py).

Input: the Gazebo ground truth of the base link (/model/<model>_0/odometry_gt, bridged; its stamp = capture time).
Output, at each frame's arrival time (sim time):
  /fmu/in/vehicle_visual_odometry  px4_msgs/VehicleOdometry: pose_frame NED, q FRD->NED (w, x, y, z), velocity
                                   NaN; timestamp = arrival at PX4, timestamp_sample = arrival at the companion
                                   (EKF2_EV_DELAY covers capture -> companion), both in PX4 time (us) =
                                   sim time with UXRCE_DDS_SYNCT 0 (checked in the clock check)
  /x500/mocap_pose                 geometry_msgs/PoseStamped, arena ENU, header.stamp = CAPTURE time (the
                                   companion's freshness check)
/x500/mocap_cut (std_msgs/Float64MultiArray [t0, t1], sim s): no frames captured in [t0, t1) (stale test).
Writes <out>/mocap_stats.json at exit.

    python3 mocap_node.py --seed K --gt-topic /model/x500_sniff_mocap_0/odometry_gt --out DIR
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
import mocap3d as M  # noqa: E402
import px4_iface as I  # noqa: E402
import state_bridge as B  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--gt-topic", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--profile", default="realistic_guess")
    a = ap.parse_args(argv)

    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Float64MultiArray
    from px4_msgs.msg import VehicleOdometry

    prof = M.load_profile(a.profile)
    emu = M.Mocap3D(prof, a.seed, M.chain_t_link(a.profile))

    class MocapNode(Node):
        def __init__(self):
            super().__init__("x500_mocap", parameter_overrides=[Parameter("use_sim_time", value=True)])
            self.pub_ev = self.create_publisher(VehicleOdometry, I.msg_topic("/fmu/in/vehicle_visual_odometry",
                                                                             VehicleOdometry), I.px4_qos())
            self.pub_pose = self.create_publisher(PoseStamped, "/x500/mocap_pose", 20)
            self.create_subscription(Odometry, a.gt_topic, self.on_gt, qos_profile_sensor_data)
            self.create_subscription(Float64MultiArray, "/x500/mocap_cut", self.on_cut, 10)
            self.create_timer(0.002, self.tick)
            self.published = 0
            self.cuts = []

        def now_s(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def on_cut(self, m):
            t0, t1 = float(m.data[0]), float(m.data[1])
            emu.cut(t0, t1)
            self.cuts.append([t0, t1])
            self.get_logger().info(f"mocap cut [{t0:.3f}, {t1:.3f})")

        def on_gt(self, m):
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            o, p = m.pose.pose.orientation, m.pose.pose.position
            emu.on_truth(st, [p.x, p.y, p.z], B.quat_to_rot([o.w, o.x, o.y, o.z]))

        def tick(self):
            for f in emu.due(self.now_s()):
                p_ned, q_ned = B.enu_pose_to_ned(f.p, B.rot_to_quat(f.R))
                ev = VehicleOdometry()
                ev.timestamp = int(round(f.arrival_px4 * 1e6))
                ev.timestamp_sample = int(round(f.arrival * 1e6))
                ev.pose_frame = VehicleOdometry.POSE_FRAME_NED
                ev.position = [float(v) for v in p_ned]
                ev.q = [float(v) for v in q_ned]
                ev.velocity_frame = VehicleOdometry.VELOCITY_FRAME_NED
                ev.velocity = [float("nan")] * 3
                ev.angular_velocity = [float("nan")] * 3
                ev.position_variance = [max(prof.noise_xy, 1e-4) ** 2] * 3
                ev.orientation_variance = [max(prof.noise_yaw, 1e-3) ** 2] * 3
                ev.velocity_variance = [float("nan")] * 3
                self.pub_ev.publish(ev)
                ps = PoseStamped()
                ps.header.frame_id = "arena"
                ps.header.stamp.sec = int(f.capture)
                ps.header.stamp.nanosec = int(round((f.capture - int(f.capture)) * 1e9))
                q = B.rot_to_quat(f.R)
                ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = (float(v) for v in f.p)
                ps.pose.orientation.w, ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z = \
                    (float(v) for v in q)
                self.pub_pose.publish(ps)
                self.published += 1

    rclpy.init()
    node = MocapNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        out = Path(a.out)
        out.mkdir(parents=True, exist_ok=True)
        (out / "mocap_stats.json").write_text(json.dumps(
            {"label": "SITL, emulated mocap, profile %s (PLACEHOLDER values)" % a.profile, "seed": a.seed,
             "profile": {k: getattr(prof, k) for k in M.CAR.FIELDS}, "t_link": emu.t_link,
             "mean_delay_capture_to_px4": emu.mean_delay(), "stats": emu.stats, "published": node.published,
             "cuts": node.cuts}, indent=1, default=float))
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
