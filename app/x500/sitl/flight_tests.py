"""S1 flight tests in SITL (mockup x500_sniff; also runs on the stock gz_x500). SITL ONLY; never on hardware.

Plans (--plan):
  hover   take off to 2 m, settle, hover 30 s, land
  rates   hover, then roll / pitch / yaw rate doublets in Offboard body-rate mode (0 for RATE_LEAD, +A for 0.4 s,
          -A for 0.4 s, 0 for 0.6 s; A = 0.5 rad/s; thrust = MPC_THR_HOVER), each followed by 8 s of position hold
  steps   hover, then the measurement procedure's section 8 steps: 0.5 m in x, y, z (out and back, 8 s each),
          a 0.5 m/s velocity step in x (4 s, then hold), a 2 m circle at 0.5 m/s (one lap)
  full    rates + steps
Records (npz, analysed afterwards by analyze_s1.py, never during a run): PX4 odometry (EKF, NED/FRD), every
setpoint sent (with its phase), and the Gazebo ground truth (base_link odometry, rotor joint states) when the
model publishes it. Timestamps: PX4 streams in PX4 time (us), ground truth in simulation time (s).

    python3 flight_tests.py --out DIR --plan full [--alt 2.0]       (inside the container; see session.sh)
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import px4_iface as I  # noqa: E402

SETPOINT_HZ = 50.0
HOVER_THR = 0.2423          # m g / (4 f_max), the generated MPC_THR_HOVER (used only in body-rate mode); the mockup's.
                            # --hover-thr overrides it (2026-12-02: session.sh passes the vehicle's MPC_THR_HOVER)
RATE_AMP = 0.5
STEP = 0.5
VEL = 0.5
CIRCLE_R, CIRCLE_V = 2.0, 0.5
NAN3 = [float("nan")] * 3
DIVERGE_TILT_DEG, DIVERGE_RATE = 50.0, 5.0     # guard: land and stop the plan (a diverged run, reported)


def build_plan(name: str, alt: float) -> list[dict]:
    """Phases after take-off. Each: name, kind (pos | vel | rates | circle), duration (s), target data."""
    hover = [{"name": "settle", "kind": "pos", "dur": 8.0, "p": [0, 0, -alt]},
             {"name": "hover", "kind": "pos", "dur": 30.0, "p": [0, 0, -alt]}]
    rates = []
    for ax in ("roll", "pitch", "yaw"):
        rates += [{"name": f"rate_{ax}", "kind": "rates", "dur": RATE_LEAD + 1.4, "axis": ax},
                  {"name": f"rate_{ax}_recover", "kind": "pos", "dur": 8.0, "p": [0, 0, -alt]}]
    steps = []
    for ax, i in (("x", 0), ("y", 1), ("z", 2)):
        p = [0.0, 0.0, -alt]
        p[i] += STEP if i < 2 else -STEP              # z: up (NED -)
        steps += [{"name": f"step_{ax}_out", "kind": "pos", "dur": 8.0, "p": p},
                  {"name": f"step_{ax}_back", "kind": "pos", "dur": 8.0, "p": [0, 0, -alt]}]
    steps += [{"name": "vel_step_x", "kind": "vel", "dur": 4.0, "v": [VEL, 0, 0]},
              {"name": "vel_step_hold", "kind": "hold", "dur": 6.0},
              {"name": "return", "kind": "pos", "dur": 8.0, "p": [0, 0, -alt]},
              {"name": "circle", "kind": "circle", "dur": 2 * math.pi * CIRCLE_R / CIRCLE_V + 1.0},
              {"name": "circle_end", "kind": "pos", "dur": 6.0, "p": [0, 0, -alt]}]
    plans = {"hover": hover, "rates": hover + rates, "steps": hover + steps, "full": hover + rates + steps}
    return plans[name]


RATE_LEAD = 0.6   # s at zero rate in body-rate mode before the doublet: PX4's switch from position control
                  # took ~0.4 s in the first run (s1_full_20261123_181955), which hid the first half-wave


def rate_doublet(t: float, axis: str) -> list[float]:
    t = t - RATE_LEAD
    a = 0.0 if t < 0 else (RATE_AMP if t < 0.4 else (-RATE_AMP if t < 0.8 else 0.0))
    r = [0.0, 0.0, 0.0]
    r[("roll", "pitch", "yaw").index(axis)] = a
    return r


def circle_sp(t: float, alt: float) -> tuple[list[float], list[float]]:
    """Circle through the start point (angle 0 at the start), centre at (-R, 0); CCW seen from above."""
    w = CIRCLE_V / CIRCLE_R
    a = min(t, 2 * math.pi / w) * w
    p = [-CIRCLE_R + CIRCLE_R * math.cos(a), -CIRCLE_R * math.sin(a), -alt]        # NED: y east, CCW from above
    v = [-CIRCLE_V * math.sin(a), -CIRCLE_V * math.cos(a), 0.0] if t < 2 * math.pi / w else [0.0, 0.0, 0.0]
    return p, v


def run(out: Path, plan_name: str, alt: float, gt_topic: str, js_topic: str) -> int:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import JointState
    from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLandDetected,
                              VehicleOdometry, VehicleRatesSetpoint, VehicleStatus)

    plan = build_plan(plan_name, alt)

    class Tests(Node):
        def __init__(self):
            super().__init__("x500_s1_tests")
            q = I.px4_qos()
            t = lambda base, cls: I.msg_topic(base, cls)
            self.create_subscription(VehicleOdometry, t("/fmu/out/vehicle_odometry", VehicleOdometry), self.on_odom, q)
            self.create_subscription(VehicleStatus, t("/fmu/out/vehicle_status", VehicleStatus), self.on_status, q)
            self.create_subscription(VehicleLandDetected, t("/fmu/out/vehicle_land_detected", VehicleLandDetected),
                                     self.on_land, q)
            self.create_subscription(Odometry, gt_topic, self.on_gt, qos_profile_sensor_data)
            self.create_subscription(Odometry, gt_topic, self.on_gt_rel, 50)          # either QoS may match
            self.create_subscription(JointState, js_topic, self.on_js, qos_profile_sensor_data)
            self.create_subscription(JointState, js_topic, self.on_js_rel, 50)
            self.pub_ocm = self.create_publisher(OffboardControlMode, t("/fmu/in/offboard_control_mode", OffboardControlMode), q)
            self.pub_sp = self.create_publisher(TrajectorySetpoint, t("/fmu/in/trajectory_setpoint", TrajectorySetpoint), q)
            self.pub_rates = self.create_publisher(VehicleRatesSetpoint, t("/fmu/in/vehicle_rates_setpoint", VehicleRatesSetpoint), q)
            self.pub_cmd = self.create_publisher(VehicleCommand, t("/fmu/in/vehicle_command", VehicleCommand), q)
            self.VC, self.OCM, self.TS, self.VRS = VehicleCommand, OffboardControlMode, TrajectorySetpoint, VehicleRatesSetpoint
            self.odom, self.sps, self.gt, self.js = [], [], {}, {}
            self.status = None
            self.landed = None
            self.origin = None
            self.yaw0 = 0.0
            self.stage = "wait"            # wait -> arm -> takeoff -> plan -> land -> done
            self.stage_t0 = time.monotonic()
            self.idx = 0
            self.phase_t0_us = None
            self.hold_p = None
            self.events = []
            self.result = None
            self.last_cmd = 0.0
            self.create_timer(1.0 / SETPOINT_HZ, self.tick)

        # ---- callbacks
        def on_odom(self, m):
            self.odom.append([m.timestamp, *m.position, *m.velocity, *m.q, *m.angular_velocity])

        def on_status(self, m):
            self.status = m

        def on_land(self, m):
            self.landed = bool(m.landed)

        def _gt(self, m):
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            p, o = m.pose.pose.position, m.pose.pose.orientation
            tw = m.twist.twist
            self.gt[st] = [st, p.x, p.y, p.z, o.w, o.x, o.y, o.z, tw.linear.x, tw.linear.y, tw.linear.z,
                           tw.angular.x, tw.angular.y, tw.angular.z]

        on_gt = on_gt_rel = _gt

        def _js(self, m):
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            d = dict(zip(m.name, m.velocity))
            self.js[st] = [st] + [d.get(f"rotor_{i}_joint", float("nan")) for i in range(4)]

        on_js = on_js_rel = _js

        # ---- helpers
        def now_us(self) -> int:
            return int(self.odom[-1][0]) if self.odom else 0

        def event(self, name: str):
            self.events.append({"event": name, "px4_t_us": self.now_us(), "wall": time.monotonic()})
            self.get_logger().info(name)

        def cmd(self, c, p1=0.0, p2=0.0):
            self.pub_cmd.publish(I.vehicle_command(self.VC, c, self.now_us(), p1, p2))

        def send_pos(self, p, v=NAN3, phase=""):
            o = self.OCM()
            o.timestamp = self.now_us()
            o.position = True
            self.pub_ocm.publish(o)
            s = self.TS()
            s.timestamp = self.now_us()
            s.position = [float(x) for x in p]
            s.velocity = [float(x) for x in v]
            s.acceleration = NAN3
            s.jerk = NAN3
            s.yaw = self.yaw0
            s.yawspeed = float("nan")
            self.pub_sp.publish(s)
            self.sps.append([self.now_us(), 0, *p, *v, 0, 0, 0, self.idx])

        def send_vel(self, v):
            o = self.OCM()
            o.timestamp = self.now_us()
            o.velocity = True
            self.pub_ocm.publish(o)
            s = self.TS()
            s.timestamp = self.now_us()
            s.position = NAN3
            s.velocity = [float(x) for x in v]
            s.acceleration = NAN3
            s.jerk = NAN3
            s.yaw = self.yaw0
            s.yawspeed = float("nan")
            self.pub_sp.publish(s)
            self.sps.append([self.now_us(), 1, *NAN3, *v, 0, 0, 0, self.idx])

        def send_rates(self, r):
            o = self.OCM()
            o.timestamp = self.now_us()
            o.body_rate = True
            self.pub_ocm.publish(o)
            s = self.VRS()
            s.timestamp = self.now_us()
            s.roll, s.pitch, s.yaw = (float(x) for x in r)
            s.thrust_body = [0.0, 0.0, -HOVER_THR]
            self.pub_rates.publish(s)
            self.sps.append([self.now_us(), 2, *NAN3, *NAN3, *r, self.idx])

        def abs_p(self, rel):
            return [self.origin[0] + rel[0], self.origin[1] + rel[1], self.origin[2] + rel[2]]

        def finish(self, outcome, reason=""):
            self.result = {"outcome": outcome, "reason": reason}
            self.event(f"done: {outcome} {reason}")
            self.stage = "done"

        # ---- 50 Hz
        def tick(self):
            el = time.monotonic() - self.stage_t0
            st = self.status
            if self.stage == "wait":
                if len(self.odom) > 10 and st is not None and st.pre_flight_checks_pass:
                    o = self.odom[-1]
                    self.origin = [o[1], o[2], o[3]]
                    self.yaw0 = I.yaw_from_q_ned(o[7:11])
                    self.stage, self.stage_t0 = "arm", time.monotonic()
                    self.event("preflight ok")
                elif el > 90:
                    self.finish("incomplete", "no odometry or pre-flight checks")
                return
            if self.stage == "arm":
                self.send_pos(self.abs_p([0, 0, -alt]))
                if st.nav_state == I.NAV_STATE_OFFBOARD and st.arming_state == I.ARMING_STATE_ARMED:
                    self.stage, self.stage_t0 = "plan", time.monotonic()
                    self.idx, self.phase_t0_us = 0, self.now_us()
                    self.event(f"phase {plan[0]['name']}")
                elif el > 25:
                    self.finish("incomplete", "offboard/arm not reached")
                elif el > 1.0 and time.monotonic() - self.last_cmd > 1.0:
                    self.last_cmd = time.monotonic()
                    self.cmd(I.CMD_DO_SET_MODE, 1.0, I.PX4_CUSTOM_MAIN_MODE_OFFBOARD)
                    self.cmd(I.CMD_COMPONENT_ARM_DISARM, 1.0)
                return
            if self.stage == "plan":
                o = self.odom[-1]
                w_, x_, y_, z_ = o[7:11]
                tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x_ * x_ + y_ * y_)))))
                if tilt > DIVERGE_TILT_DEG or max(abs(o[11]), abs(o[12]), abs(o[13])) > DIVERGE_RATE:
                    self.cmd(I.CMD_NAV_LAND)
                    self.finish("diverged", f"tilt {tilt:.0f} deg / rates {o[11]:.2f},{o[12]:.2f},{o[13]:.2f} rad/s "
                                f"in phase {plan[self.idx]['name']}; Land commanded")
                    return
                if st.nav_state != I.NAV_STATE_OFFBOARD or st.arming_state != I.ARMING_STATE_ARMED:
                    self.finish("incomplete", f"left offboard/armed in phase {plan[self.idx]['name']} "
                                f"(nav_state {st.nav_state}, arming {st.arming_state}, failsafe {st.failsafe})")
                    return
                ph = plan[self.idx]
                t = (self.now_us() - self.phase_t0_us) * 1e-6
                if t >= ph["dur"]:
                    self.idx += 1
                    if self.idx >= len(plan):
                        self.stage, self.stage_t0 = "land", time.monotonic()
                        self.cmd(I.CMD_NAV_LAND)
                        self.event("land")
                        return
                    self.phase_t0_us = self.now_us()
                    if plan[self.idx]["kind"] == "hold":
                        o = self.odom[-1]
                        self.hold_p = [o[1], o[2], o[3]]
                    self.event(f"phase {plan[self.idx]['name']}")
                    ph, t = plan[self.idx], 0.0
                k = ph["kind"]
                if k == "pos":
                    self.send_pos(self.abs_p(ph["p"]))
                elif k == "vel":
                    self.send_vel(ph["v"])
                elif k == "hold":
                    self.send_pos(self.hold_p)
                elif k == "rates":
                    self.send_rates(rate_doublet(t, ph["axis"]))
                elif k == "circle":
                    p, v = circle_sp(t, alt)
                    self.send_pos(self.abs_p(p), v)
                return
            if self.stage == "land":
                if self.landed and st.arming_state == I.ARMING_STATE_DISARMED:
                    self.finish("complete")
                elif el > 60:
                    self.finish("incomplete", "landing not confirmed")

    rclpy.init()
    node = Tests()
    try:
        while rclpy.ok() and node.stage != "done":
            rclpy.spin_once(node, timeout_sec=0.02)
    finally:
        np.savez_compressed(out / "px4_odometry.npz", a=np.array(node.odom, float),
                            cols="t_us x y z vx vy vz qw qx qy qz wx wy wz (NED/FRD, EKF)")
        np.savez_compressed(out / "setpoints.npz", a=np.array(node.sps, float),
                            cols="t_us kind(0 pos,1 vel,2 rates) px py pz vx vy vz rr rp ry phase_idx (NED, relative "
                                 "positions already made absolute)")
        np.savez_compressed(out / "ground_truth.npz", a=np.array([node.gt[k] for k in sorted(node.gt)], float),
                            cols="t_sim x y z qw qx qy qz vx vy vz wx wy wz (Gazebo world ENU, base_link FLU)")
        np.savez_compressed(out / "joint_states.npz", a=np.array([node.js[k] for k in sorted(node.js)], float),
                            cols="t_sim w_rotor0..3 joint velocity (rad/s, before the x10 slowdown)")
        info = {"label": "SITL, mockup sniff-drone constants (x500_sniff), S1 flight tests", "plan": plan_name,
                "phases": plan, "alt": alt, "rate_lead_s": RATE_LEAD, "rate_amp": RATE_AMP, "hover_thr": HOVER_THR, "origin_ned": node.origin, "yaw0": node.yaw0, "events": node.events,
                "result": node.result or {"outcome": "interrupted"},
                "counts": {"odom": len(node.odom), "setpoints": len(node.sps), "gt": len(node.gt), "js": len(node.js)}}
        (out / "flight.json").write_text(json.dumps(info, indent=1, default=float))
        print(json.dumps({k: info[k] for k in ("result", "counts")}, indent=1))
        node.destroy_node()
        rclpy.shutdown()
    return 0 if (node.result or {}).get("outcome") == "complete" else 2


def main(argv=None) -> int:
    global HOVER_THR
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True)
    ap.add_argument("--plan", default="hover", choices=("hover", "rates", "steps", "full"))
    ap.add_argument("--alt", type=float, default=2.0)
    ap.add_argument("--gt-topic", default="/model/x500_sniff_0/odometry_gt")
    ap.add_argument("--js-topic", default="/world/x500_sniff_test/model/x500_sniff_0/joint_state")
    ap.add_argument("--hover-thr", type=float, default=HOVER_THR,
                    help="normalized hover thrust for the body-rate phases (the vehicle's MPC_THR_HOVER)")
    a = ap.parse_args(argv)
    HOVER_THR = float(a.hover_thr)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    return run(out, a.plan, a.alt, a.gt_topic, a.js_topic)


if __name__ == "__main__":
    sys.exit(main())
