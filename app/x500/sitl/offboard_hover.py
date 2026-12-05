"""S0 item 5, stock check: PX4's own gz_x500 in SITL takes off, hovers 30 s at 1.5 m and lands, in Offboard.
SITL ONLY (stock X500 model, not the mockup). Never run against hardware.

Checks (from the brief):
  1. the uXRCE-DDS agent connects: /fmu/out/vehicle_odometry arrives;
  2. its rate is >= 50 Hz (from PX4's own timestamps, i.e. simulation time; the wall rate is logged too);
  3. a 30 s hover at 1.5 m above the start point with RMS 3-D position error < 0.1 m.
Sequence: wait for odometry and pre-flight checks -> stream position setpoints at 50 Hz -> Offboard + arm ->
climb, settle (error < 0.1 m and speed < 0.1 m/s for 2 s, at most 30 s) -> record 30 s -> land -> disarmed.
Time inside the episode is PX4's odometry timestamp (sim time), so the real-time factor does not matter.

    python3 offboard_hover.py --out DIR      (inside nmpc-jazzy-px4, ROS + px4_ws sourced; see stock_check.sh)

Writes DIR/hover_result.json and DIR/odometry.csv. Exit code 0 = all three checks pass, 1 = a check
failed, 2 = the sequence did not complete (timeout; the reason is in the JSON).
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

HOVER_ALT_M = 1.5
HOVER_S = 30.0
SETPOINT_HZ = 50.0
RATE_MIN_HZ = 50.0
RMS_MAX_M = 0.1
SETTLE_POS_M = 0.1
SETTLE_VEL_MS = 0.1
SETTLE_HOLD_S = 2.0
TIMEOUTS_S = {"odometry": 60.0, "preflight": 90.0, "offboard_arm": 20.0, "settle": 30.0, "land": 60.0}


# ---------------------------------------------------------------- pure functions (tested on the host)

def rate_hz(t_us: np.ndarray) -> dict:
    """Message rate from timestamps in microseconds: count / span, and from the median interval."""
    t = np.asarray(t_us, dtype=float)
    if t.size < 2:
        return {"n": int(t.size), "mean_hz": 0.0, "median_hz": 0.0, "max_gap_ms": float("nan")}
    dt = np.diff(t) * 1e-6
    span = (t[-1] - t[0]) * 1e-6
    return {"n": int(t.size), "mean_hz": float((t.size - 1) / span) if span > 0 else 0.0,
            "median_hz": float(1.0 / np.median(dt)) if np.median(dt) > 0 else 0.0,
            "max_gap_ms": float(dt.max() * 1e3)}


def hover_errors(pos: np.ndarray, target: np.ndarray) -> dict:
    """RMS (3-D and per axis) and max 3-D error of NED positions against a fixed NED target."""
    e = np.asarray(pos, dtype=float) - np.asarray(target, dtype=float)[None, :]
    n = np.linalg.norm(e, axis=1)
    return {"rms_3d_m": float(np.sqrt(np.mean(n ** 2))), "max_3d_m": float(n.max()),
            "rms_xyz_m": [float(v) for v in np.sqrt(np.mean(e ** 2, axis=0))],
            "mean_xyz_m": [float(v) for v in e.mean(axis=0)]}


def settled(t_us: np.ndarray, pos: np.ndarray, vel: np.ndarray, target: np.ndarray,
            pos_tol: float = SETTLE_POS_M, vel_tol: float = SETTLE_VEL_MS, hold_s: float = SETTLE_HOLD_S) -> bool:
    """True when the last `hold_s` seconds of samples are all within the position and speed tolerances."""
    t = np.asarray(t_us, dtype=float) * 1e-6
    if t.size == 0 or t[-1] - t[0] < hold_s:
        return False
    w = t >= t[-1] - hold_s
    ep = np.linalg.norm(np.asarray(pos)[w] - np.asarray(target)[None, :], axis=1)
    ev = np.linalg.norm(np.asarray(vel)[w], axis=1)
    return bool(np.all(ep < pos_tol) and np.all(ev < vel_tol))


def verdict(rate: dict, err: dict | None) -> dict:
    checks = {"agent_connected": rate["n"] > 0,
              "odometry_rate_ge_50hz": rate["mean_hz"] >= RATE_MIN_HZ,
              "hover_rms_lt_0p1m": err is not None and err["rms_3d_m"] < RMS_MAX_M}
    return {"checks": checks, "pass": all(checks.values())}


# ---------------------------------------------------------------- ROS node (container only)

def run(out: Path) -> int:
    import rclpy
    from rclpy.node import Node
    from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLandDetected,
                              VehicleOdometry, VehicleStatus)

    class Hover(Node):
        def __init__(self):
            super().__init__("x500_stock_hover")
            qos = I.px4_qos()
            self.topics = {"odom": I.msg_topic("/fmu/out/vehicle_odometry", VehicleOdometry),
                           "status": I.msg_topic("/fmu/out/vehicle_status", VehicleStatus),
                           "land": I.msg_topic("/fmu/out/vehicle_land_detected", VehicleLandDetected),
                           "ocm": I.msg_topic("/fmu/in/offboard_control_mode", OffboardControlMode),
                           "sp": I.msg_topic("/fmu/in/trajectory_setpoint", TrajectorySetpoint),
                           "cmd": I.msg_topic("/fmu/in/vehicle_command", VehicleCommand)}
            self.create_subscription(VehicleOdometry, self.topics["odom"], self.on_odom, qos)
            self.create_subscription(VehicleStatus, self.topics["status"], self.on_status, qos)
            self.create_subscription(VehicleLandDetected, self.topics["land"], self.on_land, qos)
            self.pub_ocm = self.create_publisher(OffboardControlMode, self.topics["ocm"], qos)
            self.pub_sp = self.create_publisher(TrajectorySetpoint, self.topics["sp"], qos)
            self.pub_cmd = self.create_publisher(VehicleCommand, self.topics["cmd"], qos)
            self.VehicleCommand = VehicleCommand
            self.odom: list[tuple] = []          # (px4 t_us, wall s, x, y, z, vx, vy, vz, yaw)
            self.status = None
            self.landed = None
            self.target = None                   # NED hover point
            self.yaw_sp = float("nan")
            self.phase = "wait_odometry"
            self.phase_t0 = time.monotonic()
            self.events: list[dict] = []
            self.hover_from_us = None
            self.result = None
            self.last_cmd_wall = 0.0
            self.create_timer(1.0 / SETPOINT_HZ, self.tick)

        # -- callbacks
        def on_odom(self, m):
            yaw = I.yaw_from_q_ned(m.q) if not math.isnan(m.q[0]) else float("nan")
            self.odom.append((int(m.timestamp), time.monotonic(), *map(float, m.position), *map(float, m.velocity), yaw))

        def on_status(self, m):
            self.status = m

        def on_land(self, m):
            self.landed = bool(m.landed)

        # -- helpers
        def now_us(self) -> int:
            return self.odom[-1][0] if self.odom else 0

        def goto(self, phase: str):
            self.events.append({"phase": phase, "px4_t_s": self.now_us() * 1e-6, "wall_s": time.monotonic()})
            self.get_logger().info(f"phase -> {phase}")
            self.phase, self.phase_t0 = phase, time.monotonic()

        def command(self, cmd: int, p1: float = 0.0, p2: float = 0.0):
            self.pub_cmd.publish(I.vehicle_command(self.VehicleCommand, cmd, self.now_us(), p1, p2))

        def stream_setpoint(self):
            o = OffboardControlMode()
            o.timestamp = self.now_us()
            o.position = True
            self.pub_ocm.publish(o)
            s = TrajectorySetpoint()
            s.timestamp = self.now_us()
            s.position = [float(v) for v in self.target]
            s.velocity = [float("nan")] * 3
            s.acceleration = [float("nan")] * 3
            s.jerk = [float("nan")] * 3
            s.yaw = self.yaw_sp
            s.yawspeed = float("nan")
            self.pub_sp.publish(s)

        def finish(self, outcome: str, reason: str = ""):
            self.result = {"outcome": outcome, "reason": reason}
            self.goto("done")

        def timed_out(self) -> bool:
            return time.monotonic() - self.phase_t0 > TIMEOUTS_S.get(self.phase, 1e9)

        # -- state machine, 50 Hz
        def tick(self):
            p = self.phase
            if p == "done":
                return
            if p != "wait_odometry" and self.target is not None and p not in ("land", "wait_disarm"):
                self.stream_setpoint()
            if p == "wait_odometry":
                if len(self.odom) >= 10:
                    last = self.odom[-1]
                    self.target = np.array([last[2], last[3], last[4] - HOVER_ALT_M])
                    self.yaw_sp = I.wrap_pi(last[8])
                    self.goto("preflight")
                elif time.monotonic() - self.phase_t0 > TIMEOUTS_S["odometry"]:
                    self.finish("incomplete", "no odometry: agent not connected")
            elif p == "preflight":
                if self.status is not None and self.status.pre_flight_checks_pass and time.monotonic() - self.phase_t0 > 1.0:
                    self.goto("offboard_arm")
                elif time.monotonic() - self.phase_t0 > TIMEOUTS_S["preflight"]:
                    self.finish("incomplete", "pre-flight checks did not pass")
            elif p == "offboard_arm":
                st = self.status
                if st is not None and st.nav_state == I.NAV_STATE_OFFBOARD and st.arming_state == I.ARMING_STATE_ARMED:
                    self.goto("settle")
                elif self.timed_out():
                    self.finish("incomplete", f"offboard/arm not reached (nav_state "
                                f"{getattr(st, 'nav_state', None)}, arming_state {getattr(st, 'arming_state', None)})")
                elif time.monotonic() - self.last_cmd_wall > 1.0:
                    self.last_cmd_wall = time.monotonic()
                    self.command(I.CMD_DO_SET_MODE, 1.0, I.PX4_CUSTOM_MAIN_MODE_OFFBOARD)
                    self.command(I.CMD_COMPONENT_ARM_DISARM, 1.0)
            elif p == "settle":
                # 10 s of history at PX4's 100 Hz: settled() needs a span longer than the 2 s hold window
                # (200 samples span only 1.99 s; first stock run, 2026-11-23).
                a = np.array([r[:8] for r in self.odom[-1000:]], dtype=float)
                if settled(a[:, 0], a[:, 2:5], a[:, 5:8], self.target):
                    self.hover_from_us = self.now_us()
                    self.goto("hover")
                elif self.timed_out():
                    self.finish("incomplete", "did not settle within 0.1 m / 0.1 m/s")
            elif p == "hover":
                if (self.now_us() - self.hover_from_us) * 1e-6 >= HOVER_S:
                    self.goto("land")
                    self.command(I.CMD_NAV_LAND)
            elif p == "land":
                st = self.status
                if self.landed and st is not None and st.arming_state == I.ARMING_STATE_DISARMED:
                    self.finish("complete")
                elif self.timed_out():
                    self.finish("incomplete", "landing/disarm not confirmed")
                elif time.monotonic() - self.last_cmd_wall > 2.0 and st is not None and st.nav_state == I.NAV_STATE_OFFBOARD:
                    self.last_cmd_wall = time.monotonic()
                    self.command(I.CMD_NAV_LAND)

    rclpy.init()
    node = Hover()
    try:
        while rclpy.ok() and node.phase != "done":
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        odom = np.array([r for r in node.odom], dtype=float) if node.odom else np.zeros((0, 9))
        hover = None
        if node.hover_from_us is not None and odom.size:
            w = (odom[:, 0] >= node.hover_from_us) & (odom[:, 0] <= node.hover_from_us + HOVER_S * 1e6)
            if w.sum() > 0:
                hover = hover_errors(odom[w, 2:5], node.target)
                hover["samples"] = int(w.sum())
                hover["odometry_rate_px4_time"] = rate_hz(odom[w, 0])
        rate_px4 = rate_hz(odom[:, 0]) if odom.size else rate_hz(np.zeros(0))
        rate_wall = rate_hz(odom[:, 1] * 1e6) if odom.size else rate_hz(np.zeros(0))
        v = verdict(rate_px4, hover)
        res = {"label": "SITL, PX4 v1.17.0 stock gz_x500 (not the mockup), S0 stock check",
               "result": node.result or {"outcome": "interrupted"}, **v,
               "odometry_rate_px4_time": rate_px4, "odometry_rate_wall_time": rate_wall,
               "hover": hover, "target_ned_m": None if node.target is None else [float(x) for x in node.target],
               "yaw_setpoint_rad": node.yaw_sp, "topics": node.topics, "events": node.events,
               "rule": {"rate_min_hz": RATE_MIN_HZ, "hover_rms_max_m": RMS_MAX_M, "hover_s": HOVER_S,
                        "alt_m": HOVER_ALT_M}}
        (out / "hover_result.json").write_text(json.dumps(res, indent=1, default=float))
        np.savetxt(out / "odometry.csv", odom, delimiter=",", fmt="%.6f",
                   header="px4_t_us,wall_s,x_ned,y_ned,z_ned,vx,vy,vz,yaw_ned", comments="")
        print(json.dumps({k: res[k] for k in ("result", "checks", "pass")}, indent=1))
        node.destroy_node()
        rclpy.shutdown()
    if (node.result or {}).get("outcome") != "complete":
        return 2
    return 0 if v["pass"] else 1


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    return run(out)


if __name__ == "__main__":
    sys.exit(main())
