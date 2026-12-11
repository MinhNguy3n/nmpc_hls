"""Desk mocap: a fixed external-vision pose, published from the KV260 (go-cube-supervisor-desk 2.2, 2026-12-11).

Label: bench, CubePilot Cube Orange+ on the desk, no motors or ESCs, PX4 v1.17.0: supervisor and failsafe desk test.
Runs ON THE BOARD as user ubuntu, no sudo, Humble rclpy, on loopback (ROS_LOCALHOST_ONLY=1 and the node's Fast DDS
profile, set by sup_board.sh). It is the first piece of plan step 7's mocap -> board -> PX4 path: the pose comes from
a Source (here FixedSource); an OptiTrack source replaces it later, with everything else unchanged.

Publishes at --rate Hz (default 50: the lower end of real_link_plan.md §4's 50-100 Hz for this stream, ~6.5 kB/s of
up-link next to the node's ~6.4 kB/s measured in G3):
  /fmu/in/vehicle_visual_odometry  px4_msgs/VehicleOdometry (v1.17.0, msg/versioned/VehicleOdometry.msg, version 0):
                                   pose_frame NED, q FRD->NED (w, x, y, z), velocity and angular velocity NaN (EV
                                   position and yaw only), position/orientation variances from --pos-std/--yaw-std.
                                   timestamp = timestamp_sample = the capture time on the board's system clock (us).
                                   With UXRCE_DDS_SYNCT = 1 PX4's client maps both to PX4 time: min(t - time_offset,
                                   now), 0 -> receive time (Tools/msg/templates/ucdr/msg.h.em:167-169 at d6f12ad) -
                                   the same timesync the node's /fmu/out timestamps already pass through.
  /x500/mocap_pose                 geometry_msgs/PoseStamped, arena ENU, header.stamp = the capture time: what the
                                   node's freshness check reads (supervisor T_FRESH 0.1 s; vehicle.hpp sv::T_FRESH).
Injections (each logged with its actual start and end wall times; relative to the anchor):
  --cut A:D            no frames (neither topic) for D s from A s after the anchor (the stale / EV-loss test)
  --drift A:D:VE,VN,VU the pose moves at (VE, VN, VU) m/s ENU for D s from A s, then holds the offset (geofence)
  --anchor start|signal: the anchor is this tool's start, or the first SIGUSR1 (sup_board.sh sends it when the node
                       prints "phase active"), so the windows sit in the node's active phase whatever preflight took.
Also MONITORS PX4 (read only): vehicle_status (nav_state, arming_state, failsafe), vehicle_land_detected,
failsafe_flags (offboard lost) and vehicle_command_ack, logged on change with the board's receive time - PX4's side of
the sequence even when the node is gone (T3). The latest state is mirrored in --state-file (one line, tmpfs) for
sup_board.sh's waits.
Writes at exit into --out: desk_mocap.json (config, anchor, windows, counts), frames.csv, px4_monitor.csv.

    python3 desk_mocap.py --pose start|desk [--ref R1] [--rate 50] [--cut A:D] [--drift A:D:VE,VN,VU]
        [--anchor start|signal] [--max-s 600] --out DIR [--state-file /dev/shm/desk_mocap.state]
"""

from __future__ import annotations

import argparse
import json
import math
import signal
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "sitl"))
import references as REF  # noqa: E402
import state_bridge as B  # noqa: E402

LABEL = ("bench, CubePilot Cube Orange+ on the desk, no motors or ESCs, PX4 v1.17.0: supervisor and failsafe desk test")
EV_FIELDS = ("timestamp", "timestamp_sample", "pose_frame", "position", "q", "velocity_frame", "velocity",
             "angular_velocity", "position_variance", "orientation_variance", "velocity_variance", "reset_counter",
             "quality")
POSE_FRAME_NED, VELOCITY_FRAME_NED = 1, 1   # VehicleOdometry.POSE_FRAME_NED, VELOCITY_FRAME_NED (v1.17.0)


# ------------------------------------------------------------------------------------------------ the pose source
START_DZ = 0.05   # m: pose 'start' sits this far BELOW the node's p_start (H1, from the PX4 v1.17.0 source)


class FixedSource:
    """A fixed arena pose (ENU position, ENU yaw).
    'start': the node's p_start (node_core.cpp: ref_p(r2, 0), ref_yaw(0)) lowered by START_DZ = 5 cm. Why: PX4's
      position controller starts a takeoff only while the setpoint is ABOVE the estimate (MulticopterPositionControl.cpp
      :470, strict <); with the pose exactly at p_start it forces zero thrust (:512-519), the land detector stays
      'landed', no takeoff is detected, and commander auto-disarms COM_SPOOLUP_TIME + COM_DISARM_PRFLT = 11 s after
      arming (Commander.cpp:2294-2304), in the middle of the node's run. 5 cm below makes the takeoff deterministic,
      and it is inside the node's settle tolerance (SETTLE_POS 0.10 m), so the node still settles and reaches active.
    'desk': the same x, y and yaw at z = 0 (the Cube on the desk): the takeoff never settles (1.5 m away)."""

    def __init__(self, pose: str, ref: str = "R1"):
        r = REF.ref_at(ref, 0.0, "tangent")
        p = [float(v) for v in r.p]
        if pose == "desk":
            p[2] = 0.0
        elif pose == "start":
            p[2] -= START_DZ
        else:
            raise ValueError(f"unknown pose {pose!r} (start | desk)")
        self.name, self.p, self.yaw = pose, p, float(r.yaw)

    def pose(self, t_capture: float):
        return list(self.p), self.yaw


# ------------------------------------------------------------------------------------------------ the injections
def parse_window(s: str, kind: str) -> dict:
    parts = s.split(":")
    if kind == "cut" and len(parts) == 2:
        a, d = float(parts[0]), float(parts[1])
        v = None
    elif kind == "drift" and len(parts) == 3:
        a, d = float(parts[0]), float(parts[1])
        v = [float(x) for x in parts[2].split(",")]
        if len(v) != 3:
            raise ValueError(f"--drift {s}: three velocity components (VE,VN,VU)")
    else:
        raise ValueError(f"--{kind} {s}: expected " + ("A:D" if kind == "cut" else "A:D:VE,VN,VU"))
    if a < 0 or d <= 0:
        raise ValueError(f"--{kind} {s}: A >= 0 and D > 0")
    return {"kind": kind, "a": a, "d": d, "v": v, "started_wall": None, "ended_wall": None}


class Schedule:
    def __init__(self, windows: list[dict]):
        self.windows = windows

    def cut(self, t_rel: float | None) -> bool:
        return t_rel is not None and any(w["kind"] == "cut" and w["a"] <= t_rel < w["a"] + w["d"]
                                         for w in self.windows)

    def offset(self, t_rel: float | None) -> list[float]:
        o = [0.0, 0.0, 0.0]
        if t_rel is None:
            return o
        for w in self.windows:
            if w["kind"] == "drift":
                s = min(max(t_rel - w["a"], 0.0), w["d"])
                for i in range(3):
                    o[i] += w["v"][i] * s
        return o

    def mark(self, t_rel: float | None, wall: float) -> list[str]:
        """Record each window's actual start and end (the first frame time at or after its edges)."""
        out = []
        if t_rel is None:
            return out
        for w in self.windows:
            if w["started_wall"] is None and t_rel >= w["a"]:
                w["started_wall"] = wall
                out.append(f"{w['kind']} start (a {w['a']} s, d {w['d']} s)")
            if w["ended_wall"] is None and w["started_wall"] is not None and t_rel >= w["a"] + w["d"]:
                w["ended_wall"] = wall
                out.append(f"{w['kind']} end")
        return out


# ------------------------------------------------------------------------------------------------ the messages
def ev_fields(p_enu, yaw_enu: float, t_capture_us: int, pos_std: float, yaw_std: float) -> dict:
    """VehicleOdometry fields (PX4 v1.17.0) for an EV pose: NED position, q FRD->NED, velocity NaN."""
    q_enu = [math.cos(yaw_enu / 2), 0.0, 0.0, math.sin(yaw_enu / 2)]       # FLU -> ENU, yaw only (level)
    p_ned, q_ned = B.enu_pose_to_ned(p_enu, q_enu)
    nan3 = [float("nan")] * 3
    return {"timestamp": int(t_capture_us), "timestamp_sample": int(t_capture_us), "pose_frame": POSE_FRAME_NED,
            "position": [float(v) for v in p_ned], "q": [float(v) for v in q_ned],
            "velocity_frame": VELOCITY_FRAME_NED, "velocity": nan3, "angular_velocity": nan3,
            "position_variance": [float(pos_std) ** 2] * 3, "orientation_variance": [float(yaw_std) ** 2] * 3,
            "velocity_variance": nan3, "reset_counter": 0, "quality": 0}


def pose_fields(p_enu, yaw_enu: float, t_capture: float) -> dict:
    sec = int(math.floor(t_capture))
    return {"sec": sec, "nanosec": int(round((t_capture - sec) * 1e9)) % 1000000000, "p": [float(v) for v in p_enu],
            "q": [math.cos(yaw_enu / 2), 0.0, 0.0, math.sin(yaw_enu / 2)]}


def frame(src, sched: Schedule, t_capture: float, t_rel: float | None):
    """The frame at t_capture, or None inside a cut."""
    if sched.cut(t_rel):
        return None
    p, yaw = src.pose(t_capture)
    o = sched.offset(t_rel)
    return [p[i] + o[i] for i in range(3)], yaw


# ------------------------------------------------------------------------------------------------ the PX4 monitor
MONITOR_HEADER = "wall,kind,v1,v2,v3,px4_timestamp_us,v5,v6\n"


def attach_monitor(node, mon: list, now, state_file: str = ""):
    """Read-only subscriptions to PX4's vehicle_status, vehicle_land_detected, failsafe_flags and vehicle_command_ack
    on NODE; a row [now(), kind, ...] is appended to MON on each change (every ack); the latest state is mirrored in
    STATE_FILE as one line. Shared with sitl/sup_inject.py (the SITL rehearsal, sim time)."""
    from px4_msgs.msg import FailsafeFlags, VehicleCommandAck, VehicleLandDetected, VehicleStatus
    import px4_iface as I
    last = {}

    def record(kind, key, row):
        if last.get(kind) == key:
            return
        last[kind] = key
        mon.append([now(), kind] + row)
        if state_file:
            def g(k, i):
                v = last.get(k)
                return "none" if v is None else int(v[i])
            Path(state_file).write_text(f"nav {g('status', 0)} arming {g('status', 1)} landed {g('land', 0)} "
                                        f"offboard_lost {g('fs', 0)} lpos_invalid {g('fs', 1)} \n")

    q = I.px4_qos()
    # rclpy: create_subscription(msg_type, topic, callback, qos_profile)
    node.create_subscription(VehicleStatus, I.msg_topic("/fmu/out/vehicle_status", VehicleStatus), lambda m: record(
        "status", (m.nav_state, m.arming_state, m.failsafe),
        [m.nav_state, m.arming_state, int(m.failsafe), m.timestamp, m.nav_state_timestamp, m.latest_disarming_reason]),
        q)
    node.create_subscription(VehicleLandDetected, I.msg_topic("/fmu/out/vehicle_land_detected", VehicleLandDetected),
                             lambda m: record("land", (m.landed, m.maybe_landed, m.ground_contact),
                                              [int(m.landed), int(m.maybe_landed), int(m.ground_contact), m.timestamp,
                                               0, 0]), q)
    node.create_subscription(FailsafeFlags, I.msg_topic("/fmu/out/failsafe_flags", FailsafeFlags),
                             lambda m: record("fs", (m.offboard_control_signal_lost, m.local_position_invalid),
                                              [int(m.offboard_control_signal_lost), int(m.local_position_invalid), 0,
                                               m.timestamp, 0, 0]), q)
    node.create_subscription(VehicleCommandAck, I.msg_topic("/fmu/out/vehicle_command_ack", VehicleCommandAck),
                             lambda m: mon.append([now(), "ack", m.command, m.result, m.result_param1, m.timestamp,
                                                   0, 0]), q)
    return last


def write_monitor(path: Path, mon: list):
    with open(path, "w") as fh:
        fh.write(MONITOR_HEADER)
        fh.writelines(",".join(str(v) for v in r) + "\n" for r in mon)


# ------------------------------------------------------------------------------------------------ the ROS shell
def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--pose", required=True, choices=("start", "desk"))
    ap.add_argument("--ref", default="R1")
    ap.add_argument("--rate", type=float, default=50.0)
    ap.add_argument("--pos-std", type=float, default=0.01, help="m, declared in position_variance (default 0.01)")
    ap.add_argument("--yaw-std", type=float, default=0.02, help="rad, declared in orientation_variance (0.02)")
    ap.add_argument("--cut", action="append", default=[])
    ap.add_argument("--drift", action="append", default=[])
    ap.add_argument("--anchor", choices=("start", "signal"), default="start")
    ap.add_argument("--max-s", type=float, default=600.0)
    ap.add_argument("--out", required=True)
    ap.add_argument("--state-file", default="")
    a = ap.parse_args(argv)
    if not 1.0 <= a.rate <= 200.0:
        ap.error("--rate between 1 and 200 Hz")
    windows = [parse_window(s, "cut") for s in a.cut] + [parse_window(s, "drift") for s in a.drift]
    sched, src = Schedule(windows), FixedSource(a.pose, a.ref)

    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped
    from px4_msgs.msg import VehicleOdometry
    import px4_iface as I

    t0 = time.time()
    st = {"anchor": t0 if a.anchor == "start" else None, "stop": False}
    events, frames, mon = [], [], []

    def ev(msg: str):
        w = time.time()
        events.append([w, msg])
        print(f"desk_mocap {time.strftime('%H:%M:%S', time.localtime(w))} {msg}", flush=True)

    def on_usr1(*_):
        if st["anchor"] is None:
            st["anchor"] = time.time()
            ev("anchor (SIGUSR1)")

    def on_stop(*_):
        st["stop"] = True

    signal.signal(signal.SIGUSR1, on_usr1)
    signal.signal(signal.SIGTERM, on_stop)
    signal.signal(signal.SIGINT, on_stop)

    class DeskMocap(Node):
        def __init__(self):
            super().__init__("x500_desk_mocap")
            q = I.px4_qos()
            self.pub_ev = self.create_publisher(VehicleOdometry, I.msg_topic("/fmu/in/vehicle_visual_odometry",
                                                                             VehicleOdometry), q)
            self.pub_pose = self.create_publisher(PoseStamped, "/x500/mocap_pose", 20)
            attach_monitor(self, mon, time.time, a.state_file)
            self.create_timer(1.0 / a.rate, self.tick)

        def tick(self):
            now = time.time()
            t_rel = None if st["anchor"] is None else now - st["anchor"]
            for msg in sched.mark(t_rel, now):
                ev(msg)
            f = frame(src, sched, now, t_rel)
            if f is None:
                frames.append([now, -1.0 if t_rel is None else t_rel, 0, math.nan, math.nan, math.nan])
                return
            p, yaw = f
            e = ev_fields(p, yaw, int(now * 1e6), a.pos_std, a.yaw_std)
            m = VehicleOdometry()
            for k in EV_FIELDS:
                setattr(m, k, e[k])
            self.pub_ev.publish(m)
            pf = pose_fields(p, yaw, now)
            ps = PoseStamped()
            ps.header.frame_id = "arena"
            ps.header.stamp.sec, ps.header.stamp.nanosec = pf["sec"], pf["nanosec"]
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = pf["p"]
            ps.pose.orientation.w, ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z = pf["q"]
            self.pub_pose.publish(ps)
            frames.append([now, -1.0 if t_rel is None else t_rel, 1, p[0], p[1], p[2]])

    rclpy.init()
    node = DeskMocap()
    ev(f"start: pose {a.pose} {src.p} yaw {src.yaw:.4f} (ENU), {a.rate} Hz, anchor {a.anchor}, windows "
       + json.dumps([{k: w[k] for k in ('kind', 'a', 'd', 'v')} for w in windows]))
    try:
        while rclpy.ok() and not st["stop"] and time.time() - t0 < a.max_s:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        ev("stop" + (" (max-s)" if time.time() - t0 >= a.max_s else ""))
        out = Path(a.out)
        out.mkdir(parents=True, exist_ok=True)
        with open(out / "frames.csv", "w") as fh:
            fh.write("wall,t_rel,published,p_e,p_n,p_u\n")
            fh.writelines(",".join(repr(v) for v in r) + "\n" for r in frames)
        write_monitor(out / "px4_monitor.csv", mon)
        n_pub = sum(1 for r in frames if r[2])
        (out / "desk_mocap.json").write_text(json.dumps(
            {"label": LABEL, "pose": a.pose, "ref": a.ref, "p_enu": src.p, "yaw_enu": src.yaw, "rate_hz": a.rate,
             "pos_std": a.pos_std, "yaw_std": a.yaw_std, "anchor_mode": a.anchor, "anchor_wall": st["anchor"],
             "start_wall": t0, "windows": windows, "frames": len(frames), "published": n_pub,
             "cut_frames": len(frames) - n_pub, "monitor_rows": len(mon), "events": events}, indent=1))
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
