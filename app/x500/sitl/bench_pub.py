#!/usr/bin/env python3
"""The vehicle-rate bench's input side on the board (2026-12-07, go-callbacks-vehicle-bench section 3): it stands in
for the uXRCE-DDS agent. It plays a recorded HIL W8 flight (bench_inputs.py file) in real time (RTF 1), re-stamped
to this machine's wall clock, so the node on system time (arena_node.py --system-time) gets the vehicle's message
rates: /fmu/out/vehicle_odometry 100 Hz, vehicle_local_position 50 Hz, vehicle_status and failsafe_flags 2 Hz,
vehicle_land_detected 1 Hz. The mocap pose (100 Hz) comes from the PC (bench_mocap.py), aligned through /bench/sync.
Its sink counts what the node publishes on /fmu/in/* (nothing else consumes it: no PX4, no plant, no vehicle).

Safety: it refuses (exit 2) if a uXRCE-DDS agent runs, or if any /fmu/in/* subscriber is visible before its own sink
exists (a PX4 or agent somewhere on the network would take the node's setpoints).

    python3 bench_pub.py INPUT.npz --out DIR [--ready-file F] [--wait-node 120]
                         [--sysid N] [--no-mocap] [--timesync HZ] [--loop N]
      writes DIR/bench_pub.json (achieved rates, lateness, the sink's counts) and DIR/bench_pub.npz

Step-4 rehearsal options (go-step4-lab 2.2: a dry run on the board with no Pixhawk and no PC, localhost-only):
  --sysid N      vehicle_status.system_id (the 6C has 2; default 1, as before)
  --no-mocap     do not wait for the PC's mocap publisher (step 4 has no mocap)
  --timesync HZ  also publish /fmu/out/timesync_status at HZ (PX4's export is rate-limited to 10 Hz): a synthetic one
                 (estimated offset 0, RTT 4 ms), so that the node's subscription is exercised
  --loop N       play the input N times back to back (each about 62 s), for a dry run longer than one input
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import px4_iface as I  # noqa: E402
import state_bridge as B  # noqa: E402


def agent_running() -> str:
    r = subprocess.run(["pgrep", "-af", "[M]icroXRCEAgent|[m]icro-xrce-dds-agent|[m]icroxrce"], capture_output=True,
                       text=True)
    return r.stdout.strip()


def cpu_times():
    v = [int(x) for x in Path("/proc/stat").read_text().split("\n", 1)[0].split()[1:]]
    return sum(v), v[3] + (v[4] if len(v) > 4 else 0)


def node_pid() -> int | None:
    for d in Path("/proc").iterdir():
        if d.name.isdigit():
            try:
                cl = (d / "cmdline").read_bytes()
                if (b"arena_node.py" in cl or b"x500_node" in cl) and d.name != str(os.getpid()):
                    return int(d.name)
            except OSError:
                pass
    return None


def rss_kb(pid: int) -> int:
    try:
        for ln in Path(f"/proc/{pid}/status").read_text().splitlines():
            if ln.startswith("VmRSS:"):
                return int(ln.split()[1])
    except OSError:
        pass
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("input")
    ap.add_argument("--out", required=True)
    ap.add_argument("--ready-file", default=None, help="touched once the safety checks pass and the sink exists")
    ap.add_argument("--wait-node", type=float, default=120.0, help="s to wait for the node's odometry subscription")
    ap.add_argument("--lead-s", type=float, default=1.0, help="s between the node seen and the first message")
    ap.add_argument("--sysid", type=int, default=1, help="vehicle_status.system_id (the 6C: 2)")
    ap.add_argument("--no-mocap", action="store_true", help="do not wait for the PC's mocap publisher")
    ap.add_argument("--timesync", type=float, default=0.0, help="Hz of a synthetic /fmu/out/timesync_status (0: none)")
    ap.add_argument("--loop", type=int, default=1, help="play the input N times back to back")
    a = ap.parse_args(argv)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    ag = agent_running()
    if ag:
        print(f"REFUSED: a uXRCE-DDS agent runs on this machine:\n{ag}", flush=True)
        return 2
    zf = np.load(a.input)
    z = {k: zf[k] for k in zf.files}                          # (loaded once: NpzFile[...] reloads on every access)
    meta = json.loads(str(z["meta"]))
    if "odom_f" not in z:
        print("REFUSED: the input has no odom_f (rebuild it with bench_inputs.py)", flush=True)
        return 2

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String
    from px4_msgs.msg import (FailsafeFlags, OffboardControlMode, TimesyncStatus, TrajectorySetpoint, VehicleCommand,
                              VehicleLandDetected, VehicleLocalPosition, VehicleOdometry, VehicleStatus)
    rclpy.init()
    node = rclpy.create_node("bench_pub")
    q = I.px4_qos()
    T = {"odom": I.msg_topic("/fmu/out/vehicle_odometry", VehicleOdometry),
         "lpos": I.msg_topic("/fmu/out/vehicle_local_position", VehicleLocalPosition),
         "status": I.msg_topic("/fmu/out/vehicle_status", VehicleStatus),
         "fs": I.msg_topic("/fmu/out/failsafe_flags", FailsafeFlags),
         "land": I.msg_topic("/fmu/out/vehicle_land_detected", VehicleLandDetected)}
    t0 = time.monotonic()                                     # discovery, then the /fmu/in check (no sink yet)
    while time.monotonic() - t0 < 3.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    foreign = {t: node.count_subscribers(t) for t, _ in node.get_topic_names_and_types() if t.startswith("/fmu/in/")}
    foreign = {t: n for t, n in foreign.items() if n > 0}
    if foreign:
        print(f"REFUSED: /fmu/in/* subscribers are visible (a PX4 or agent on the network): {foreign}", flush=True)
        node.destroy_node()
        rclpy.shutdown()
        return 2
    pubs = {"odom": node.create_publisher(VehicleOdometry, T["odom"], q),
            "lpos": node.create_publisher(VehicleLocalPosition, T["lpos"], q),
            "status": node.create_publisher(VehicleStatus, T["status"], q),
            "fs": node.create_publisher(FailsafeFlags, T["fs"], q),
            "land": node.create_publisher(VehicleLandDetected, T["land"], q)}
    if a.timesync > 0:
        T["ts"] = I.msg_topic("/fmu/out/timesync_status", TimesyncStatus)
        pubs["ts"] = node.create_publisher(TimesyncStatus, T["ts"], q)
    sync = node.create_publisher(String, "/bench/sync", 10)
    sink = {}                                                 # topic -> receive times (monotonic)
    for cls, base in ((TrajectorySetpoint, "/fmu/in/trajectory_setpoint"),
                      (OffboardControlMode, "/fmu/in/offboard_control_mode"),
                      (VehicleCommand, "/fmu/in/vehicle_command")):
        topic = I.msg_topic(base, cls)
        sink[topic] = []
        node.create_subscription(cls, topic, lambda m, t=topic: sink[t].append(time.monotonic()), q)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    # (2026-12-07, after board session 1: building the messages during playback could not keep 150+ /s on the A53;
    # the playback fell 69 s behind) every message is built here, before "ready"; playback only sets the
    # timestamps (recorded time + offset) and publishes
    ev = []
    for kind, order in (("odom", 1), ("lpos", 2), ("status", 3), ("fs", 4), ("land", 5)):
        ev += [(float(t), order, kind, i) for i, t in enumerate(z[kind][:, 0])]
    ev.sort()
    nan3, nan4 = np.full(3, np.nan, np.float32), np.full(4, np.nan, np.float32)
    built = []                                               # (t_pub, kind, msg, recorded stamps: (ts, ts_sample))
    t_b = time.monotonic()
    for t, _, kind, i in ev:
        r = z[kind][i]
        if kind == "odom":
            if r[3] > 0.5 and np.all(np.isfinite(r[4:16])):
                f_ = z["odom_f"][i]                                 # (bench_inputs.py: state_to_odometry, float32)
                msg = VehicleOdometry(pose_frame=B.POSE_FRAME_NED, position=f_[0:3].copy(), q=f_[3:7].copy(),
                                      velocity_frame=B.VEL_FRAME_NED, velocity=f_[7:10].copy(),
                                      angular_velocity=f_[10:13].copy())
            else:
                msg = VehicleOdometry(pose_frame=B.POSE_FRAME_NED, position=nan3, q=nan4, velocity_frame=B.VEL_FRAME_NED,
                                      velocity=nan3, angular_velocity=nan3)
            st_ = (r[1], r[2])
        elif kind == "lpos":
            msg = VehicleLocalPosition(ax=float(r[2]), ay=float(r[3]), az=float(r[4]), xy_valid=True, z_valid=True,
                                       v_xy_valid=True, v_z_valid=True)
            st_ = (r[1], r[1])
        elif kind == "status":
            msg = VehicleStatus(nav_state=int(r[1]), arming_state=int(r[2]), failsafe=bool(r[3]), system_id=a.sysid,
                                component_id=1,
                                pre_flight_checks_pass=True)
            st_ = (r[0], None)
        elif kind == "fs":
            msg = FailsafeFlags(offboard_control_signal_lost=bool(r[1]), local_position_invalid=bool(r[2]))
            st_ = (r[0], None)
        else:
            msg = VehicleLandDetected(landed=bool(r[1]))
            st_ = (r[0], None)
        built.append((t, kind, msg, st_))
    if a.timesync > 0:                                       # synthetic: PX4's Timesync fields, offset 0, RTT 4 ms
        for t in np.arange(built[0][0], meta["t_end"], 1.0 / a.timesync):
            built.append((float(t), "ts", TimesyncStatus(source_protocol=2, estimated_offset=0, observed_offset=0,
                                                         round_trip_time=4000), (float(t), None)))
        built.sort(key=lambda e: e[0])
    if a.loop > 1:                                           # back to back, one 10 ms period apart (re-stamped as one)
        span = meta["t_end"] - built[0][0] + 0.01
        built = [(t + k * span, kind, msg, (ts_ + k * span, None if tss_ is None else tss_ + k * span))
                 for k in range(a.loop) for (t, kind, msg, (ts_, tss_)) in built]
    print(f"bench_pub: {len(built)} messages built in {time.monotonic() - t_b:.1f} s (sysid {a.sysid}, timesync "
          f"{a.timesync} Hz, loop {a.loop})", flush=True)
    t_w = time.monotonic()                                   # the PC's mocap publisher must be visible (same domain)
    while not a.no_mocap and node.count_publishers("/x500/mocap_pose") < 1:
        if time.monotonic() - t_w > 20.0:
            print("REFUSED: no /x500/mocap_pose publisher visible: start bench_mocap.sh on the PC (ROS_DOMAIN_ID 42)",
                  flush=True)
            ex.shutdown()
            rclpy.shutdown()
            return 2
        time.sleep(0.2)
    if a.ready_file:
        Path(a.ready_file).touch()
    print(f"bench_pub: safety checks passed, {'no mocap (--no-mocap)' if a.no_mocap else 'mocap publisher visible'};"
          f" waiting for the node on {T['odom']}", flush=True)
    t_w = time.monotonic()
    while node.count_subscribers(T["odom"]) < 1:
        if time.monotonic() - t_w > a.wait_node:
            print("bench_pub: no node subscribed within the wait; stopping", flush=True)
            ex.shutdown()
            rclpy.shutdown()
            return 3
        time.sleep(0.1)

    tr0 = built[0][0]
    m0 = time.monotonic() + a.lead_s                          # the first message's monotonic time
    w0 = time.time() + (m0 - time.monotonic())                # ... and its wall (system) time
    off = w0 - tr0                                            # recorded time -> this machine's system time
    stop = {"flag": False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(flag=True))
    signal.signal(signal.SIGTERM, lambda *_: stop.update(flag=True))

    def sync_loop():
        while not stop["flag"]:
            m = String()
            m.data = json.dumps({"run": meta["run"], "t0_rec": tr0, "w0": w0, "board_time": time.time(),
                                 "t_end_rec": meta["t_end"], "pid": os.getpid()})
            sync.publish(m)
            time.sleep(0.5)
    threading.Thread(target=sync_loop, daemon=True).start()
    load = []                                                 # (t, cpu busy (all cores), node RSS kB) every 0.5 s

    def load_loop():
        pid, c0 = node_pid(), cpu_times()
        while not stop["flag"]:
            time.sleep(0.5)
            c1 = cpu_times()
            dt, di = c1[0] - c0[0], c1[1] - c0[1]
            c0 = c1
            load.append([time.monotonic(), 1.0 - di / dt if dt > 0 else 0.0, rss_kb(pid) if pid else 0])
    threading.Thread(target=load_loop, daemon=True).start()

    late = {k: [] for k in pubs}
    sent = {k: [] for k in pubs}
    print(f"bench_pub: playing {meta['run']} ({built[-1][0] - tr0:.1f} s) from {time.strftime('%H:%M:%S')}", flush=True)
    for t, kind, msg, (ts_, tss_) in built:
        if stop["flag"]:
            break
        target = m0 + (t - tr0)
        dt = target - time.monotonic()
        if dt > 0:
            time.sleep(dt)
        msg.timestamp = int(round((ts_ + off) * 1e6))
        if tss_ is not None:
            msg.timestamp_sample = int(round((tss_ + off) * 1e6))
        pubs[kind].publish(msg)
        now = time.monotonic()
        late[kind].append(now - target)
        sent[kind].append(now)
    while not stop["flag"]:                                   # until the bench script stops it (the node has ended)
        time.sleep(0.2)
    ex.shutdown()

    def rate(v):
        v = np.asarray(v)
        return float((len(v) - 1) / (v[-1] - v[0])) if len(v) > 1 else 0.0
    summ = {"label": "vehicle-rate bench, input side (bench_pub.py; replayed HIL W8 flight at RTF 1, no plant)",
            "input": meta, "offset_rec_to_system_s": off,
            "sent": {k: {"n": len(v), "rate_hz": rate(v),
                         "late_ms_p50": 1e3 * float(np.median(late[k])) if late[k] else None,
                         "late_ms_p99": 1e3 * float(np.percentile(late[k], 99)) if late[k] else None,
                         "late_ms_max": 1e3 * float(np.max(late[k])) if late[k] else None} for k, v in sent.items()},
            "sink": {t: {"n": len(v), "rate_hz": rate(v)} for t, v in sink.items()},
            "board_load": {"columns": "t_monotonic cpu_busy_frac(all cores) node_rss_kb", "ncpu": os.cpu_count(),
                           "cpu_busy_median": float(np.median([r[1] for r in load])) if load else None,
                           "cpu_busy_max": float(max(r[1] for r in load)) if load else None,
                           "node_rss_kb_max": int(max(r[2] for r in load)) if load else None}}
    (out / "bench_pub.json").write_text(json.dumps(summ, indent=1))
    np.savez_compressed(out / "bench_pub.npz", **{f"sent_{k}": np.array(v) for k, v in sent.items()},
                        **{f"late_{k}": np.array(v) for k, v in late.items()}, load=np.array(load, float),
                        **{"sink_" + t.strip("/").replace("/", "_"): np.array(v) for t, v in sink.items()})
    print(f"bench_pub: done; {json.dumps({k: round(v['rate_hz'], 1) for k, v in summ['sent'].items()})}", flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
