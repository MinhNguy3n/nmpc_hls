#!/usr/bin/env python3
"""The identity tape (go-cpp-node 2.2; docs/x500/cpp_node_plan.md section 2.7). Label: bench (PC, replayed inputs).

Runs the Python node (arena_node.py on fake_ros, the stub server) in LOCKSTEP on recorded inputs and records:
  OUT/tape.bin   every delivery to the node in order (time, the node's ROS time in ns, the message fields as the node
                 sees them), the stub server's config line and reply texts, the charges the node drew, its arguments
  OUT/py/        the Python node's own logs and arena.json, plus requests.txt (k, request text), x.npy (k, x sent) and
                 pubs.npy (every published TrajectorySetpoint, OffboardControlMode and VehicleCommand, in order;
                 PUB_COLUMNS)
x500_replay (app/x500/cpp) runs the C++ core on the tape; cpp_identity.py compares the two bit for bit.

Inputs:
  replay   a node_replay input (params/replay/*.npz): node_replay.Driver (from 2 s before the active phase; the node
           is put into active at the recorded time, as node_replay does)
  bench    a vehicle-rate bench input (params/bench/*.npz): BenchDriver below, the whole flight from preflight:
           odometry (its float32 fields), lpos, status, failsafe flags, land, mocap at their recorded times, the
           50 Hz stream and the 20 Hz tick on fixed grids; the stub answers tick k with the recorded HIL W8 run's
           reply k (the run named in the input's meta; the last one beyond it)
Perturbations (off-nominal paths; the same on both sides, recorded on the tape):
  --drop-odom rand:FRAC|tick:S   odometry messages dropped (node_replay's rule; seeded by --drop-seed): stale ticks,
                                 the N2b fallback, the stale-odometry stop
  --gap KIND:A:B                 no KIND (odom, lpos or mocap) message from A to B s after the recorded active start
                                 (repeatable): odom -> stale ticks, the stale-guard stop; lpos -> ax/ay stale, the N2b
                                 fallback; mocap -> the supervisor's mocap staleness stop (hold, then land: NAV_LAND)
  --timeout-ks K1,K2,...         the stub withholds the reply to tick k (the node's read times out: a HIL miss; the late
                                 reply is sent before the next one, as a late server would); 3 consecutive = the
                                 supervisor's deadline stop (with this option the node's own HIL limits apply, not
                                 node_replay's --hil-max-consecutive 100000)
Determinism: time.monotonic, as arena_node reads it, is the replay clock (the preflight's command throttle and the
240 s wall limit read it); the ROS clock is the replay clock (fake_ros).

    python3 cpp_tape.py replay INPUT.npz OUT [--node-args "..."]
    python3 cpp_tape.py bench INPUT.npz OUT [--node-args "..."]
    python3 cpp_tape.py export-replies INPUT.npz       (writes params/bench/bench_replies_<tag>.npz from the run's logs)
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import struct
import sys
import time as _time

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import fake_ros  # noqa: E402
import node_replay as NR  # noqa: E402

LOGS = Path.home() / "nmpc_sim" / "logs" / "x500_sitl"
PUB_COLUMNS = ("kind(1 setpoint, 2 offboard mode, 3 vehicle command) t timestamp | setpoint: position(3) velocity(3) "
               "acceleration(3) jerk(3) yaw yawspeed | offboard: position velocity acceleration attitude body_rate "
               "thrust_and_torque direct_actuator | command: command param1 param2 target_system target_component "
               "source_system source_component from_external; float32 fields as float32; NaN-padded to 20")
FLYING_ARGS = "--charge-fixed 0.042 --gc-pause-active --lean-callbacks"
EV = {"VehicleOdometry": 1, "VehicleLocalPosition": 2, "PoseStamped": 3, "stream": 4, "tick": 5, "VehicleStatus": 6,
      "VehicleLandDetected": 7, "FailsafeFlags": 8, "active": 20}


class TimeShim:
    """arena_node's `time` module with monotonic() served from the replay clock."""

    def __init__(self, drv):
        self.drv = drv

    def monotonic(self):
        return float(self.drv.t)

    def __getattr__(self, name):
        return getattr(_time, name)


def f32(v) -> float:
    return float(np.float32(v))


class Recorder:
    """The tape and the Python side's captures."""

    def __init__(self):
        self.ev = bytearray()
        self.replies = {}
        self.charges = []
        self.pubs = []
        self.cfg_line = ""

    def event(self, kind: int, t: float, now_ns: int, payload: bytes = b""):
        self.ev += struct.pack("<Bdq", kind, float(t), int(now_ns)) + payload

    def msg(self, kind: str, t: float, now_ns: int, m) -> None:
        k = EV[kind]
        if kind == "VehicleOdometry":
            p = struct.pack("<QQii", int(m.timestamp), int(m.timestamp_sample), int(m.pose_frame),
                            int(m.velocity_frame))
            p += struct.pack("<13d", *[float(v) for v in (*m.position, *m.q, *m.velocity, *m.angular_velocity)])
        elif kind == "VehicleLocalPosition":
            p = struct.pack("<QQ3d", int(m.timestamp), int(m.timestamp_sample), float(m.ax), float(m.ay), float(m.az))
        elif kind == "PoseStamped":
            p = struct.pack("<qq", int(m.header.stamp.sec), int(m.header.stamp.nanosec))
        elif kind == "VehicleStatus":
            p = struct.pack("<qqBBBB", int(m.nav_state), int(m.arming_state), int(bool(m.failsafe)),
                            int(bool(m.pre_flight_checks_pass)), int(getattr(m, "system_id", 1)),
                            int(getattr(m, "component_id", 1)))
        elif kind == "VehicleLandDetected":
            p = struct.pack("<B", int(bool(m.landed)))
        elif kind == "FailsafeFlags":
            p = struct.pack("<BB", int(bool(m.offboard_control_signal_lost)), int(bool(m.local_position_invalid)))
        else:
            raise ValueError(kind)
        self.event(k, t, now_ns, p)

    def hook(self, drv, node) -> None:
        """Wrap the node's publishers and its charge draw (after the node exists)."""
        def wrap(pub, kind):
            orig = pub.publish

            def publish(m):
                g = lambda f, n: [f32(v) for v in (np.full(n, np.nan) if getattr(m, f, None) is None  # noqa: E731
                                                   else np.asarray(getattr(m, f), np.float64).reshape(-1))]
                if kind == 1:
                    row = [1, drv.t, float(m.timestamp), *g("position", 3), *g("velocity", 3), *g("acceleration", 3),
                           *g("jerk", 3), f32(m.yaw), f32(m.yawspeed)]
                elif kind == 2:
                    row = [2, drv.t, float(m.timestamp), *[float(bool(getattr(m, f, False))) for f in (
                        "position", "velocity", "acceleration", "attitude", "body_rate", "thrust_and_torque",
                        "direct_actuator")]]
                else:
                    row = [3, drv.t, float(m.timestamp), float(m.command), f32(m.param1), f32(m.param2),
                           float(m.target_system), float(m.target_component), float(m.source_system),
                           float(m.source_component), float(bool(m.from_external))]
                self.pubs.append(row + [np.nan] * (20 - len(row)))
                return orig(m)
            pub.publish = publish
        wrap(node.pub_sp, 1)
        wrap(node.pub_ocm, 2)
        wrap(node.pub_cmd, 3)
        draw = node.delay.draw

        def rec_draw():
            v = draw()
            self.charges.append((float(v[0]), float(v[1])))
            return v
        node.delay.draw = rec_draw

    def write(self, path: Path, args: list, wall0: float) -> None:
        out = bytearray(b"X5TAPE1\n")
        s = "\x1f".join(args).encode()
        out += struct.pack("<BI", 30, len(s)) + s
        c = self.cfg_line.encode()
        out += struct.pack("<BI", 31, len(c)) + c
        out += struct.pack("<BI", 33, len(self.charges))
        for a, b in self.charges:
            out += struct.pack("<2d", a, b)
        out += struct.pack("<Bd", 34, float(wall0))
        for k, txt in sorted(self.replies.items()):
            b = txt.encode()
            out += struct.pack("<BqI", 32, int(k), len(b)) + b
        out += struct.pack("<B", 99)
        out += self.ev
        path.write_bytes(bytes(out))


class RecStub(NR.StubSocket):
    """node_replay's stub server; each reply text is recorded by k. replies: k -> row (k useq(75) J t_comp t_hw);
    a k beyond the recorded ones gets the last row (bench inputs)."""

    def __init__(self, replies, model, driver, rec: Recorder):
        super().__init__(replies, model, driver)
        self.recd = rec
        rec.cfg_line = self.out.decode().strip()
        self.last_k = max(self.rep)

    timeout_ks: set = set()
    pending = b""

    def sendall(self, data: bytes):
        k = next(iter(self.driver.node.inflight))
        if k not in self.rep:
            self.rep[k] = self.rep[self.last_k]
        n0 = len(self.out)
        super().sendall(data)
        txt = self.out[n0:]
        if k in self.timeout_ks:                       # withheld: the read times out; sent late, before the next
            self.out = self.out[:n0]
            self.pending += txt
            self.recd.replies[k] = "TIMEOUT"
        else:
            self.out = self.out[:n0] + self.pending + txt
            self.pending = b""
            self.recd.replies[k] = txt.decode()


class ReplayDriver(NR.Driver):
    """node_replay's lockstep driver, recording every delivery."""

    def __init__(self, inp: dict, rec: Recorder):
        super().__init__(inp, "lockstep", quiet=True)
        self.rec = rec
        self.wall0 = None                       # (NR: paced mode's anchor; None in lockstep)
        self.t_wall0 = self.t

    perturb: dict = {}

    def build(self):
        self.drop_odom, self.drop_seed = self.perturb.get("drop_odom"), self.perturb.get("drop_seed", 1)
        super().build()
        self.ev = perturb(self.ev, {k: v for k, v in self.perturb.items() if k == "gap"}, self.t_active)
        self.t = self.ev[0][0]

    def setup(self, node):
        super().setup(node)
        self.rec.hook(self, node)

    def spin_once(self, node):
        if self.node is None:
            self.setup(node)
        if self.i >= len(self.ev):
            node.finish("complete", "replay end")
            return
        t, _, kind, m = self.ev[self.i]
        self.i += 1
        self.t = t
        ns = self.now_ns()
        if kind == "active":
            rows = np.asarray(self.inp["stream0"], float)
            self.rec.event(20, t, ns, struct.pack("<II", *rows.shape) + rows.astype("<f8").tobytes())
            self.go_active()
        elif kind == "stream":
            self.rec.event(4, t, ns)
            self.timer[0.02]()
        elif kind == "tick":
            self.rec.event(5, t, ns)
            self.timer[0.05]()
            self.idle()
        else:
            self.rec.msg(kind, t, ns, m)
            self.subs[kind](m)


def perturb(ev: list, p: dict, t_active: float) -> list:
    """The --drop-odom (bench driver; node_replay applies its own) and --mocap-gap perturbations of an event list."""
    if p.get("drop_odom"):
        kind_, val = p["drop_odom"].split(":")
        odo = [i for i, e in enumerate(ev) if e[2] == "VehicleOdometry"]
        if kind_ == "rand":
            rng = np.random.default_rng(int(p.get("drop_seed", 1)))
            gone = set(np.array(odo)[rng.random(len(odo)) < float(val)].tolist())
        else:
            tt = np.array(sorted(e[0] for e in ev if e[2] == "tick"))
            gone = {i for i in odo if (lambda j: j > 0 and ev[i][0] - tt[j - 1] < float(val))(
                int(np.searchsorted(tt, ev[i][0], side="right")))}
        ev = [e for i, e in enumerate(ev) if i not in gone]
    names = {"odom": "VehicleOdometry", "lpos": "VehicleLocalPosition", "mocap": "PoseStamped"}
    for g in p.get("gap") or []:
        kind_, a, b = g.split(":")
        ev = [e for e in ev if not (e[2] == names[kind_] and t_active + float(a) <= e[0] < t_active + float(b))]
    return ev


class BenchDriver:
    """Lockstep over a vehicle-rate bench input: the whole flight (see the module doc)."""

    def __init__(self, inp: dict, rec: Recorder):
        self.inp, self.rec = inp, rec
        self.meta = json.loads(str(inp["meta"]))
        self.subs, self.timers = {}, []
        self.node, self.i = None, 0
        self.t = float(self.meta["t0"])
        self.t_wall0 = self.t
        self.stub = None
        self.cap_x = {}
        self.pub_log = None
        self.quiet = True
        self.perturb = {}

    def now_ns(self) -> int:
        return int(round(self.t * 1e9))

    def build(self):
        M = sys.modules["px4_msgs.msg"]
        G = sys.modules["geometry_msgs.msg"]
        ev = []
        for r, f in zip(self.inp["odom"], self.inp["odom_f"]):
            f = np.asarray(f, np.float32)
            ev.append((float(r[0]), 1, "VehicleOdometry", M.VehicleOdometry(
                pose_frame=1, position=f[0:3], q=f[3:7], velocity_frame=1, velocity=f[7:10], angular_velocity=f[10:13],
                timestamp=int(round(r[1] * 1e6)), timestamp_sample=int(round(r[2] * 1e6)))))
        for r in self.inp["lpos"]:
            ts = int(round(r[1] * 1e6))
            ev.append((float(r[0]), 2, "VehicleLocalPosition", M.VehicleLocalPosition(
                timestamp=ts, timestamp_sample=ts, ax=f32(r[2]), ay=f32(r[3]), az=f32(r[4]))))
        for r in self.inp["mocap"]:
            c = float(r[1])
            ev.append((float(r[0]), 3, "PoseStamped", G.PoseStamped(header=fake_ros.Msg(stamp=fake_ros.Msg(
                sec=int(c), nanosec=int(round((c - int(c)) * 1e9)))))))
        for r in self.inp["status"]:
            ev.append((float(r[0]), 0, "VehicleStatus", M.VehicleStatus(
                nav_state=int(r[1]), arming_state=int(r[2]), failsafe=bool(r[3]), pre_flight_checks_pass=True,
                system_id=int(self.perturb.get("sysid") or 1), component_id=1)))
        for r in self.inp["fs"]:
            ev.append((float(r[0]), 0, "FailsafeFlags", M.FailsafeFlags(
                offboard_control_signal_lost=bool(r[1]), local_position_invalid=bool(r[2]))))
        for r in self.inp["land"]:
            ev.append((float(r[0]), 0, "VehicleLandDetected", M.VehicleLandDetected(landed=bool(r[1]))))
        t0, t1 = float(self.meta["t0"]), float(self.meta["t_end"]) + 1.0
        ev += [(t0 + n * 0.02, 4, "stream", None) for n in range(int((t1 - t0) / 0.02) + 1)]
        ev += [(t0 + n * 0.05, 5, "tick", None) for n in range(int((t1 - t0) / 0.05) + 1)]
        ev.sort(key=lambda e: (e[0], e[1]))
        self.ev = perturb(ev, self.perturb, float(self.meta["phases"]["phase active"]))

    def setup(self, node):
        self.node = node
        self.timer = {round(p, 3): cb for p, cb in self.timers}
        self.build()
        orig = node.solver.send

        def send(x, xref, u_curr, warm):
            self.cap_x[next(iter(node.inflight))] = np.array(x, float)
            return orig(x, xref, u_curr, warm)
        node.solver.send = send
        self.rec.hook(self, node)

    def idle(self, limit: float = 2.0):
        t = _time.monotonic()
        while (not self.node.jobs.empty() or self.node.inflight) and _time.monotonic() - t < limit:
            _time.sleep(0.0002)

    def spin_once(self, node):
        if self.node is None:
            self.setup(node)
        if self.i >= len(self.ev):
            node.finish("complete", "replay end")
            return
        t, _, kind, m = self.ev[self.i]
        self.i += 1
        self.t = t
        ns = self.now_ns()
        if kind == "stream":
            self.rec.event(4, t, ns)
            self.timer[0.02]()
        elif kind == "tick":
            self.rec.event(5, t, ns)
            self.timer[0.05]()
            self.idle()
        else:
            self.rec.msg(kind, t, ns, m)
            self.subs[kind](m)


def replies_file(inputs: Path) -> Path:
    """params/bench/bench_replies_<tag>.npz beside params/bench/bench_<tag>.npz (go-cpp-board 2.4)."""
    return inputs.with_name(inputs.name.replace("bench_", "bench_replies_", 1))


def bench_replies(meta: dict, inputs: Path | None = None) -> np.ndarray:
    """The recorded HIL W8 run's replies by k (replay_inputs' columns: k useq(75) J t_compute_us t_hw_us): from the
    staged replies file beside the input when there is one (the board), else from the run in ~/nmpc_sim/logs."""
    if inputs is not None and replies_file(inputs).exists():
        return np.load(replies_file(inputs))["replies"]
    run = LOGS / meta["run"]
    so, hl = np.load(run / "solves.npz")["a"], np.load(run / "hil.npz")["a"]
    hl = hl[hl[:, 4] == 0]                                  # completed solves (timeouts have no solves row)
    hl = hl[np.isin(hl[:, 0], so[:, 0])]
    so = so[np.isin(so[:, 0], hl[:, 0])]
    return np.c_[so[:, 0], so[:, 92:167], so[:, 545], 1e6 * hl[:, 6], 1e6 * hl[:, 7]]


def run(what: str, inputs: Path, out: Path, node_args: str, pert: dict | None = None) -> int:
    pert = {k: v for k, v in (pert or {}).items() if v}
    out.mkdir(parents=True, exist_ok=True)
    py = out / "py"
    py.mkdir(exist_ok=True)
    inp = dict(np.load(inputs, allow_pickle=False))
    rec = Recorder()
    if what == "replay":
        drv = ReplayDriver(inp, rec)
        drv.perturb = pert
        meta = drv.meta
        replies, model = inp["replies"], meta["model"]
        base = list(meta["args"])
    else:
        drv = BenchDriver(inp, rec)
        drv.perturb = pert
        meta = drv.meta
        replies, model = bench_replies(meta, inputs), "px4cl_x500_est_h0_W8_axis"
        base = ["--mode", "px4cl", "--ref", meta["ref"], "--yaw-mode", "tangent", "--seed", str(meta["seed"]),
                "--weights", "8", "--px4cl-point", "x500_est_h0", "--state-est", "n2b", "--gt-off", "--ref-start"]
    fake_ros.install(drv)
    import arena_node as AN
    import hil_link as HL
    AN.time = TimeShim(drv)
    real = HL.socket.create_connection

    def conn(addr, timeout=None):
        if addr[0] == "stub":
            drv.stub = RecStub(replies, model, drv, rec)
            drv.stub.timeout_ks = {int(k) for k in str(pert.get("timeout_ks", "")).split(",") if k}
            return drv.stub
        return real(addr, timeout)
    HL.socket.create_connection = conn
    limits = [] if pert.get("timeout_ks") else ["--hil-max-consecutive", "100000", "--hil-max-miss-frac", "1.0"]
    args = base + limits + ["--remote", "stub:0", "--remote-model", model] + node_args.split()
    rc = AN.main(args + ["--out", str(py)])
    ks = sorted(drv.stub.requests)
    (py / "requests.txt").write_text("".join(f"{k} {drv.stub.requests[k].decode()}" for k in ks))
    np.save(py / "x.npy", np.array([[k, *drv.cap_x[k]] for k in ks], float).reshape(-1, 13))
    np.save(py / "pubs.npy", np.array(rec.pubs, float).reshape(-1, 20))
    for k, r in drv.stub.rep.items():               # the replies the Python run did not ask for (a dry run on the
        if k not in rec.replies:                    # tape ticks where the Python node did not): as the stub writes them
            rec.replies[k] = ("u " + " ".join(f"{v:.9g}" for v in r[1:76]) + f"\nJrecomputed {r[76]:.6f}\n"
                              f"t_compute_us {r[77]:.1f}\nt_hw_us {r[78]:.1f}\nend\n")
    rec.write(out / "tape.bin", args, drv.t_wall0)
    (out / "tape.json").write_text(json.dumps({"what": what, "inputs": str(inputs), "args": args, "node_exit": rc,
                                               "perturbations": pert,
                                               "events": len(drv.ev), "requests": len(ks), "messages": len(rec.pubs),
                                               "charges": len(rec.charges), "pub_columns": PUB_COLUMNS}, indent=1))
    print(f"tape: {what} {inputs.name}: {len(drv.ev)} events, {len(ks)} requests, {len(rec.pubs)} messages, "
          f"node exit {rc}")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("replay", "bench", "export-replies"))
    ap.add_argument("inputs")
    ap.add_argument("out")
    ap.add_argument("--node-args", default="", help=f"extra arena_node arguments (the flying ones: '{FLYING_ARGS}')")
    ap.add_argument("--drop-odom", default=None, metavar="rand:FRAC|tick:S")
    ap.add_argument("--drop-seed", type=int, default=1)
    ap.add_argument("--gap", action="append", default=None, metavar="KIND:A:B")
    ap.add_argument("--timeout-ks", default=None, metavar="K1,K2,...")
    ap.add_argument("--sysid", type=int, default=None,
                    help="bench: the vehicle_status system_id (the 6C runs 2; go-step4-readiness 3.1)")
    a = ap.parse_args(argv) if (argv or sys.argv[1:])[:1] != ["export-replies"] else None
    if a is None:
        inp = Path((argv or sys.argv[1:])[1])
        meta = json.loads(str(np.load(inp)["meta"]))
        r = bench_replies(meta)
        np.savez_compressed(replies_file(inp), replies=r, run=np.array(meta["run"]))
        print(f"wrote {replies_file(inp)}: {len(r)} replies from {meta['run']}")
        return 0
    return run(a.what, Path(a.inputs), Path(a.out), a.node_args,
               {"drop_odom": a.drop_odom, "drop_seed": a.drop_seed if a.drop_odom else None, "gap": a.gap,
                "timeout_ks": a.timeout_ks, "sysid": a.sysid})


if __name__ == "__main__":
    raise SystemExit(main())
