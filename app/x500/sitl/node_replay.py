#!/usr/bin/env python3
"""Node profiling replay (2026-12-06, go-node-speed-hilk section 3.1). Label: bench (board or PC, replayed inputs).

Runs arena_node.py's own code (main -> run -> Arena: callbacks, the 20 Hz tick, the solve worker thread, the 50 Hz
stream) on recorded inputs (replay_inputs.py), with fake_ros.py in place of rclpy: no Gazebo, no DDS, no PX4.
The driver is rclpy.spin_once: it delivers the recorded odometry and PX4 acceleration messages, a synthetic 50 Hz
mocap pose (capture 10 ms old), the stream calls at the recorded times and the ticks at the recorded tick times. At
the recorded start of the active phase the node is put into it (phase, active_t0, PX4 status armed/offboard, the
stream log up to then), as the run had it.

Clock modes:
  paced     (timing) from 0.3 s before the first tick, sim time = wall time (RTF 1, the vehicle): events wait for
            their wall time, the tick and the solve job run on their real threads, so contention shows
  lockstep  (identity) sim time jumps from event to event and each tick waits for its solve to finish; deterministic
Solver:
  stub      the server is a fake socket answering each request with the run's recorded reply (useq, J, compute
            times) at once: the node's own work only. The request text is kept per tick (identity rule)
  live      HOST:PORT, a running px4cl_server.py (the board: 127.0.0.1:5760 with serve_px4cl.sh); adds the real RTT
The supervisor's HIL miss stop is disabled (--hil-max-consecutive 100000) so that a slow node is measured to the end.

Writes OUT/ (the node's own logs, incl. stages.npz) and OUT/replay_summary.json: per tick, in wall ms, median / p99 /
max of N2b, the rest of the main-thread tick, the solve job's start after the tick, request building, the RTT and
the server's compute, the RTT's overhead, post-processing, setpoint ready after the tick (= ready), and
d_node = (request sent - tick start) + (setpoint ready - reply read); the process CPU, the machine's CPU busy fraction,
max RSS; misses (plan later than t_apply at RTF 1). --profile adds a cProfile top 20 (main thread + solve worker).
Lockstep also writes OUT/identity.npz (per tick: request text, float64 start state; the stream rows = applied
setpoints) for compare_identity().

    python3 node_replay.py INPUTS.npz OUT [--clock paced|lockstep] [--solver stub|HOST:PORT] [--no-tick-logs]
                           [--profile] [--verbose] [--remote-model NAME]
Refuses to run if a uXRCE-DDS agent runs on this machine (the 6C must be off or TELEM2 unplugged).
"""

from __future__ import annotations

import argparse
import cProfile
import io
import json
from pathlib import Path
import pstats
import resource
import socket
import subprocess
import sys
import threading
import time

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import fake_ros  # noqa: E402

NOT_IN_REPLAY = "DDS, the executor and message (de)serialization; /clock; Gazebo"


def agent_running() -> str:
    try:
        out = subprocess.run(["pgrep", "-af", "[M]icroXRCEAgent|[m]icro-xrce-dds-agent|[m]icroxrce"],
                             capture_output=True, text=True).stdout.strip()
    except FileNotFoundError:
        return ""
    return out


def cpu_busy() -> tuple[float, float]:
    try:
        v = [float(x) for x in open("/proc/stat").readline().split()[1:]]
        return sum(v), v[3] + (v[4] if len(v) > 4 else 0.0)
    except OSError:
        return float("nan"), float("nan")


class StubSocket:
    """The server, from the recorded replies: answers each request (one per tick k, the job in flight) at once."""

    def __init__(self, replies: np.ndarray, model: str, driver):
        self.rep = {int(r[0]): r for r in replies}
        self.driver = driver
        self.out = f"config 10 40 25 25 backend=stub rng=recorded model={model}\n".encode()
        self.requests = {}

    def setsockopt(self, *a):
        pass

    def settimeout(self, t):
        pass

    def sendall(self, data: bytes):
        k = next(iter(self.driver.node.inflight))
        self.requests[k] = data
        r = self.rep[k]
        self.out += ("u " + " ".join(f"{v:.9g}" for v in r[1:76]) + f"\nJrecomputed {r[76]:.6f}\n"
                     f"t_compute_us {r[77]:.1f}\nt_hw_us {r[78]:.1f}\nend\n").encode()

    def recv(self, n: int) -> bytes:
        if not self.out:
            raise socket.timeout()
        c, self.out = self.out[:n], self.out[n:]
        return c

    def close(self):
        pass


class Driver:
    def __init__(self, inp: dict, clock: str, quiet: bool):
        self.inp, self.clock, self.quiet = inp, clock, quiet
        self.meta = json.loads(str(inp["meta"]))
        self.subs, self.timers = {}, []
        self.node, self.i, self.t = None, 0, float(inp["odom"][0, 0])
        self.wall0 = self.tsim0 = None
        self.stub = None
        self.cap_x = {}
        self.drop_odom, self.drop_seed, self.dropped = None, 0, 0
        self.pub_log = None                         # (2026-12-07) published messages, for the identity rule (lockstep;
        self.lockstep_capture = clock == "lockstep"  # a fake_ros.PubLog, made at install)
        self.t_active = float(self.meta["active_t0"])
        self.t_paced = float(inp["ticks"][0, 1]) - 0.3
        self.lag = []                                        # paced: how late each event was delivered (s)
        self.mark = {}

    def now_ns(self) -> int:
        if self.wall0 is not None:
            return int(round((self.tsim0 + time.monotonic() - self.wall0) * 1e9))
        return int(round(self.t * 1e9))

    def build(self):
        """All messages before the replay starts (their construction is not the node's work)."""
        import state_bridge as B
        M = sys.modules["px4_msgs.msg"]
        G = sys.modules["geometry_msgs.msg"]
        ev = []
        for r in self.inp["odom"]:
            x = r[4:16]
            if r[3] > 0.5 and np.all(np.isfinite(x)):
                o = B.state_to_odometry(x)
                m = M.VehicleOdometry(pose_frame=B.POSE_FRAME_NED, position=o["position"].astype(np.float32),
                                      q=o["q"].astype(np.float32), velocity_frame=B.VEL_FRAME_NED,
                                      velocity=o["velocity"].astype(np.float32),
                                      angular_velocity=o["angular_velocity"].astype(np.float32),
                                      timestamp=int(round(r[1] * 1e6)), timestamp_sample=int(round(r[2] * 1e6)))
            else:
                nan3 = np.full(3, np.nan, np.float32)
                m = M.VehicleOdometry(pose_frame=B.POSE_FRAME_NED, position=nan3, q=np.full(4, np.nan, np.float32),
                                      velocity_frame=B.VEL_FRAME_NED, velocity=nan3, angular_velocity=nan3,
                                      timestamp=int(round(r[1] * 1e6)), timestamp_sample=int(round(r[2] * 1e6)))
            ev.append((float(r[0]), 1, "VehicleOdometry", m))
        for r in self.inp["lpos"]:
            ts = int(round(r[1] * 1e6))
            ev.append((float(r[0]), 2, "VehicleLocalPosition", M.VehicleLocalPosition(
                timestamp=ts, timestamp_sample=ts, ax=float(r[2]), ay=float(r[3]), az=float(r[4]))))
        t0, t1 = float(self.inp["odom"][0, 0]), float(self.inp["ticks"][-1, 1]) + 0.15
        for tm in np.arange(t0, t1, 0.02):
            c = tm - 0.010
            ev.append((float(tm), 3, "PoseStamped", G.PoseStamped(header=fake_ros.Msg(stamp=fake_ros.Msg(
                sec=int(c), nanosec=int(round((c - int(c)) * 1e9)))))))
        if self.drop_odom:                           # (2026-12-07, go-charge46-hilk 1) odometry losses, descriptive
            kind_, val = self.drop_odom.split(":")
            odo = [i for i, e in enumerate(ev) if e[2] == "VehicleOdometry"]
            if kind_ == "rand":
                rng = np.random.default_rng(int(self.drop_seed))
                gone = set(np.array(odo)[rng.random(len(odo)) < float(val)].tolist())
            else:                                    # "tick:S": the messages arriving within S after a tick start
                tt = np.sort(self.inp["ticks"][:, 1])
                gone = {i for i in odo if (lambda j: j > 0 and ev[i][0] - tt[j - 1] < float(val))(
                    int(np.searchsorted(tt, ev[i][0], side="right")))}
            self.dropped = len(gone)
            ev = [e for i, e in enumerate(ev) if i not in gone]
        ev.append((self.t_active, 0, "active", None))
        ev += [(float(t), 4, "stream", None) for t in self.inp["stream_t"]]
        ev += [(float(t), 5, "tick", int(k)) for k, t in self.inp["ticks"]]
        ev.sort(key=lambda e: (e[0], e[1]))
        self.ev = ev
        self.t = ev[0][0]

    def setup(self, node):
        self.node = node
        self.timer = {round(p, 3): cb for p, cb in self.timers}
        w0 = time.monotonic()                         # (the driver's up-front message build: replay-only work)
        self.build()
        self.mark["build"] = (w0, time.monotonic())
        if self.clock == "lockstep":                  # the float64 start state of each request (whichever path sends)
            orig = node.solver.send

            def send(x, xref, u_curr, warm):
                self.cap_x[next(iter(node.inflight))] = np.array(x, float)
                return orig(x, xref, u_curr, warm)
            node.solver.send = send

    def go_active(self):
        n, M = self.node, sys.modules["px4_msgs.msg"]
        import px4_iface as I
        n.logs["stream"].extend([list(r) for r in self.inp["stream0"]])
        last = self.inp["stream0"][-1]
        n.last_sp = (np.asarray(last[4:7], float), np.nan_to_num(np.asarray(last[7:10], float)))
        self.subs["VehicleStatus"](M.VehicleStatus(nav_state=I.NAV_STATE_OFFBOARD, arming_state=I.ARMING_STATE_ARMED,
                                                   failsafe=False, pre_flight_checks_pass=True,
                                                   system_id=1, component_id=1))
        n.landed = False
        n.set_phase("active")                         # (as the node enters it: phase_t0, the event, --gc-pause-active)
        n.active_t0 = self.t_active

    def idle(self, limit: float = 2.0):
        t = time.monotonic()
        while (not self.node.jobs.empty() or self.node.inflight) and time.monotonic() - t < limit:
            time.sleep(0.0002)

    def spin_once(self, node):
        if self.node is None:
            self.setup(node)
        if self.i >= len(self.ev):
            if self.wall0 is not None:
                self.idle()
            self.mark["end"] = (time.monotonic(), cpu_busy(), resource.getrusage(resource.RUSAGE_SELF))
            node.finish("complete", "replay end")
            return
        t, _, kind, m = self.ev[self.i]
        self.i += 1
        if self.clock == "paced" and t >= self.t_paced:
            if self.wall0 is None:
                self.tsim0, self.wall0 = t, time.monotonic()
                self.mark["start"] = (self.wall0, cpu_busy(), resource.getrusage(resource.RUSAGE_SELF))
            wait = self.wall0 + (t - self.tsim0) - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            else:
                self.lag.append(-wait)
        else:
            self.t = t
        if kind == "active":
            self.go_active()
        elif kind == "stream":
            self.timer[0.02]()
        elif kind == "tick":
            self.timer[0.05]()
            if self.clock == "lockstep":
                self.idle()
        else:
            self.subs[kind](m)


def stats(v) -> dict:
    v = np.asarray(v, float)
    v = v[np.isfinite(v)]
    if not v.size:
        return {"n": 0}
    return {"n": int(v.size), "median_ms": 1e3 * float(np.median(v)), "p99_ms": 1e3 * float(np.percentile(v, 99)),
            "max_ms": 1e3 * float(v.max())}


def stage_table(st: np.ndarray) -> dict:
    """go-node-speed-hilk 3.1: the per-tick wall stages (stages.npz rows; see arena_node log_columns)."""
    k, m0, n2b, m1, j0, snt, rep, rdy, rtt, comp = (st[:, i] for i in range(10))
    call = st[:, 11] if st.shape[1] > 11 else j0           # (older logs: no m_call; the request was built in the job)
    return {"n2b": stats(n2b), "tick_rest": stats(m1 - m0 - n2b), "job_start_after_tick": stats(j0 - m0),
            "request_build": stats(snt - call), "request_sent_after_tick": stats(snt - m0), "rtt": stats(rep - snt), "server_compute": stats(comp),
            "rtt_overhead": stats(rep - snt - comp), "post_processing": stats(rdy - rep),
            "ready": stats(rdy - m0), "d_node": stats((snt - m0) + (rdy - rep))}


def compare_identity(ref: Path, new: Path) -> dict:
    """The identity rule (3.2) on every replayed tick: request text identical, float64 start state within 1e-12
    relative, applied setpoints (the stream rows: time, phase, source, p, v, yaw) identical."""
    a, b = np.load(ref, allow_pickle=False), np.load(new, allow_pickle=False)
    ka, kb = a["k"], b["k"]
    same_k = bool(np.array_equal(ka, kb))
    req = same_k and bool(np.array_equal(a["req"], b["req"]))
    x_rel = float(np.max(np.abs(a["x"] - b["x"]) / np.maximum(np.abs(a["x"]), 1e-300))) if same_k else float("inf")
    sa, sb = a["stream"], b["stream"]
    sp = sa.shape == sb.shape and bool(np.array_equal(np.nan_to_num(sa, nan=-7e77), np.nan_to_num(sb, nan=-7e77)))
    # (2026-12-07, go-callbacks-vehicle-bench 2) the published setpoint and offboard-mode messages, field by field
    # at every stream instant (as the real messages hold them), when both files carry them
    pub = None
    if "pub" in a.files and "pub" in b.files:
        pa, pb = a["pub"], b["pub"]
        pub = pa.shape == pb.shape and bool(np.array_equal(np.nan_to_num(pa, nan=-7e77), np.nan_to_num(pb, nan=-7e77)))
    return {"ticks": int(len(ka)), "same_ticks": same_k, "request_identical": req, "x_max_rel": x_rel,
            "x_ok": x_rel <= 1e-12, "setpoints_identical": sp, "messages_identical": pub,
            "messages_compared": int(len(a["pub"])) if pub is not None else 0,
            "pass": bool(same_k and req and x_rel <= 1e-12 and sp and pub is not False)}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("inputs")
    ap.add_argument("out")
    ap.add_argument("--clock", choices=("paced", "lockstep"), default="paced")
    ap.add_argument("--solver", default="stub", help="stub, or HOST:PORT of a running px4cl_server.py")
    ap.add_argument("--remote-model", default=None, help="live: the model the server must report (board: W8)")
    ap.add_argument("--no-tick-logs", action="store_true")
    ap.add_argument("--write-ready-csv", default=None,
                    help="write the per-tick ready times (d_node + RTT, s) as a ChargedDelay samples CSV")
    ap.add_argument("--node-args", default="", help="extra arena_node arguments (one string), e.g. '--switch-interval 0.0005'")
    ap.add_argument("--profile", action="store_true")
    ap.add_argument("--gc-log", action="store_true", help="log Python's garbage collections (gc.callbacks, monotonic)")
    ap.add_argument("--verbose", action="store_true", help="print the node's events (normal run level)")
    ap.add_argument("--drop-odom", default=None, metavar="rand:FRAC|tick:S",
                    help="drop odometry messages (descriptive sensitivity, not identity): a random fraction, or those "
                         "arriving within S after a tick start (the node busy in its tick, KEEP_LAST 1)")
    ap.add_argument("--drop-seed", type=int, default=1)
    a = ap.parse_args(argv)
    ag = agent_running()
    if ag:
        print(f"REFUSED: a uXRCE-DDS agent runs on this machine:\n{ag}\n(the 6C must be off or TELEM2 unplugged)")
        return 1
    inp = dict(np.load(a.inputs, allow_pickle=False))
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    drv = Driver(inp, a.clock, quiet=not a.verbose)
    drv.drop_odom, drv.drop_seed = a.drop_odom, a.drop_seed
    fake_ros.install(drv)
    if drv.lockstep_capture:
        drv.pub_log = drv.PubLog()
    import arena_node as AN
    import hil_link as HL
    meta = drv.meta
    nargs = list(meta["args"]) + ["--out", str(out), "--hil-max-consecutive", "100000", "--hil-max-miss-frac", "1.0"]
    if a.solver == "stub":
        nargs += ["--remote", "stub:0", "--remote-model", meta["model"]]
        real = HL.socket.create_connection

        def conn(addr, timeout=None):
            if addr[0] == "stub":
                drv.stub = StubSocket(inp["replies"], meta["model"], drv)
                return drv.stub
            return real(addr, timeout)
        HL.socket.create_connection = conn
    else:
        nargs += ["--remote", a.solver] + (["--remote-model", a.remote_model] if a.remote_model else [])
    if a.no_tick_logs:
        nargs.append("--no-tick-logs")
    nargs += a.node_args.split()
    profs = []
    if a.profile:
        main_p = cProfile.Profile()

        def hook(frame, event, arg):                       # each new thread (the solve worker) gets its own profiler
            if threading.current_thread() is not threading.main_thread():
                p = cProfile.Profile()
                profs.append(p)
                sys.setprofile(None)
                p.enable()
        threading.setprofile(hook)
        main_p.enable()
    gcl = []
    if a.gc_log:
        import gc
        gc_t0 = {}

        def gc_cb(phase, info):
            if phase == "start":
                gc_t0["t"] = time.monotonic()
            else:
                gcl.append([gc_t0.get("t", float("nan")), time.monotonic(), info["generation"], info["collected"]])
        gc.callbacks.append(gc_cb)
    rc = AN.main(nargs)
    if a.gc_log:
        gc.callbacks.remove(gc_cb)
        np.savez_compressed(out / "gc_log.npz", a=np.array(gcl, float).reshape(-1, 4))
    if a.profile:
        main_p.disable()
        threading.setprofile(None)
        for p in profs:
            p.disable()
    info = json.loads((out / "arena.json").read_text())
    st = np.load(out / "stages.npz")["a"]
    tbl = stage_table(st)
    summ = {"label": "bench (replayed inputs; " + ("board" if Path("/sys/class/fpga_manager").exists() else "PC")
            + "), node = arena_node.py on fake_ros", "not_in_replay": NOT_IN_REPLAY, "inputs": meta["run"],
            "input_label": meta["label"], "drop_odom": a.drop_odom, "odom_dropped": drv.dropped, "clock": a.clock, "solver": a.solver, "tick_logs": not a.no_tick_logs,
            "profile": a.profile, "node_args_extra": a.node_args, "ticks": int(len(st)), "node_exit": rc, "stages_wall": tbl,
            "hil": info.get("hil"), "late_after_t_apply_rtf1": (info.get("hil") or {}).get("late_after_t_apply"),
            "rss": info.get("rss"), "stalls": info.get("stalls")}
    if a.gc_log:                       # the run's collections: those before the node's after-run full collection
        g = np.array(gcl, float).reshape(-1, 4)
        after = (((info.get("rss") or {}).get("end") or {}).get("after_full_collect") or {}).get("wall_start")
        run_g = g[g[:, 0] < after] if after is not None else g
        b = drv.mark.get("build")
        first_cb = ((info.get("stalls") or {}).get("first_callback_wall"))
        g2 = run_g[run_g[:, 2] == 2]
        summ["gc_where"] = {"build_wall": list(b) if b else None, "first_callback_wall": first_cb,
                            "gen2_during_build": int(np.sum((g2[:, 0] >= b[0]) & (g2[:, 0] < b[1]))) if b else None,
                            "gen2_after_first_callback": int(np.sum(g2[:, 0] >= first_cb)) if first_cb else None,
                            "gen2_starts": [float(x) for x in g2[:, 0]]}
        summ["gc"] = {"collections": int(len(run_g)), "gen2": int(np.sum(run_g[:, 2] == 2)),
                      "longest_ms": 1e3 * float((run_g[:, 1] - run_g[:, 0]).max()) if len(run_g) else 0.0,
                      "after_run_full_collect_ms": 1e3 * float((g[g[:, 0] >= after][:, 1] - g[g[:, 0] >= after][:, 0]
                                                                ).sum()) if after is not None else None}
    if "start" in drv.mark and "end" in drv.mark:
        (w0, (c0, i0), r0), (w1, (c1, i1), r1) = drv.mark["start"], drv.mark["end"]
        summ["process_cpu_frac_of_one_core"] = (r1.ru_utime + r1.ru_stime - r0.ru_utime - r0.ru_stime) / (w1 - w0)
        summ["machine_cpu_busy_frac"] = 1.0 - (i1 - i0) / max(c1 - c0, 1e-9)
        summ["wall_s"] = w1 - w0
        summ["event_lag"] = stats(drv.lag)
    summ["max_rss_kb"] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    summ["ncpu"] = len(__import__("os").sched_getaffinity(0))
    if a.profile:
        s = io.StringIO()
        ps = pstats.Stats(main_p, stream=s)
        for p in profs:
            ps.add(p)
        ps.sort_stats("cumulative").print_stats(20)
        (out / "profile_top20.txt").write_text(s.getvalue())
        summ["profile"] = str(out / "profile_top20.txt")
    if a.clock == "lockstep":
        ks = sorted(drv.cap_x)
        stream = np.array(np.load(out / "stream.npz")["a"])[len(inp["stream0"]):]
        req = np.array([drv.stub.requests[k].decode() for k in ks]) if drv.stub else np.array([])
        np.savez_compressed(out / "identity.npz", k=np.array(ks), req=req,
                            x=np.array([drv.cap_x[k] for k in ks]), stream=stream[:, [0, *range(2, stream.shape[1])]],
                            pub=drv.pub_log.rows() if drv.pub_log is not None else np.zeros((0, 17)))
        rx = {int(r[0]): r[1:] for r in inp["rec_xpred"]}
        dx = np.array([drv.cap_x[k] - rx[k] for k in ks if k in rx])
        summ["vs_recorded_run_x_pred"] = {"p_max_abs_m": float(np.abs(dx[:, 0:3]).max()),
                                          "v_max_abs": float(np.abs(dx[:, 3:6]).max()),
                                          "a_max_abs": float(np.abs(dx[:, 6:9]).max()),
                                          "note": "reconstructed lpos and refloated odometry; not the identity rule"}
    if a.write_ready_csv:
        rdy = st[:, 7] - st[:, 1]
        rdy = rdy[np.isfinite(rdy)]
        Path(a.write_ready_csv).write_text(
            f"# ready = setpoint ready - tick start (d_node + RTT), s, per tick; node_replay.py {a.clock} {a.solver} "
            f"{a.node_args!r} on {meta['run']} ({summ['label']}); {time.strftime('%Y-%m-%d %H:%M:%S')}\n"
            "solve_call_seconds\n" + "".join(f"{v:.6f}\n" for v in rdy))
        summ["ready_csv"] = a.write_ready_csv
    (out / "replay_summary.json").write_text(json.dumps(summ, indent=1, default=float))
    print(json.dumps({k: summ[k] for k in ("ticks", "stages_wall", "late_after_t_apply_rtf1", "gc", "gc_where", "rss", "stalls") if k in summ},
                     indent=1, default=float))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
