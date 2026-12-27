#!/usr/bin/env python3
"""HIL-K run controller ON THE KV260 (2026-12-06, go-k2-hilk-delay-stress section 5; real-link plan section 1.3).

The user starts ONE of these per board session (hilk_start.sh, no sudo); each HIL-K run is then started from the PC
over DDS, with no per-run login:
  /hilk/run_cmd  (std_msgs/String, JSON {"run_id": ..., "args": [arena_node args]})  PC -> board
                 ({"run_id", "args", "check": S}: a decode check of the node's topics for S s, no node; 2026-12-06)
  /hilk/status   (std_msgs/String, JSON)                                              board -> PC
  /hilk/result   (std_msgs/UInt8MultiArray: the run folder as .tar.gz; layout.dim[0].label = run_id)  board -> PC
It runs app/x500/sitl/arena_node.py (staged under ~/x500_hil/hilk/app) as a child process, only on a run command, only
while sim time is advancing on /clock (published by the PC), and one run at a time. --out is set here (the PC's own
--out is dropped). During a run it samples the board's CPU load (/proc/stat) and the node's RSS (/proc/PID/status) every
0.5 s into board_load.json in the run folder. If /clock stops advancing for 10 s (the PC side died), the node is
stopped (SIGINT, then SIGKILL).
--node-impl cpp (go-cpp-board 4): the C++ node (x500_node, --cpp-bin, default ~/x500_hil/cpp_build/x500_node) with the
same arguments, then app/x500/sitl/cpp_arena.py on the run folder (the Python node's layout) before it is returned; the
implementation is in every status message and in runner_cmd.json. One implementation per runner (per board session).
It refuses to start if a uXRCE-DDS agent runs on the board (the 6C must be off or TELEM2 unplugged), or if the solve
server (serve_px4cl.sh: 10.42.0.29:5760 on the board itself) does not report the expected model (overlay-px4cl-w8). It never talks to PX4 or the Pixhawk.
NMPC 2027 (plan Task 7, 2026-12-26; all opt-in, the defaults leave every earlier HIL path unchanged):
  --root DIR      the staged tree (app/x500/...) instead of ~/x500_hil/hilk (nmpc27: ~/x500_hil/nmpc27); --runs DIR
  --server none   no solve server: the SQP node solves in its own process (--mode sqp); node_impl stays cpp
  --cpus 0-2      the node starts with this CPU affinity (every thread inherits it; nmpc27_sched.py, run with sudo,
                  then moves only the x500_solver thread to CPU 3 at SCHED_FIFO 80)
  --sched-log DIR nmpc27_sched.py's log folder: its lines for the run's node are copied into the run folder;
                  --require-sched refuses a run unless the helper's heartbeat is fresh (< 3 s)
  With --cpus or --sched-log, each run folder gets sched_settings.json (governor and cur/min/max kHz per CPU,
  sched_rt_runtime_us/period_us, isolcpus; before and after) and threads_sched.json (every node thread's policy,
  priority and allowed CPUs, sampled each 0.5 s, changes kept).
"""

from __future__ import annotations

import argparse
import array
import io
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tarfile
import threading
import time

HOME = Path.home()
HILK = HOME / "x500_hil/hilk"
NODE = HILK / "app/x500/sitl/arena_node.py"
RUNS = HOME / "x500_hil/hilk_runs"
sys.path.insert(0, str(HILK / "app/x500"))


def agent_running() -> str:
    r = subprocess.run(["pgrep", "-af", "[M]icroXRCEAgent|[m]icro_ros_agent|[m]icro-xrce-dds-agent"],
                       capture_output=True, text=True)
    return r.stdout.strip()


def server_model(host: str, port: int) -> str:
    import hil_link as HL
    rs = HL.RemoteSolver(host, port, seed=1, timeout_s=1.0)
    m = rs.model
    rs.close()
    return m


def cpu_times():
    with open("/proc/stat") as f:
        v = [int(x) for x in f.readline().split()[1:]]
    idle = v[3] + (v[4] if len(v) > 4 else 0)
    return sum(v), idle


def rss_kb(pid: int) -> int:
    try:
        for ln in open(f"/proc/{pid}/status"):
            if ln.startswith("VmRSS:"):
                return int(ln.split()[1])
    except OSError:
        pass
    return 0


TOPIC_TYPES = (("/fmu/out/vehicle_odometry", "px4_msgs", "VehicleOdometry"),
               ("/fmu/out/vehicle_status", "px4_msgs", "VehicleStatus"),
               ("/fmu/out/vehicle_land_detected", "px4_msgs", "VehicleLandDetected"),
               ("/fmu/out/failsafe_flags", "px4_msgs", "FailsafeFlags"),
               ("/fmu/out/vehicle_local_position", "px4_msgs", "VehicleLocalPosition"),
               ("/fmu/out/timesync_status", "px4_msgs", "TimesyncStatus"),
               ("/x500/mocap_pose", "geometry_msgs", "PoseStamped"),
               ("/clock", "rosgraph_msgs", "Clock"))


def msg_md5(pkg: str, name: str) -> str:
    """md5 of the .msg definition installed on this machine (compared with the PC's in the STOP)."""
    import hashlib
    try:
        from ament_index_python.packages import get_package_share_directory
        f = Path(get_package_share_directory(pkg)) / "msg" / f"{name}.msg"
        return hashlib.md5(f.read_bytes()).hexdigest()
    except Exception as e:                        # noqa: BLE001
        return f"? ({e})"


def gt_topic(args: list) -> str | None:
    return args[args.index("--gt-topic") + 1] if "--gt-topic" in args else None


def strip_out(args: list) -> list:
    out, skip = [], False
    for x in args:
        if skip:
            skip = False
            continue
        if x == "--out":
            skip = True
            continue
        if x.startswith("--out="):
            continue
        out.append(x)
    return out


def _rd(p: str) -> str:
    try:
        return Path(p).read_text().strip()
    except OSError:
        return "n/a"


def sys_sched() -> dict:
    """(NMPC 2027) the system's scheduling settings, as nmpc27_sched.py and the replay's sched_*.txt record them."""
    import glob
    cf = {}
    for d in sorted(glob.glob("/sys/devices/system/cpu/cpu[0-9]*/cpufreq")):
        cf[d.split("/")[-2]] = {k: _rd(f"{d}/{f}") for k, f in (("governor", "scaling_governor"),
                                ("cur_khz", "scaling_cur_freq"), ("min_khz", "scaling_min_freq"),
                                ("max_khz", "scaling_max_freq"))}
    return {"t_mono": time.monotonic(), "t_wall": time.time(), "cpufreq": cf,
            "sched_rt_runtime_us": _rd("/proc/sys/kernel/sched_rt_runtime_us"),
            "sched_rt_period_us": _rd("/proc/sys/kernel/sched_rt_period_us"),
            "isolcpus": _rd("/sys/devices/system/cpu/isolated"), "kernel": os.uname().release}


POLICY = {0: "SCHED_OTHER", 1: "SCHED_FIFO", 2: "SCHED_RR", 3: "SCHED_BATCH", 5: "SCHED_IDLE", 6: "SCHED_DEADLINE"}


def thread_sched(pid: int) -> dict:
    """(NMPC 2027) per thread of pid: name, policy, RT priority, allowed CPUs (/proc, no privilege needed)."""
    out = {}
    for td in Path(f"/proc/{pid}/task").glob("[0-9]*"):
        try:
            st = (td / "stat").read_text()
            f = st[st.rindex(")") + 2:].split()      # fields from 3 (state) on
            cpus = next((ln.split(":", 1)[1].strip() for ln in (td / "status").read_text().splitlines()
                         if ln.startswith("Cpus_allowed_list:")), "?")
            out[td.name] = {"comm": (td / "comm").read_text().strip(), "policy": POLICY.get(int(f[38]), f[38]),
                            "rt_priority": int(f[37]), "cpus_allowed": cpus, "last_cpu": int(f[36])}
        except (OSError, ValueError, IndexError):
            pass                                   # the thread ended meanwhile
    return out


def parse_cpus(spec: str) -> set:
    cpus = set()
    for part in spec.split(","):
        lo, _, hi = part.partition("-")
        cpus.update(range(int(lo), int(hi or lo) + 1))
    return cpus


def main(argv=None) -> int:
    global HILK, NODE, RUNS
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", default="px4cl_x500_est_h0_W8_axis")
    ap.add_argument("--server", default="10.42.0.29:5760", help="the solve server as serve_px4cl.sh binds it (BIND, default the board's wired address; a local connection on the board)")
    ap.add_argument("--clock-topic", default="/clock",
                    help="the sim clock the runner watches; /clock_thin when the PC runs clock_relay.py (CLOCK_RELAY=1), "
                         "so the full-rate /clock does not cross the cable for the runner (go-dstress-hilk-retry 3.2 "
                         "step 4). Run commands must use the same topic.")
    ap.add_argument("--node-impl", choices=("python", "cpp"), default="python",
                    help="the node to run: arena_node.py (python) or the C++ x500_node (cpp; go-cpp-board 4)")
    ap.add_argument("--cpp-bin", default=str(HOME / "x500_hil/cpp_build/x500_node"))
    ap.add_argument("--root", default=None, help="(NMPC 2027) the staged tree instead of ~/x500_hil/hilk")
    ap.add_argument("--runs", default=None, help="(NMPC 2027) the run folders' parent instead of ~/x500_hil/hilk_runs")
    ap.add_argument("--cpus", default=None, help="(NMPC 2027) the node's CPU affinity at start, e.g. 0-2")
    ap.add_argument("--sched-log", default=None, help="(NMPC 2027) nmpc27_sched.py's log folder")
    ap.add_argument("--require-sched", action="store_true", help="(NMPC 2027) refuse a run without the helper")
    a = ap.parse_args(argv)
    if a.root:
        HILK = Path(a.root).expanduser()
        NODE = HILK / "app/x500/sitl/arena_node.py"
        sys.path.insert(0, str(HILK / "app/x500"))
    if a.runs:
        RUNS = Path(a.runs).expanduser()
    cpus = parse_cpus(a.cpus) if a.cpus else None
    sched_rec = bool(a.cpus or a.sched_log)
    if a.require_sched and not a.sched_log:
        print("REFUSED: --require-sched needs --sched-log")
        return 1
    if a.node_impl == "cpp" and not Path(a.cpp_bin).exists():
        print(f"REFUSED: {a.cpp_bin} missing (build the C++ node first)")
        return 1
    ag = agent_running()
    if ag:
        print(f"REFUSED: a uXRCE-DDS agent runs on the board:\n{ag}\n(the 6C must be off or TELEM2 unplugged)")
        return 1
    if a.server == "none":                       # (NMPC 2027) the SQP node solves in its own process
        if a.node_impl != "cpp":
            print("REFUSED: --server none needs --node-impl cpp (the SQP backend exists only in x500_node)")
            return 1
        m = "none (solver in the node process)"
    else:
        host, port = a.server.rsplit(":", 1)
        try:
            m = server_model(host, int(port))
        except Exception as e:                   # noqa: BLE001
            print(f"REFUSED: no solve server on {a.server} ({e}); start serve_px4cl.sh overlay-px4cl-w8 first")
            return 1
        if m != a.model:
            print(f"REFUSED: the server reports model={m}, not {a.model}")
            return 1
    if a.node_impl == "cpp" and a.server == "none" and not (HILK / "app/x500/params/px4cl_points").is_dir():
        print(f"REFUSED: {HILK}/app/x500/params/px4cl_points missing (stage first)")
        return 1
    if not (NODE.exists() if a.node_impl == "python" else NODE.parent.is_dir()):
        print(f"REFUSED: {NODE} missing (stage the HIL-K files first)")
        return 1
    RUNS.mkdir(parents=True, exist_ok=True)

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import MultiArrayDimension, String, UInt8MultiArray

    class Runner(Node):
        def __init__(self):
            super().__init__("hilk_runner")
            rel = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
            self.pub_status = self.create_publisher(String, "/hilk/status", rel)
            self.pub_result = self.create_publisher(UInt8MultiArray, "/hilk/result", rel)
            self.create_subscription(String, "/hilk/run_cmd", self.on_cmd, rel)
            # best effort, depth 1: the runner only needs to see sim time advance (until 2026-12-06 this was a
            # reliable depth-10 subscription to the full-rate /clock, open for the whole run)
            self.create_subscription(Clock, a.clock_topic, self.on_clock,
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.clock = []                      # (wall, sim) of the last /clock messages
            self.proc, self.run_id, self.out = None, None, None
            self.tsubs, self.tcheck, self.tcheck_end = [], {}, 0.0
            self.load, self.lock = [], threading.Lock()
            self.create_timer(0.5, self.poll)
            self.pc_seen = None                  # (2026-12-07) the PC's run-control publisher, last seen state
            self.status({"state": "ready", "model": m, "server": a.server, "cpus": a.cpus, "sched_log": a.sched_log})
            self.log("waiting for the PC's commands on /hilk/run_cmd")

        def log(self, text):
            """(2026-12-07, go-rtt-diagnostic-session 3.4) a timestamped line in the runner's terminal."""
            print(f"[runner {time.strftime('%H:%M:%S')}] {text}", flush=True)

        def status(self, d):
            d = {**d, "node_impl": a.node_impl}
            msg = String()
            msg.data = json.dumps({"t_wall": time.time(), **d})
            self.pub_status.publish(msg)
            print(msg.data, flush=True)

        def on_clock(self, c):
            self.clock.append((time.monotonic(), c.clock.sec + c.clock.nanosec * 1e-9))
            if len(self.clock) > 50:
                self.clock = self.clock[-50:]

        def sim_advancing(self, window: float = 1.0) -> bool:
            now = time.monotonic()
            rec = [s for w, s in self.clock if now - w <= window]
            return len(rec) >= 2 and rec[-1] > rec[0]

        def on_cmd(self, msg):
            try:
                cmd = json.loads(msg.data)
            except ValueError:
                self.log("a command arrived that is not JSON; ignored")
                return
            self.log("command arrived: " + ("abort" if cmd.get("abort") else
                                            f"decode check {cmd.get('check')} s" if cmd.get("check") else "run")
                     + f" (run_id {cmd.get('run_id', '?')})")
            if cmd.get("abort"):
                if self.proc is not None:
                    self.proc.send_signal(signal.SIGINT)
                    self.status({"state": "aborting", "run_id": self.run_id})
                return
            rid = str(cmd.get("run_id", ""))
            if cmd.get("check"):                         # a decode check, with no node running (before a run)
                if self.proc is not None or self.tsubs:
                    self.status({"state": "refused", "run_id": rid, "reason": "busy"})
                    return
                self.out = RUNS / f"{rid}_{time.strftime('%Y%m%d_%H%M%S')}"
                self.out.mkdir(parents=True)
                self.check_rid = rid
                self.start_topic_check([str(x) for x in cmd.get("args", [])], float(cmd["check"]))
                self.status({"state": "checking", "run_id": rid, "seconds": float(cmd["check"])})
                return
            if self.proc is not None:
                self.status({"state": "refused", "run_id": rid, "reason": f"busy with {self.run_id}"})
                return
            args_ = [str(x) for x in cmd.get("args", [])]
            ct = args_[args_.index("--clock-topic") + 1] if "--clock-topic" in args_ else "/clock"
            if ct != a.clock_topic:
                self.status({"state": "refused", "run_id": rid, "reason": f"the run's clock topic {ct} is not the "
                             f"runner's {a.clock_topic} (restart hilk_start.sh with --clock-topic {ct})"})
                return
            if not self.sim_advancing():
                self.status({"state": "refused", "run_id": rid, "reason": f"sim time is not advancing on {a.clock_topic}"})
                return
            ag2 = agent_running()
            if ag2:
                self.status({"state": "refused", "run_id": rid, "reason": f"a uXRCE-DDS agent runs: {ag2}"})
                return
            if a.require_sched:                          # (NMPC 2027) the sudo helper must be running
                hb = Path(a.sched_log).expanduser() / "alive"
                age = time.time() - hb.stat().st_mtime if hb.exists() else None
                if age is None or age > 3.0:
                    self.status({"state": "refused", "run_id": rid, "reason": "nmpc27_sched.py is not running "
                                 f"(heartbeat {hb}: {'missing' if age is None else f'{age:.0f} s old'})"})
                    return
            self.run_id = rid
            self.out = RUNS / f"{rid}_{time.strftime('%Y%m%d_%H%M%S')}"
            self.out.mkdir(parents=True)
            args = strip_out([str(x) for x in cmd.get("args", [])]) + ["--out", str(self.out)]
            rec = {"run_id": rid, "args": args, "node_impl": a.node_impl}
            if a.node_impl == "cpp":          # (NMPC 2027, 2026-12-27) which node binary this run used
                import hashlib
                rec["cpp_bin"] = str(Path(a.cpp_bin).resolve())
                rec["cpp_bin_sha256"] = hashlib.sha256(Path(a.cpp_bin).read_bytes()).hexdigest()
            (self.out / "runner_cmd.json").write_text(json.dumps(rec, indent=1))
            self.logf = open(self.out / "arena.log", "w")
            if a.node_impl == "cpp":
                cmd_ = [a.cpp_bin, "--points-dir", str(HILK / "app/x500/params/px4cl_points"), *args]
            else:
                cmd_ = [sys.executable, "-u", "-B", str(NODE), *args]
            pre = (lambda: os.sched_setaffinity(0, cpus)) if cpus else None
            if sched_rec:
                self.sched0, self.threads, self.tlast = sys_sched(), [], {}
            self.proc = subprocess.Popen(cmd_, stdout=self.logf, stderr=subprocess.STDOUT, cwd=str(NODE.parent),
                                         preexec_fn=pre)
            self.load, self.cpu0, self.t_start = [], cpu_times(), time.monotonic()
            self.stalled_since = None
            self.status({"state": "running", "run_id": rid, "pid": self.proc.pid})

        def start_topic_check(self, args, seconds: float = 15.0):
            """go-dstress-hilk-retry 3.2 step 2: for 15 s at the start of each run, receive the node's topics as raw
            bytes and deserialize them with this board's types; per topic: messages, decode errors (and the first
            error text), and the md5 of the installed .msg. Names the topic of a definition mismatch."""
            import importlib
            from rclpy.serialization import deserialize_message
            sys.path.insert(0, str(HILK / "app/x500/sitl"))
            import px4_iface as I
            topics = list(TOPIC_TYPES)
            g = gt_topic(args)
            if g:
                topics.append((g, "nav_msgs", "Odometry"))
            self.tcheck, self.tsubs = {}, []
            for base, pkg, name in topics:
                cls = getattr(importlib.import_module(f"{pkg}.msg"), name)
                topic = I.msg_topic(base, cls) if pkg == "px4_msgs" else base
                rec = {"topic": topic, "type": f"{pkg}/{name}", "md5": msg_md5(pkg, name), "n": 0, "errors": 0,
                       "first_error": None}
                self.tcheck[topic] = rec

                def cb(raw, cls=cls, rec=rec):
                    rec["n"] += 1
                    try:
                        deserialize_message(raw, cls)
                    except Exception as e:           # noqa: BLE001
                        rec["errors"] += 1
                        rec["first_error"] = rec["first_error"] or str(e)[:200]
                q = I.px4_qos() if pkg == "px4_msgs" else 10
                self.tsubs.append(self.create_subscription(cls, topic, cb, q, raw=True))
            self.tcheck_end = time.monotonic() + seconds

        def finish_topic_check(self):
            for sub in self.tsubs:
                self.destroy_subscription(sub)
            self.tsubs = []
            import inspect
            import rclpy.time_source as TSM
            try:
                clock_qos = [ln.strip() for ln in inspect.getsource(TSM).splitlines() if "QoSProfile(" in ln
                             or "create_subscription" in ln][:4]
            except Exception:                        # noqa: BLE001
                clock_qos = []
            (self.out / "topic_check.json").write_text(json.dumps({
                "label": "board-side decode check (15 s at run start, raw bytes deserialized with the board's types)",
                "ros_distro": os.environ.get("ROS_DISTRO"), "rclpy_time_source_lines": clock_qos,
                "topics": list(self.tcheck.values())}, indent=1))

        def write_sched(self):
            """(NMPC 2027) sched_settings.json, threads_sched.json and the helper's lines for this node."""
            (self.out / "sched_settings.json").write_text(json.dumps({
                "node_pid": self.proc.pid, "node_cpus_at_start": a.cpus, "before": self.sched0, "after": sys_sched()},
                indent=1))
            solver = [t for t in self.threads if t["comm"] == "x500_solver"]
            (self.out / "threads_sched.json").write_text(json.dumps({
                "columns": "t_mono (CLOCK_MONOTONIC), tid, comm, policy, rt_priority, cpus_allowed, last_cpu; one row "
                           "per thread when first seen and at each change, sampled every 0.5 s",
                "solver_rows": solver, "rows": self.threads}, indent=1))
            if a.sched_log:
                lines = []                         # the helper session that handled this node: its start and
                for f in sorted(Path(a.sched_log).expanduser().glob("sched_*.jsonl")):   # governor lines + the node's
                    recs = []
                    for ln in f.read_text().splitlines():
                        try:
                            recs.append((ln, json.loads(ln)))
                        except ValueError:
                            continue
                    if any(r.get("pid") == self.proc.pid for _, r in recs):
                        lines += [ln for ln, r in recs if r.get("pid") == self.proc.pid
                                  or r.get("ev") in ("start", "governor_set", "governor_failed")]
                (self.out / "sched_helper.jsonl").write_text("\n".join(lines) + ("\n" if lines else ""))

        def publish_folder(self, rid, state, **extra):
            buf = io.BytesIO()
            with tarfile.open(fileobj=buf, mode="w:gz") as tf:
                tf.add(str(self.out), arcname=self.out.name)
            res = UInt8MultiArray()
            res.layout.dim = [MultiArrayDimension(label=rid, size=len(buf.getvalue()), stride=1)]
            res.data = array.array("B", buf.getvalue())
            self.pub_result.publish(res)
            self.status({"state": state, "run_id": rid, "folder": str(self.out), "bytes": len(buf.getvalue()), **extra})

        def poll(self):
            n_pc = self.count_publishers("/hilk/run_cmd")             # the PC's hilk_client while it runs
            if (n_pc > 0) != self.pc_seen:
                state = "appeared" if n_pc else ("not seen yet" if self.pc_seen is None else "is gone")
                self.pc_seen = n_pc > 0
                self.log(f"the PC's run-control publisher on /hilk/run_cmd: {state} ({n_pc})")
            if self.proc is None:
                if self.tsubs and time.monotonic() > self.tcheck_end:      # a check command has run its time
                    self.finish_topic_check()
                    self.publish_folder(self.check_rid, "check_done")
                return
            tot, idle = cpu_times()
            dt, di = tot - self.cpu0[0], idle - self.cpu0[1]
            self.cpu0 = (tot, idle)
            self.load.append([time.monotonic() - self.t_start, 1.0 - di / dt if dt > 0 else 0.0, rss_kb(self.proc.pid)])
            if sched_rec:                                # (NMPC 2027) thread policies: keep each change
                for tid, rec in thread_sched(self.proc.pid).items():
                    if self.tlast.get(tid) != rec:
                        self.tlast[tid] = rec
                        self.threads.append({"t_mono": time.monotonic(), "tid": int(tid), **rec})
            if not self.sim_advancing(2.0):
                self.stalled_since = self.stalled_since or time.monotonic()
                if time.monotonic() - self.stalled_since > 10.0:
                    self.proc.send_signal(signal.SIGINT)
                    self.status({"state": "stopping", "run_id": self.run_id, "reason": "/clock stalled for 10 s"})
                    self.stalled_since = time.monotonic() + 30.0
            else:
                self.stalled_since = None
            rc = self.proc.poll()
            if rc is None:
                return
            self.logf.close()
            if sched_rec:
                self.write_sched()
            if a.node_impl == "cpp":                  # the C++ node's raw logs -> the Python node's layout
                with open(self.out / "cpp_arena.log", "w") as f:
                    subprocess.run([sys.executable, "-B", str(HILK / "app/x500/sitl/cpp_arena.py"), str(self.out)],
                                   stdout=f, stderr=subprocess.STDOUT)
            ld = self.load
            busy = sorted(x[1] for x in ld)
            (self.out / "board_load.json").write_text(json.dumps({
                "samples": ld, "columns": "t_s cpu_busy_frac(all cores) node_rss_kb",
                "cpu_busy_median": busy[len(busy) // 2] if busy else None, "cpu_busy_max": busy[-1] if busy else None,
                "node_rss_kb_max": max((x[2] for x in ld), default=0), "exit_code": rc,
                "ncpu": os.cpu_count()}, indent=1))
            self.publish_folder(self.run_id, "done", exit_code=rc)
            self.proc, self.run_id = None, None

    rclpy.init()
    node = Runner()
    import rclpy.executors as RE                 # (2026-12-26) Jazzy ends spin at Ctrl-C with ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, getattr(RE, "ExternalShutdownException", KeyboardInterrupt)):
        pass
    finally:
        if node.proc is not None:
            node.proc.send_signal(signal.SIGINT)
            try:
                node.proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                node.proc.kill()
        node.destroy_node()
        if rclpy.ok():                           # (2026-12-26) Ctrl-C may have shut the context down already
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
