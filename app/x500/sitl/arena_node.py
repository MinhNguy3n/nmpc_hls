"""Arena flight node (S2): companion-side controller for B0, the S2 checks, and the NMPC plumbing.
SITL ONLY (never pointed at hardware); runs in the container with sim time. Label: SITL, mockup sniff-drone
constants, mockup PX4 tuning (S1: step rule failed marginally).

Modes (--mode):
  b0           B0: the analytic reference (--ref R1|R2, --yaw-mode) streamed as position + velocity + yaw
               setpoints at 50 Hz (acceleration NaN)
  b1           S6 B1: B0 plus the reference's analytic acceleration in the setpoint's acceleration field (PX4
               adds it as feed-forward to the velocity PID output); every other mode sends acceleration NaN
  axis         bridge check: position/yaw steps about (0, 0, 1.75) (+-1 m x, +-1 m y, +-1 m z, +-90 deg yaw,
               a combined move); the bridge state is compared with Gazebo truth offline
  stale        hover at (0, 0, 1.5); after 8 s the emulated mocap is cut for 3 s (stale-odometry test)
  nmpc         S3: NMPC-generated trajectory setpoints tracked by PX4 on --ref (R1|R2): each tick the solver gets
               the reference window at t_apply + (i+1) Ts; setpoints are the plan at t + --lead (seconds)
  excite       S5a identification: velocity steps then a multi-sine about (0, 0, 1.5) (excite_v; p_sp = its
               integral), seeds 201-203
  excite_hi    H0 identification for x500_est: ramped velocity pulses up to 1.2 m/s, then a multi-sine
               (excite_hi_v), about (0, 0, 1.5)
  nmpc_hover   the NMPC loop (solver, charged delay, plan -> setpoints) on a hover reference for --duration s
               (the 60 s clock check). PLUMBING ONLY: not an S3 run
  stall        as nmpc_hover, with the solver deliberately stalled (--stall-at tick, --stall-s wall seconds):
               the 50 Hz stream must not pause; the missed deadline must trigger hold and invalidate the trial
Sequence: preflight -> takeoff to the start point -> hover_start 3 s -> active -> hold_end 3 s -> land.
The supervisor (app/x500/supervisor.py) ends any trial on geofence, tilt > 10 deg, stale mocap/odometry or a
missed deadline: hold (current estimate, velocity 0) for 2 s, then land; no re-arm.

Timing (NMPC modes; amendments A and C): every Ts = 50 ms of sim time a tick takes the latest PX4 odometry,
draws the charge (board distribution + T_HOST_PX4), sets t_apply = t_tick + charge, extrapolates the measured
state to t_apply (position from velocity, Euler angles from Euler-angle rates, the rest held) and hands the
solve to a worker thread. The 50 Hz stream timer is independent of the worker. The plan of tick k is used from
t_apply_k; if it is not ready by then (sim time), the deadline is missed: hold, trial invalid.
Clock: every node uses /clock (Gazebo sim time); PX4 timestamps (UXRCE_DDS_SYNCT 0) are compared with it.

HIL engineering check (H2, 2026-12-05; --mode px4cl --remote HOST:PORT): the solve goes over TCP to
app/kria-pynq/px4cl_server.py on the KV260 (hil_link.RemoteSolver) instead of the local C model. The sim-time
timing is unchanged (same charged delay, so t_apply is as in SIL for the same seed). Added, wall clock: a reply
later than --remote-deadline (Ts = 50 ms) is a miss (SolveTimeout; the late reply is discarded). A tick whose plan
is missing (timed out) or not ready by its t_apply is not a supervisor failure here: the node holds the previous
valid plan (its setpoint at the current time) and counts the miss. Pre-registered limits (defaults):
--hil-max-consecutive 3 consecutive missed ticks end the trial (supervisor "deadline": hold, land), and the run
is reported as a link failure if missed ticks exceed --hil-max-miss-frac (1 %) of the ticks. Label: HIL
engineering (no tracking claim).
"""

from __future__ import annotations

import argparse
import gc
import json
import math
import os
from pathlib import Path
import queue
import sys
import threading
import time

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import charged_delay as CD  # noqa: E402
import link_stress as LS  # noqa: E402
import state_est as SE  # noqa: E402
import hil_link as HL  # noqa: E402
import planner as PL  # noqa: E402
import planner_cl as PC  # noqa: E402
import px4_iface as I  # noqa: E402
import references as REF  # noqa: E402
import state_bridge as B  # noqa: E402
import supervisor as SV  # noqa: E402

STREAM_HZ = 50.0
TS = PL.TS
HOVER_START_S = 3.0
HOLD_END_S = 3.0
SETTLE_POS, SETTLE_VEL, SETTLE_HOLD, TAKEOFF_MAX = 0.10, 0.10, 1.0, 30.0
LABEL = "SITL, mockup sniff-drone constants, mockup PX4 tuning (S1: step rule failed marginally)"


def run_label(gt_topic: str, point: str | None) -> str:
    """The run's label (2026-12-04): the mockup's text for the mockup model, else the model and, for runs that use
    the PX4CL model (point not None), its point."""
    model = gt_topic.split("/")[2] if gt_topic.count("/") >= 3 else gt_topic
    if model.startswith("x500_sniff"):
        return LABEL
    return f"SITL, model {model} (see app/x500/params/ for its source)" + (f", PX4CL point {point}" if point else "")
NAN3 = [float("nan")] * 3


def axis_plan(c=(0.0, 0.0, 1.75), yaw0=math.pi / 2) -> list[tuple[str, float, list, float]]:
    """(name, duration, position, yaw) about the centre c."""
    x, y, z = c
    seq = [("static", 6.0, [x, y, z], yaw0)]
    for nm, d in (("x+", [1, 0, 0]), ("x-", [-1, 0, 0]), ("y+", [0, 1, 0]), ("y-", [0, -1, 0]),
                  ("z+", [0, 0, 1]), ("z-", [0, 0, -1])):
        seq += [(nm, 7.0, [x + d[0], y + d[1], z + d[2]], yaw0), (nm + "_back", 6.0, [x, y, z], yaw0)]
    seq += [("yaw+90", 7.0, [x, y, z], yaw0 + math.pi / 2), ("yaw+90_back", 6.0, [x, y, z], yaw0),
            ("yaw-90", 7.0, [x, y, z], yaw0 - math.pi / 2), ("yaw-90_back", 6.0, [x, y, z], yaw0),
            ("combined", 9.0, [x + 1.0, y + 1.0, z + 0.5], yaw0 + math.pi / 4), ("combined_back", 7.0, [x, y, z], yaw0)]
    return seq


EXC_STEPS = [((0.4, 0, 0), 2.0), ((0, 0, 0), 3.0), ((-0.4, 0, 0), 2.0), ((0, 0, 0), 3.0),
             ((0, 0.4, 0), 2.0), ((0, 0, 0), 3.0), ((0, -0.4, 0), 2.0), ((0, 0, 0), 3.0),
             ((0, 0, 0.2), 2.0), ((0, 0, 0), 3.0), ((0, 0, -0.2), 2.0), ((0, 0, 0), 3.0)]
EXC_FREQS = (0.1, 0.2, 0.35, 0.5, 0.8)           # Hz
EXC_AMPS = {0: (0.12, 0.10, 0.08, 0.06, 0.04), 1: (0.12, 0.10, 0.08, 0.06, 0.04), 2: (0.05, 0.04, 0.03, 0.02, 0.015)}
EXC_SINE_S = 30.0
EXC_STEP_S = sum(d for _, d in EXC_STEPS)


# H0 (2026-12-04) excitation for x500_est, up to 1.2 m/s horizontally (STOP S5b review: identify over the speeds the
# controller will use, inside the fence and the 10 deg envelope). Velocity pulses with ramps of 0.6 m/s^2 (a step
# would command Kv * dv = 2.2 m/s^2 with PX4's stock Kv 1.8, beyond the 10 deg envelope; 1.2 m/s^2 ramps were
# predicted at 9-11 deg in check_excite_hi.py, first design). Each direction is excited "through the centre": half
# a stroke out, a full stroke back through the start, half a stroke home, so the excursion is +-D, not 2D:
# x at 0.8 m/s, y at 1.0 m/s, 1.2 m/s along (3, +-4)/5 (the arena is longer in y; at 45 deg the model
# predicted 0.37 m to the fence), z at 0.3 m/s; then a 30 s multi-sine (peak per
# axis <= 0.64 m/s, worst-case acceleration 0.84 m/s^2 per axis). Checked offline with px4cl_model
# (check_excite_hi.py): fence margin and predicted tilt over a range of lags.
EXCH_RAMP = 0.6                                   # m/s^2 ramp rate
EXCH_REST = 1.5                                   # s at rest after each pulse


def _through(direction, speed, hold_half=0.0):
    """Three pulses along `direction` at `speed`: out (ramp, hold_half, ramp), back with twice the displacement,
    home. Displacement of a pulse = speed * (ramp time + hold)."""
    v = np.asarray(direction, float)
    v = speed * v / np.linalg.norm(v)
    r = speed / EXCH_RAMP
    return [(tuple(v), hold_half), (tuple(-v), r + 2 * hold_half), (tuple(v), hold_half)]


EXCH_PULSES = (_through((1, 0, 0), 0.8) + _through((0, 1, 0), 1.0) + _through((3, 4, 0), 1.2)
               + _through((3, -4, 0), 1.2) + _through((0, 0, 1), 0.3, hold_half=0.7))
EXCH_AMPS = {0: (0.30, 0.20, 0.08, 0.04, 0.02), 1: (0.30, 0.20, 0.08, 0.04, 0.02), 2: (0.05, 0.04, 0.03, 0.02, 0.015)}


def _pulse_len(v, hold):
    r = float(np.linalg.norm(v)) / EXCH_RAMP
    return 2 * r + hold + EXCH_REST


EXCH_STEP_S = sum(_pulse_len(v, h) for v, h in EXCH_PULSES)


def excite_hi_v(t: float, seed: int) -> np.ndarray:
    """H0 excitation velocity setpoint (arena frame) at active time t (ramped pulses, then the multi-sine)."""
    if t < 0:
        return np.zeros(3)
    acc = 0.0
    for v, hold in EXCH_PULSES:
        n = _pulse_len(v, hold)
        if t < acc + n:
            r = float(np.linalg.norm(v)) / EXCH_RAMP
            s = t - acc
            f = s / r if s < r else 1.0 if s < r + hold else max(0.0, (2 * r + hold - s) / r)
            return f * np.array(v, float)
        acc += n
    ts = t - EXCH_STEP_S
    if ts >= EXC_SINE_S:
        return np.zeros(3)
    ph = _exc_phases(int(seed))
    win = min(1.0, ts / 2.0, (EXC_SINE_S - ts) / 2.0)
    return np.array([win * sum(A * math.sin(2 * math.pi * f * ts + ph[ax, k])
                               for k, (f, A) in enumerate(zip(EXC_FREQS, EXCH_AMPS[ax]))) for ax in range(3)])


_EXC_PH: dict = {}


def _exc_phases(seed: int) -> np.ndarray:
    if seed not in _EXC_PH:                      # once per seed (s5a_excite_* first attempts: recomputing it on
        _EXC_PH[seed] = np.random.default_rng(seed).uniform(0, 2 * math.pi, (3, len(EXC_FREQS)))   # every call
    return _EXC_PH[seed]                         # stalled the stream callback > 0.1 s -> stale-mocap trip)


def excite_table(seed: int, duration: float, p0, dt: float = 0.005, fn=None):
    """(t, v_sp, p_sp) tabulated at dt; p_sp = p0 + trapezoid integral of v_sp. Built before arming."""
    fn = excite_v if fn is None else fn
    tt = np.arange(0.0, duration + 0.01, dt)
    vv = np.array([fn(x, seed) for x in tt])
    pp = np.concatenate([[np.zeros(3)], np.cumsum((vv[1:] + vv[:-1]) / 2 * dt, axis=0)])
    return tt, vv, pp + np.asarray(p0, float)


def excite_v(t: float, seed: int) -> np.ndarray:
    """S5a excitation velocity setpoint (arena frame) at active time t: velocity steps (+-0.4 m/s per horizontal
    axis, +-0.2 m/s in z, 2 s each, then 3 s at rest), then a 30 s multi-sine (five frequencies per axis, phases
    from the seed). The position setpoint is its integral (excite_p)."""
    if t < 0:
        return np.zeros(3)
    acc = 0.0
    for v, d in EXC_STEPS:
        if t < acc + d:
            return np.array(v, float)
        acc += d
    ts = t - EXC_STEP_S
    if ts >= EXC_SINE_S:
        return np.zeros(3)
    ph = _exc_phases(int(seed))
    win = min(1.0, ts / 2.0, (EXC_SINE_S - ts) / 2.0)                  # 2 s fade in / out
    return np.array([win * sum(A * math.sin(2 * math.pi * f * ts + ph[ax, k])
                                   for k, (f, A) in enumerate(zip(EXC_FREQS, EXC_AMPS[ax]))) for ax in range(3)])


def excite_p(t: float, seed: int, p0, dt: float = 0.005) -> np.ndarray:
    """Integral of excite_v from 0 to t (trapezoid), added to p0."""
    n = max(1, int(math.ceil(max(t, 0.0) / dt)))
    ts = np.linspace(0.0, max(t, 0.0), n + 1)
    vs = np.array([excite_v(x, seed) for x in ts])
    return np.asarray(p0, float) + np.trapz(vs, ts, axis=0)


def rss_kb() -> int | None:
    """The process's current resident set (kB), from /proc/self/statm (None where there is no /proc)."""
    try:
        return int(Path("/proc/self/statm").read_text().split()[1]) * (os.sysconf("SC_PAGE_SIZE") // 1024)
    except (OSError, ValueError, IndexError):
        return None


def idle_delta(idle0) -> dict | None:
    """The cpuidle entries since idle0 = (monotonic, cpuidle_usage()): per CPU and state, the totals, each state's
    share, and the entries per second per state over the whole machine."""
    t0, u0 = idle0
    u1 = cpuidle_usage()
    if not u0 or not u1:
        return None
    d = {c: {st: u1[c][st] - u0[c].get(st, 0) for st in u1[c]} for c in u1 if c in u0}
    tot = {}
    for c in d:
        for st, v in d[c].items():
            tot[st] = tot.get(st, 0) + v
    n, dt = sum(tot.values()) or 1, max(time.monotonic() - t0, 1e-9)
    return {"per_cpu": d, "total": tot, "share": {st: v / n for st, v in tot.items()},
            "per_s": {st: v / dt for st, v in tot.items()}, "seconds": dt}


def cpuidle_state() -> dict | None:
    """The machine's cpuidle states per CPU: {cpu: {state name: disabled (bool)}} from sysfs (None without it)."""
    out = {}
    for c in sorted(Path("/sys/devices/system/cpu").glob("cpu[0-9]*")):
        for st in sorted(c.glob("cpuidle/state*")):
            try:
                out.setdefault(c.name, {})[(st / "name").read_text().strip()] = (st / "disable").read_text().strip() == "1"
            except OSError:
                pass
    return out or None


def cpuidle_usage() -> dict | None:
    """The cpuidle entry counters per CPU and state ({cpu: {state name: usage}}; world-readable sysfs)."""
    out = {}
    for c in sorted(Path("/sys/devices/system/cpu").glob("cpu[0-9]*")):
        for st in sorted(c.glob("cpuidle/state*")):
            try:
                out.setdefault(c.name, {})[(st / "name").read_text().strip()] = int((st / "usage").read_text())
            except (OSError, ValueError):
                pass
    return out or None


PHASES = ("preflight", "takeoff", "hover_start", "active", "hold_end", "land", "done")


def start_pose(mode: str, ref: str, yaw_mode: str):
    if mode in ("b0", "b1", "nmpc", "px4cl", "sqp"):   # sqp: the C++ node's NMPC 2027 mode (spawn pose only)
        r = REF.ref_at(ref, 0.0, yaw_mode)
        return r.p.copy(), r.yaw
    if mode == "axis":
        return np.array([0.0, 0.0, 1.75]), math.pi / 2
    if mode in ("excite", "excite_hi"):
        return np.array([0.0, 0.0, 1.5]), math.pi / 2
    return np.array([0.0, 0.0, 1.5]), math.pi / 2


def ref_start_u(ref: str, yaw_mode: str = "tangent") -> np.ndarray:
    """(c) C3/C4 (2026-12-05): the reference's start velocity in normalized controls, clipped to the box (+-100): the
    first plan's rate window is centred on it instead of on 0 (u_curr at rest). Only used with --ref-start."""
    return np.clip(np.asarray(REF.ref_at(ref, 0.0, yaw_mode).v, float) / PC.M.U_SCALE, -100.0, 100.0)


def run(a) -> int:
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Float64MultiArray
    from px4_msgs.msg import (FailsafeFlags, OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                              VehicleLandDetected, VehicleOdometry, VehicleStatus)

    out = Path(a.out)
    PC.use_point(a.px4cl_point)             # H0: the PX4CL model point (default mockup_s5a = S5b/S6)
    p_start, yaw_start = start_pose(a.mode, a.ref, a.yaw_mode)
    nmpc = a.mode in ("nmpc_hover", "stall", "nmpc", "px4cl")
    cl = a.mode == "px4cl"
    PLM = PC if cl else PL                  # S5b: the closed-loop planner (planner_cl.py), same API
    active_s = {"b0": REF.DURATION, "b1": REF.DURATION, "nmpc": REF.DURATION, "px4cl": REF.DURATION, "excite": EXC_STEP_S + EXC_SINE_S, "excite_hi": EXCH_STEP_S + EXC_SINE_S, "axis": sum(s[1] for s in axis_plan()), "stale": 20.0}.get(a.mode, a.duration)

    class Arena(Node):
        def __init__(self):
            # (2026-12-07, go-callbacks-vehicle-bench 3) --system-time: the vehicle's time source (no /clock); the
            # bench re-stamps PX4's timestamps to this clock
            super().__init__("x500_arena", parameter_overrides=[Parameter("use_sim_time", value=not a.system_time)])
            self.gap_last, self.gap = {}, {"callback": {}, "stream": {}}   # the stall report (see _gap_mark)
            self.idle0 = (time.monotonic(), cpuidle_usage())   # (2026-12-07) the run's cpuidle entries (diag_config)
            self.__dict__.setdefault("cb_spans", [])     # (2026-12-07) main-thread callbacks: (start, end, kind);
            self.__dict__.setdefault("cb_kinds", [])     # rclpy's TimeSource subscribes /clock inside Node.__init__
            self.first_cb_wall = None
            self.rss_points = {}                                 # RSS entering/leaving active (set_phase), end
            q = I.px4_qos()
            t = I.msg_topic
            self.create_subscription(VehicleOdometry, t("/fmu/out/vehicle_odometry", VehicleOdometry), self.on_odom, q)
            self.create_subscription(VehicleStatus, t("/fmu/out/vehicle_status", VehicleStatus), self.on_status, q)
            self.create_subscription(VehicleLandDetected, t("/fmu/out/vehicle_land_detected", VehicleLandDetected),
                                     self.on_land, q)
            self.create_subscription(FailsafeFlags, t("/fmu/out/failsafe_flags", FailsafeFlags), self.on_fs, q)
            self.create_subscription(PoseStamped, "/x500/mocap_pose", self.on_mocap, 50)
            if cl and a.state_est == "n2b":
                from px4_msgs.msg import VehicleLocalPosition
                self.create_subscription(VehicleLocalPosition, t("/fmu/out/vehicle_local_position", VehicleLocalPosition),
                                         self.on_lpos, q)
            if not a.gt_off:                   # (HIL-K retry, 3.2 step 4: --gt-off, truth from the PC recording)
                self.create_subscription(Odometry, a.gt_topic, self.on_gt, qos_profile_sensor_data)
            self.pub_ocm = self.create_publisher(OffboardControlMode, t("/fmu/in/offboard_control_mode", OffboardControlMode), q)
            self.pub_sp = self.create_publisher(TrajectorySetpoint, t("/fmu/in/trajectory_setpoint", TrajectorySetpoint), q)
            self.pub_cmd = self.create_publisher(VehicleCommand, t("/fmu/in/vehicle_command", VehicleCommand), q)
            self.pub_cut = self.create_publisher(Float64MultiArray, "/x500/mocap_cut", 10)
            self.VC, self.OCM, self.TS = VehicleCommand, OffboardControlMode, TrajectorySetpoint
            self.unwrap = B.YawUnwrapper()
            if a.lean_callbacks and a.system_time:     # (2026-12-07) on system time ROS time is CLOCK_REALTIME: read
                self.now = lambda: time.time_ns() * 1e-9    # it directly (rclpy's Clock.now() costs ~10x more per call)
            if a.lean_callbacks:                         # (2026-12-07, go-callbacks-vehicle-bench 2) one message each,
                self._ocm, self._ts = self.OCM(), self.TS()     # reused: publish() serializes at the call
                self._ocm.position = True
                self._ts.jerk = np.full(3, np.nan, np.float32)
                self._ts.yawspeed = float("nan")
                self._nan3 = np.full(3, np.nan, np.float32)
            self.state = None              # latest BridgeState
            self.t_odom_recv = None
            self.mocap_capture = None
            self.status = None
            self.landed = None
            self.fs_offboard_lost = None
            self.sup = SV.Supervisor()
            # 2026-12-06 (go-k2-hilk-delay-stress section 3): the vehicle node's staleness limits and logs, and the
            # delay-stress emulation (default off). Streams of the emulation are seeded from the trial seed.
            ss = np.random.SeedSequence([int(a.seed), 6060])
            r_down_o, r_down_l, r_up = (np.random.default_rng(x) for x in ss.spawn(3))
            self.d_down_o, self.d_down_l = LS.Dist.parse(a.stress_down_odom), LS.Dist.parse(a.stress_down_lpos)
            self.d_up = LS.Dist.parse(a.stress_up)
            self.q_odom = LS.DelayQueue(self.d_down_o, r_down_o) if self.d_down_o.active else None
            self.q_lpos = LS.DelayQueue(self.d_down_l, r_down_l) if self.d_down_l.active else None
            self.q_up = LS.DelayQueue(self.d_up, r_up) if self.d_up.active else None
            self.r_up_charge = np.random.default_rng(ss.spawn(1)[0])
            self.stress = bool(self.q_odom or self.q_lpos or self.q_up or a.stress_node > 0 or a.stress_solve)
            self.stale = LS.StaleGuard(a.stale_odom, a.stale_acc, a.stale_ticks)
            self.phase, self.phase_t0 = "preflight", None
            self.events, self.result = [], None
            self.hold_p = None
            self.land_sent = False
            self.armed_once = False
            self.last_cmd_wall = 0.0
            self.settle_since = None
            self.active_t0 = None
            self.cut_sent = False
            self.logs = {k: [] for k in ("odom", "gt", "stream", "ticks", "status", "fs", "solves",
                                         "tickx", "lpos", "timesync", "uplink", "mocap", "stages")}  # last six: 12-06
            self.odom_raw = self.logs["odom_raw"] = [] if a.lean_callbacks else None
            self.tick_logs = not a.no_tick_logs          # (2026-12-06) per-tick solves/ticks/tickx rows
            if a.mode == "b1":
                self.logs["accff"] = []
            if a.mode in ("excite", "excite_hi"):
                self.exc_tab = excite_table(a.seed, active_s, p_start,
                                            fn=excite_hi_v if a.mode == "excite_hi" else excite_v)
            self.contacts = []
            # NMPC
            self.lock = threading.Lock()
            self.plans, self.expected, self.inflight = {}, {}, set()
            self.k = 0
            self.missed = 0
            self.overruns = 0
            self.hil = bool(cl and a.remote)
            self.hil_missed, self.hil_counted, self.hil_timeouts, self.hil_late = set(), set(), 0, 0
            self.hil_to = set()                         # ticks whose reply timed out (wall)
            self.hil_max_consec = 0
            if self.hil:
                self.logs["hil"] = []
            if nmpc:
                tf = a.stress_solve or a.charge_times          # (--charge-times: go-node-speed-hilk 3.6)
                self.delay = CD.ChargedDelay(a.seed, a.charge_mode, times=CD.load_times(LS.HERE / tf) if tf else None)
                if a.charge_fixed is not None:                 # (go-fixed-charge-hilk 2: the same charge every tick)
                    self.delay = CD.ChargedDelay(a.seed, "fixed_max", times=np.array([a.charge_fixed]))
                self.jobs = queue.Queue()
                if self.hil:
                    host, port = a.remote.rsplit(":", 1)
                    self.solver = HL.RemoteSolver(host, int(port), a.seed, timeout_s=a.remote_deadline)
                    self.event(f"HIL: solver {a.remote}, backend {self.solver.backend}, model {self.solver.model}, "
                               f"config {self.solver.config}")
                    if a.remote_model and self.solver.model != a.remote_model:   # W8 HIL: the board must run W8
                        self.solver.close()
                        raise SystemExit(f"HIL: the server reports model={self.solver.model}, not {a.remote_model}: "
                                         "refusing to run")
                else:
                    self.solver = (PC.Solver(PC.solver_binary(a.weights), a.seed) if cl
                                   else PL.Solver(PL.solver_binary(a.solver), a.seed))
                self.seq = PLM.PlanSequencer()
                if cl and a.ref_start:                # (c) C3/C4: the first plan's window centred on the reference start
                    self.seq.u_curr = ref_start_u(a.ref, a.yaw_mode)
                self.worker = threading.Thread(target=self.work, daemon=True)
                self.worker.start()
                self.create_timer(TS, self.tick)
            self.vhist = []                         # (PX4 sample time, ENU velocity): causal acceleration estimate
            self.phist, self.acc_buf = [], []       # N1 --state-est n2b: (t, p, v) odometry; (t, a ENU) from PX4's estimate
            self.n2b_used = self.n2b_fallback = 0
            self.last_sp = (p_start.copy(), np.zeros(3))
            self.create_timer(1.0 / STREAM_HZ, self.stream)
            if self.q_up is not None:
                self.create_timer(0.002, self.drain_up)          # stress: release setpoints at 2 ms resolution
            try:                                                 # the agent's timesync (real link; absent in SITL)
                from px4_msgs.msg import TimesyncStatus
                self.create_subscription(TimesyncStatus, t("/fmu/out/timesync_status", TimesyncStatus),
                                         self.on_timesync, q)
            except ImportError:
                pass

        # ------------------------------------------------------------ callbacks
        # (2026-12-06, go-gc-freeze-hilk-rerun 2) every executor callback is wrapped to stamp its entry: the largest
        # wall-time gap between consecutive callback entries, per phase, is the stall report (a stall of the process
        # blinds the supervisor and stops the stream). Explicit signatures: rclpy (Jazzy) inspects a callback's
        # parameters to decide what it passes.
        # The same for the stream: each publication (send) is stamped.
        def _gap_mark(self, kind):
            t = time.monotonic()
            last = self.gap_last.get(kind)
            if last is None and kind == "callback":
                self.first_cb_wall = t
            if last is not None:
                g, ph = t - last, getattr(self, "phase", None)
                m = self.gap[kind].get(ph)
                if m is None or g > m["gap_ms"] * 1e-3:
                    self.gap[kind][ph] = {"gap_ms": 1e3 * g, "wall": t, "t_sim": self.now(), "phase": ph}
            self.gap_last[kind] = t

        def _cb_mark(self):
            self._gap_mark("callback")
            return self.gap_last["callback"]

        # (2026-12-07, go-rtt-diagnostic-session 3.1) each callback's wall span and kind, for the main-thread
        # activity inside each solve window (analyze_hilk) and the callback rate per wall second
        def create_subscription(self, cls, topic, cb, qos, **kw):
            kinds = self.__dict__.setdefault("cb_kinds", [])     # (may run inside Node.__init__: /clock)
            kid = len(kinds)
            kinds.append(f"sub {topic}")

            def w(msg):
                t0, c0 = self._cb_mark(), time.thread_time()
                try:
                    return cb(msg)
                finally:
                    self.cb_spans.append((t0, time.monotonic(), kid, time.thread_time() - c0))
            return super().create_subscription(cls, topic, w, qos, **kw)

        def create_timer(self, period, cb, **kw):
            kinds = self.__dict__.setdefault("cb_kinds", [])
            kid = len(kinds)
            kinds.append(f"timer {1e3 * float(period):g} ms ({getattr(cb, '__name__', '?')})")

            def w():
                t0, c0 = self._cb_mark(), time.thread_time()
                try:
                    return cb()
                finally:
                    self.cb_spans.append((t0, time.monotonic(), kid, time.thread_time() - c0))
            return super().create_timer(period, w, **kw)

        def now(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def on_odom(self, m):
            if self.q_odom is not None:                 # stress: available d_down after arrival, order kept
                self.q_odom.push(self.now(), m)
                self.drain_down()
                return
            self._odom(m, self.now())

        def drain_down(self):
            now = self.now()
            if self.q_odom is not None:
                for rel, m in self.q_odom.pop_ready(now):
                    self._odom(m, rel)
            if self.q_lpos is not None:
                for rel, m in self.q_lpos.pop_ready(now):
                    self._lpos(m, rel)

        def _odom(self, m, t_avail):
            if a.lean_callbacks:
                return self._odom_lean(m, t_avail)
            s = B.odometry_to_state(int(m.pose_frame), m.position, m.q, int(m.velocity_frame), m.velocity,
                                    m.angular_velocity, self.unwrap, int(m.timestamp), int(m.timestamp_sample))
            self.state, self.t_odom_recv = s, t_avail
            if cl and s.valid:
                self.vhist.append((s.t_sample_us * 1e-6, s.x[6:9].copy()))
                if len(self.vhist) > 40:
                    self.vhist = self.vhist[-40:]
                if a.state_est == "n2b":
                    self.phist.append((s.t_sample_us * 1e-6, s.x[0:3].copy(), s.x[6:9].copy()))
                    if len(self.phist) > 100:
                        self.phist = self.phist[-100:]
            self.logs["odom"].append([self.t_odom_recv, time.monotonic(), m.timestamp * 1e-6, m.timestamp_sample * 1e-6,
                                      float(s.valid), *s.x])

        def _odom_lean(self, m, t_avail):
            """(2026-12-07, go-callbacks-vehicle-bench 2) _odom with state_bridge.odometry_lean (the same values; the
            Euler rates only when the full state is read) and the raw fields logged, converted to the odom log by the
            original function after the run."""
            ts, tss = int(m.timestamp), int(m.timestamp_sample)
            pf, vf = int(m.pose_frame), int(m.velocity_frame)
            s = B.odometry_lean(pf, m.position, m.q, vf, m.velocity, m.angular_velocity, self.unwrap, ts, tss)
            self.state, self.t_odom_recv = s, t_avail
            if cl and s.valid:
                if isinstance(s, B.LeanState):              # (tuples: their readers make arrays of the same values)
                    self.vhist.append((tss * 1e-6, s.vel))
                    if len(self.vhist) > 40:
                        del self.vhist[0]
                    if a.state_est == "n2b":
                        self.phist.append((tss * 1e-6, s.pos, s.vel))
                        if len(self.phist) > 100:
                            del self.phist[0]
                else:                                       # (body-frame velocity: the original's arrays)
                    self.vhist.append((s.t_sample_us * 1e-6, s.x[6:9].copy()))
                    if len(self.vhist) > 40:
                        del self.vhist[0]
                    if a.state_est == "n2b":
                        self.phist.append((s.t_sample_us * 1e-6, s.x[0:3].copy(), s.x[6:9].copy()))
                        if len(self.phist) > 100:
                            del self.phist[0]
            self.logs["odom_raw"].append((t_avail, time.monotonic(), ts, tss, pf, vf, m.position, m.q, m.velocity,
                                          m.angular_velocity))

        def on_lpos(self, m):
            """N1 --state-est n2b: PX4's own acceleration estimate (NED -> ENU), stamped with its sample time."""
            if self.q_lpos is not None:
                self.q_lpos.push(self.now(), m)
                self.drain_down()
                return
            self._lpos(m, self.now())

        def on_timesync(self, m):
            self.logs["timesync"].append([self.now(), m.timestamp * 1e-6, m.remote_timestamp * 1e-6,
                                          m.observed_offset * 1e-6, m.estimated_offset * 1e-6, m.round_trip_time * 1e-6])

        def _lpos(self, m, t_avail):
            self.logs["lpos"].append([t_avail, m.timestamp * 1e-6, m.timestamp_sample * 1e-6])
            self.acc_buf.append((m.timestamp_sample * 1e-6, B.T @ np.array([m.ax, m.ay, m.az], float)))
            if len(self.acc_buf) > 100:
                self.acc_buf = self.acc_buf[-100:]

        def n2b_x_pred(self, t_meas, t_apply, psp):
            """N1: the N2b starting state (state_est.n2b_state) from the buffers; setpoints = the ones sent (stream log)
            and, after the last one, the 50 Hz samples the stream will send from the plans in force. None if a buffer
            is not ready (then the node's own estimate is used and counted)."""
            if len(self.phist) < 2 or len(self.acc_buf) < 2 or len(self.logs["stream"]) < 2:
                return None
            st = self.logs["stream"][-40:]
            ts_ = [r[0] + a.stream_lead for r in st]        # a setpoint sent at t is meant for PX4 at t + lead
            ps_ = list(np.array([r[4:7] for r in st], float))            # (2026-12-06: one array call each,
            vs_ = list(np.nan_to_num(np.array([r[7:10] for r in st], float)))   # same values as per-row calls)
            with self.lock:
                plans = {kk: v for kk, v in self.plans.items()}
                expected = dict(self.expected)
            tf = ts_[-1] + 1.0 / STREAM_HZ
            while tf <= t_apply + 1e-9:
                ok = [kk for kk, (pl, se) in plans.items() if expected.get(kk, 1e9) <= tf and se <= expected[kk] + 1e-9]
                if ok:
                    p_sp, v_sp = plans[max(ok)][0].setpoint(tf)[0:2]
                else:
                    p_sp, v_sp = ps_[-1], vs_[-1]
                ts_.append(tf)
                ps_.append(np.asarray(p_sp, float))
                vs_.append(np.asarray(v_sp, float))
                tf += 1.0 / STREAM_HZ
            ot = np.array([r[0] for r in self.phist])
            at_ = np.array([r[0] for r in self.acc_buf])
            xs = SE.n2b_state(t_meas, t_apply, ot, np.array([r[1] for r in self.phist]), np.array([r[2] for r in self.phist]),
                              at_, np.array([r[1] for r in self.acc_buf]), SE.sp_from_log(ts_, ps_, vs_))
            return np.concatenate([xs[0:9], psp])

        def on_status(self, m):
            if self.status is None or m.nav_state != self.status.nav_state or m.arming_state != self.status.arming_state:
                self.logs["status"].append([self.now(), int(m.nav_state), int(m.arming_state), float(m.failsafe)])
            self.status = m

        def on_land(self, m):
            self.landed = bool(m.landed)

        def on_fs(self, m):
            v = bool(m.offboard_control_signal_lost)
            if v != self.fs_offboard_lost:
                self.logs["fs"].append([self.now(), float(v), float(m.local_position_invalid)])
            self.fs_offboard_lost = v

        def on_mocap(self, m):
            # the NEWEST capture seen: frames arrive in arrival order, so a spike-delayed frame carries an older
            # capture than frames already received (run s2_axis_seed1_r2: the age jumped to 0.1 s on a spike)
            c = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            self.mocap_capture = c if self.mocap_capture is None else max(self.mocap_capture, c)
            self.logs["mocap"].append([self.now(), time.monotonic(), c])     # (HIL-K retry: per-message receipt)

        def on_gt(self, m):
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            p, o = m.pose.pose.position, m.pose.pose.orientation
            self.logs["gt"].append([st, p.x, p.y, p.z, o.w, o.x, o.y, o.z])
            faces = SV.net_contact([p.x, p.y, p.z])        # truth: logged as a crash, never used for control
            if faces:
                if not self.contacts or st - self.contacts[-1][0] > 0.5:
                    self.event(f"NET CONTACT (truth): {','.join(faces)}")
                self.contacts.append([st, ",".join(faces)])

        # ------------------------------------------------------------ helpers
        def event(self, name):
            self.events.append({"event": name, "t_sim": self.now(), "wall": time.monotonic(), "phase": self.phase})
            self.get_logger().info(name)

        def set_phase(self, ph):
            prev = getattr(self, "phase", None)
            if ph == "active" or prev == "active":         # (go-gc-freeze-hilk-rerun 2) before the GC change
                self.rss_points["enter_active" if ph == "active" else "leave_active"] = {
                    "rss_kb": rss_kb(), "t_sim": self.now(), "gc_freeze_count": gc.get_freeze_count()}
            self.phase, self.phase_t0 = ph, self.now()
            self.event(f"phase {ph}")
            if a.gc_pause_active:
                # (2026-12-06, go-fixed-charge-hilk 3.1) the cyclic garbage collector's passes over the growing log
                # rows stalled single ticks by up to 37 ms on the A53; it is paused for the active phase (the objects
                # frozen before and after, below). Values are unchanged: reference counting still frees everything
                # that is not a cycle, and a collection never changes what the node computes.
                # No full collection at either change (HIL-K plumbing 3, 2026-12-06: on the A53 gc.collect() held the
                # GIL ~118 ms entering active and ~200 ms leaving it, the latter tripping the stale-mocap check): the
                # objects that exist are frozen into the permanent generation instead, so no later pass scans them
                # (their cycles, if any, stay allocated until the process ends).
                if ph == "active":
                    gc.freeze()
                    gc.disable()
                elif not gc.isenabled():
                    gc.freeze()
                    gc.enable()

        def cmd(self, c, p1=0.0, p2=0.0):
            # (2026-12-10, go-step4-readiness 3.1) addressed to the vehicle's own system and component, from its
            # vehicle_status (the 6C runs MAV_SYS_ID 2: a command to system 1 would be ignored); none before a status
            st = self.status
            if st is None:
                return
            tgt = (int(st.system_id), int(st.component_id))
            if tgt != getattr(self, "cmd_target", None):
                self.cmd_target = tgt
                self.event(f"vehicle_command target system {tgt[0]} component {tgt[1]} (from vehicle_status)")
            ts = self.state.t_us if self.state is not None else 0
            self.pub_cmd.publish(I.vehicle_command(self.VC, c, ts, p1, p2, *tgt))

        def send(self, p_enu, v_enu, yaw_enu, source, a_enu=None):
            if a.lean_callbacks and self.q_up is None:
                return self._send_lean(p_enu, v_enu, yaw_enu, source, a_enu)
            self._gap_mark("stream")
            p, v, y = B.setpoint_to_ned(p_enu, v_enu if v_enu is not None else [0, 0, 0], yaw_enu)
            ts = self.state.t_us if self.state is not None else 0
            o = self.OCM()
            o.timestamp = ts
            o.position = True
            s = self.TS()
            s.timestamp = ts
            s.position = [float(x) for x in p]
            s.velocity = [float(x) for x in v] if v_enu is not None else NAN3
            s.acceleration = [float(x) for x in B.T @ np.asarray(a_enu, float)] if a_enu is not None else NAN3
            s.jerk = NAN3
            s.yaw = float(y)
            s.yawspeed = float("nan")
            if self.q_up is not None:                   # stress: each setpoint reaches PX4 d_up after it is sent
                self.q_up.push(self.now(), (o, s))
                self.drain_up()
            else:
                self.pub_ocm.publish(o)
                self.pub_sp.publish(s)
            if a_enu is not None:
                self.logs["accff"].append([self.now(), *a_enu, *s.acceleration])
            vv = list(v_enu) if v_enu is not None else NAN3
            self.last_sp = (np.asarray(p_enu, float).copy(), np.asarray(v_enu if v_enu is not None else [0, 0, 0], float))
            self.logs["stream"].append([self.now(), time.monotonic(), PHASES.index(self.phase), source, *p_enu, *vv,
                                        yaw_enu])

        def _send_lean(self, p_enu, v_enu, yaw_enu, source, a_enu=None):
            """(2026-12-07, go-callbacks-vehicle-bench 2) send() with the two messages reused and the NED conversion
            in plain floats (state_bridge.setpoint_to_ned_lean): the same published fields, the same logs."""
            self._gap_mark("stream")
            p, v, y = B.setpoint_to_ned_lean(p_enu, v_enu if v_enu is not None else (0.0, 0.0, 0.0), yaw_enu)
            ts = self.state.t_us if self.state is not None else 0
            o, s = self._ocm, self._ts
            o.timestamp = ts
            s.timestamp = ts
            s.position = np.array(p, np.float32)
            s.velocity = np.array(v, np.float32) if v_enu is not None else self._nan3
            s.acceleration = [float(x) for x in B.T @ np.asarray(a_enu, float)] if a_enu is not None else self._nan3
            s.yaw = float(y)
            self.pub_ocm.publish(o)
            self.pub_sp.publish(s)
            if a_enu is not None:
                self.logs["accff"].append([self.now(), *a_enu, *s.acceleration])
            vv = list(v_enu) if v_enu is not None else NAN3
            self.last_sp = (np.asarray(p_enu, float).copy(), np.asarray(v_enu if v_enu is not None else [0, 0, 0], float))
            self.logs["stream"].append([self.now(), time.monotonic(), PHASES.index(self.phase), source, *p_enu, *vv,
                                        yaw_enu])

        def finish(self, outcome, reason=""):
            if self.result is None:
                self.result = {"outcome": outcome, "reason": reason}
                self.event(f"done: {outcome} {reason}")
            self.phase = "done"

        # ------------------------------------------------------------ NMPC tick and worker
        def drain_up(self):
            if self.q_up is None:
                return
            for rel, (o, s) in self.q_up.pop_ready(self.now()):
                self.pub_ocm.publish(o)
                self.pub_sp.publish(s)
                self.logs["uplink"].append([rel, s.timestamp * 1e-6])

        def tick(self):
            m_tick0 = time.monotonic()                  # (2026-12-06) the tick's start, for the stages log
            self.drain_down()
            if self.phase != "active" or self.sup.failed or self.state is None or not self.state.valid:
                return
            c0, w0_ = time.thread_time(), time.perf_counter()
            now = self.now()
            self.k += 1
            k = self.k
            t_meas = self.state.t_sample_us * 1e-6
            odom_age = now - t_meas
            acc_age = (now - self.acc_buf[-1][0]) if self.acc_buf else math.inf
            stale_o = stale_a = False
            if cl:
                stale_o, stale_a, trip = self.stale.update(odom_age, acc_age, a.state_est == "n2b")
                if trip:
                    self.sup.fail(now, "stale", f"{self.stale.run} consecutive stale ticks (odometry age "
                                  f"{odom_age:.3f} s, ax/ay age {acc_age:.3f} s; limits {a.stale_odom}, {a.stale_acc})")
            if stale_o:                                   # hold the previous plan: no solve on a stale state
                self.logs["tickx"].append([k, now, t_meas, odom_age, acc_age, 1.0, 0.0, time.thread_time() - c0,
                                           0.0, 0.0, 0.0, 0.0, float("nan"), time.perf_counter() - w0_])
                return
            if self.stress:                             # node + solve + uplink: t_apply = when the plan reaches PX4
                charge_s = self.delay.draw()[0]
                c_up = self.d_up.draw(self.r_up_charge)
                charge = a.stress_node + charge_s + c_up
            else:
                charge_s, charge = self.delay.draw()
                c_up = CD.T_HOST_PX4
            t_apply = now + charge
            x_pred = B.extrapolate(self.state.x, t_apply - t_meas)
            x_meas = self.state.x.copy()
            if cl:
                # closed-loop model state [p, v, a, p_sp]: a = causal difference of the estimate's velocity over
                # ~80 ms (lag ~40 ms against tau_xy 0.53 s); p_sp at t_apply = the active plan's p_sp there, or the
                # last sent setpoint before the first plan. Extrapolated to t_apply: p += v dt, v += a dt, a held.
                t_old, v_old = next(((t, v) for t, v in self.vhist if t >= t_meas - 0.08), self.vhist[0])
                acc = (self.state.x[6:9] - v_old) / max(t_meas - t_old, 1e-3) if t_meas > t_old else np.zeros(3)
                with self.lock:
                    ready = [kk for kk, (pl, se) in self.plans.items() if self.expected.get(kk, 1e9) <= t_apply]
                    cur = self.plans[max(ready)][0] if ready else None
                psp = cur.p_sp_at(t_apply) if cur is not None else \
                    self.last_sp[0] + self.last_sp[1] * (t_apply - now - a.stream_lead)
                dt = t_apply - t_meas
                x_meas = np.concatenate([self.state.x[0:3], self.state.x[6:9], [acc[0], acc[1], 0.0], psp])
                x_pred = np.concatenate([x_meas[0:3] + x_meas[3:6] * dt, x_meas[3:6] + x_meas[6:9] * dt,
                                         x_meas[6:9], psp])
                n2b_wall = 0.0
                if a.state_est == "n2b" and stale_a:  # ax/ay stale: the node estimate for this tick (counted)
                    self.n2b_fallback += 1
                elif a.state_est == "n2b":            # N1: the N2b estimate replaces p, v, a (p_sp unchanged)
                    w_ = time.perf_counter()
                    xn = self.n2b_x_pred(t_meas, t_apply, psp)
                    n2b_wall = time.perf_counter() - w_
                    if xn is None:
                        self.n2b_fallback += 1
                    else:
                        x_pred = xn
                        self.n2b_used += 1
                xref = np.zeros((PC.NH, 12))
                for i in range(PC.NH):
                    xref[i, 0:3] = REF.ref_p(a.ref, t_apply - self.active_t0 + (i + 1) * TS)    # = ref_at(...).p
            elif a.mode == "nmpc":                       # reference window: stage i at t_apply + (i+1) Ts (active time)
                xref = REF.solver_xref(a.ref, t_apply - self.active_t0, PL.NH, TS, a.yaw_mode)
                xref[:, 5] += x_pred[5] + B.wrap_pi(xref[0, 5] - x_pred[5]) - xref[0, 5]   # same yaw branch as x
            else:
                xref = np.tile(np.r_[p_start, [0, 0, x_pred[5] + B.wrap_pi(yaw_start - x_pred[5])], [0] * 6], (PL.NH, 1))
            with self.lock:
                self.expected[k] = t_apply
                busy = bool(self.inflight)
                if not busy:
                    self.inflight.add(k)
            if busy:
                self.overruns += 1
                return
            job = {"k": k, "t_tick": now, "t_meas": t_meas, "charge_solve": charge_s, "charge": charge,
                   "t_apply": t_apply, "x_meas": x_meas, "x_pred": x_pred, "xref": xref,
                   "m_tick0": m_tick0, "m_n2b": n2b_wall if cl else 0.0}
            if self.hil and not a.stall_at:
                # (2026-12-06, go-node-speed-hilk 3.2) HIL: the tick sends the request itself, so it leaves without
                # waiting for the worker thread to wake; the worker reads the reply. Same request: nothing is in
                # flight here, so the previous solve has already updated u_curr and warm (seq.update before the
                # inflight discard), exactly what the worker would read at its start.
                job["u_curr"], job["warm"] = self.seq.u_curr.copy(), self.seq.warm.copy()
                self.solver.send(x_pred, xref, job["u_curr"], job["warm"])
                job["sent"] = True
            job["m_tick1"] = time.monotonic()
            self.jobs.put(job)
            if self.tick_logs:
                self.logs["tickx"].append([k, now, t_meas, odom_age, acc_age, float(bool(stale_a)),
                                       float(cl and a.state_est == "n2b" and not stale_a), time.thread_time() - c0,
                                           n2b_wall if cl else 0.0, a.stress_node if self.stress else 0.0, charge_s,
                                           c_up, t_apply - t_meas, time.perf_counter() - w0_])

        def work(self):
            while True:
                job = self.jobs.get()
                if job is None:
                    return
                w0, s0 = time.monotonic(), self.now()
                if a.stall_at and job["k"] == a.stall_at:
                    time.sleep(a.stall_s)                       # deliberate stall (stall test)
                if job.get("sent"):
                    u_curr, warm = job["u_curr"], job["warm"]
                else:
                    u_curr, warm = self.seq.u_curr.copy(), self.seq.warm.copy()
                if self.hil:
                    try:
                        useq, J = (self.solver.receive() if job.get("sent") else
                                   self.solver.solve(job["x_pred"], job["xref"], u_curr, warm))
                    except HL.SolveTimeout:
                        with self.lock:
                            self.hil_timeouts += 1
                            self.hil_to.add(job["k"])
                            self.inflight.discard(job["k"])
                        self.logs["hil"].append([job["k"], job["t_apply"], w0, time.monotonic(), 1.0,
                                                 float("nan"), float("nan"), float("nan")])
                        continue                                  # no plan for k: the previous one is held
                    self.logs["hil"].append([job["k"], job["t_apply"], w0, time.monotonic(), 0.0,
                                             *self.solver.timing[-1]])
                else:
                    useq, J = self.solver.solve(job["x_pred"], job["xref"], u_curr, warm)
                self.seq.update(useq)
                states = PLM.rollout(job["x_pred"], useq)
                diag = PLM.diagnostics(useq, states)
                w1, s1 = time.monotonic(), self.now()
                plan = PLM.Plan(job["k"], job["t_apply"], states, useq, J)
                if a.lean_callbacks and cl:
                    PC.lean_tables(plan)                         # (the stream's setpoint tables, made here)
                with self.lock:
                    self.plans[job["k"]] = (plan, s1)
                    self.inflight.discard(job["k"])
                # (2026-12-06, go-node-speed-hilk 3.1) wall stages of this tick: the tick's start, N2b, the tick's
                # end, the job's start, request sent, reply read, setpoint ready (the plan stored), all monotonic
                mk = self.solver.marks if self.hil else (float("nan"),) * 3
                tm = self.solver.timing[-1] if self.hil else (float("nan"),) * 3
                sm = getattr(self.solver, "srv_marks", (float("nan"),) * 2) if self.hil else (float("nan"),) * 2
                self.logs["stages"].append([job["k"], job["m_tick0"], job["m_n2b"], job["m_tick1"], w0, mk[1], mk[2],
                                            time.monotonic(), *tm, mk[0], *sm])
                if not self.tick_logs:
                    continue
                # solver inputs and outputs (arithmetic check, horizon model check), predicted positions (plan error)
                self.logs["solves"].append([job["k"], job["t_apply"], *job["x_pred"], *u_curr, *warm.ravel(),
                                            *useq.ravel(), *job["xref"].ravel(), *states[:, 0:3].ravel(), J])
                self.logs["ticks"].append([job["k"], job["t_tick"], job["t_meas"], job["charge_solve"], job["charge"],
                                           job["t_apply"], w0, w1, s0, s1, float(s1 <= job["t_apply"]), J,
                                           diag["infeasible_stage_frac"], diag["w_min"], diag["w_max"],
                                           diag["pred_over_tilt"], diag["pred_max_tilt_deg"], *job["x_meas"],
                                           *job["x_pred"], *useq[0]])

        def hil_setpoint(self, now):
            """HIL: the latest due plan that was ready by its t_apply; a due tick without one is a miss (held)."""
            with self.lock:
                due = sorted(k for k, ta in self.expected.items() if ta <= now)
                if not due:
                    return None
                kd = due[-1]
                ok = [k for k in due if k in self.plans and self.plans[k][1] <= self.expected[k] + 1e-9]
                if ok:
                    # (2026-12-06, go-node-speed-hilk 3.2) drop ticks older than ok[-1]: every later query (this
                    # stream at a later time, the tick at its t_apply, N2b after the last stream row) asks about a
                    # time >= now, where ok[-1] still qualifies, so an older plan can never be the latest one again;
                    # ok[-1] and kd stay. Keeps the scans here, in the tick and in N2b short instead of growing.
                    for kk in [kk for kk in self.expected if kk < ok[-1]]:
                        del self.expected[kk]
                    for kk in [kk for kk in self.plans if kk < ok[-1]]:
                        del self.plans[kk]
                newly = kd not in self.hil_counted
                self.hil_counted.add(kd)
                why = ("timeout" if kd in self.hil_to else "late" if kd in self.plans or kd in self.inflight
                       else "skipped")
            if newly and (not ok or ok[-1] != kd):
                self.hil_missed.add(kd)
                if kd in self.plans:
                    self.hil_late += 1                            # replied in time (wall) but after t_apply (sim)
                consec = 1
                while kd - consec in self.hil_missed:
                    consec += 1
                self.hil_max_consec = max(self.hil_max_consec, consec)
                self.event(f"HIL miss k {kd} ({why}), holding plan "
                           f"{ok[-1] if ok else None}; {consec} consecutive")
                if consec >= a.hil_max_consecutive:
                    self.missed += 1
                    self.sup.deadline_missed(now, f"HIL: {consec} consecutive missed ticks (k {kd})")
                    return "missed"
            if not ok:
                return None
            pl = self.plans[ok[-1]][0]
            return PC.setpoint_lean(pl, now) if getattr(pl, "lean", None) is not None else pl.setpoint(now)

        def nmpc_setpoint(self, now):
            if self.hil:
                return self.hil_setpoint(now)
            node_now = now
            with self.lock:                          # link_stress.due_plan: the rule, and the uplink accounting
                kd, on_time, now = LS.due_plan(self.expected, {kk: v[1] for kk, v in self.plans.items()}, node_now,
                                               a.stream_lead)
                if kd is None:
                    return None
                entry = self.plans.get(kd)
            if entry is None or not on_time:
                self.missed += 1
                self.sup.deadline_missed(now, f"plan {kd} not ready by t_apply {self.expected[kd]:.3f}")
                return "missed"
            return entry[0].setpoint(now if cl else now + a.lead)     # S5b: no lead

        # ------------------------------------------------------------ 50 Hz stream (never blocks)
        def stream(self):
            self.drain_down()
            self.drain_up()
            now = self.now()
            st = self.status
            if self.phase == "done":
                return
            x = (self.state.x_lean if a.lean_callbacks and isinstance(self.state, B.LeanState) else self.state.x) \
                if self.state is not None else None
            valid = self.state is not None and self.state.valid
            mocap_age = (now - self.mocap_capture) if self.mocap_capture is not None else math.inf
            odom_age = (now - self.t_odom_recv) if self.t_odom_recv is not None else math.inf
            if self.phase == "preflight":
                # PX4's pre_flight_checks_pass is for the CURRENT mode; at boot that is Hold, which needs a global
                # position (none without GPS). So: stream, switch to Offboard, and arm only once Offboard is active
                # and its checks pass (first arena run, s2_axis_seed1_20261123_195317, waited at Hold).
                if valid and st is not None and mocap_age < 0.1:
                    self.send(p_start, None, yaw_start, 0)
                    if self.phase_t0 is None:
                        self.phase_t0 = now
                    if st.nav_state == I.NAV_STATE_OFFBOARD and st.arming_state == I.ARMING_STATE_ARMED:
                        self.armed_once = True
                        self.set_phase("takeoff")
                    elif now - self.phase_t0 > 1.0 and time.monotonic() - self.last_cmd_wall > 1.0 and not self.armed_once:
                        self.last_cmd_wall = time.monotonic()
                        if st.nav_state != I.NAV_STATE_OFFBOARD:
                            self.cmd(I.CMD_DO_SET_MODE, 1.0, I.PX4_CUSTOM_MAIN_MODE_OFFBOARD)
                        elif st.pre_flight_checks_pass:
                            self.cmd(I.CMD_COMPONENT_ARM_DISARM, 1.0)
                if self.phase_t0 is not None and now - self.phase_t0 > 60.0:
                    self.finish("failed", f"preflight: not armed in Offboard within 60 s (nav_state "
                                f"{getattr(st, 'nav_state', None)}, checks {getattr(st, 'pre_flight_checks_pass', None)})")
                elif self.phase_t0 is None and time.monotonic() - t_wall0 > 240.0:
                    self.finish("failed", f"preflight: no valid state / status / fresh mocap after 240 s wall "
                                f"(valid {valid}, status {st is not None}, mocap age {mocap_age:.3f})")
                return
            if a.lean_callbacks and isinstance(self.state, B.LeanState):
                action = self.sup.check_lean(now, self.phase, self.state.x9 if valid else None, valid, mocap_age,
                                             odom_age)
            else:
                action = self.sup.check(now, self.phase, x, valid, mocap_age, odom_age)
            if self.phase in ("takeoff", "hover_start", "active", "hold_end") and st is not None and \
                    st.arming_state != I.ARMING_STATE_ARMED:
                self.sup.fail(now, "disarmed", f"disarmed by PX4 in {self.phase}")
                self.finish("failed", "; ".join(self.sup.reasons))
                return
            if action != "ok" and self.phase != "land":
                if self.hold_p is None:
                    self.hold_p = x[0:3].copy() if valid else p_start
                    self.hold_yaw = x[5] if valid else yaw_start
                    self.event(f"supervisor: {self.sup.reasons[0]}")
                if action == "hold":
                    self.send(self.hold_p, [0, 0, 0], self.hold_yaw, 2)
                    return
                self.set_phase("land")
            if self.phase == "land":
                if not self.land_sent:
                    self.cmd(I.CMD_NAV_LAND)
                    self.land_sent = True
                if self.landed and st is not None and st.arming_state == I.ARMING_STATE_DISARMED:
                    self.finish("failed" if self.sup.failed else "complete", "; ".join(self.sup.reasons))
                elif now - self.phase_t0 > 40.0:
                    self.finish("incomplete", "landing not confirmed")
                return
            t_ph = now - self.phase_t0
            if self.phase == "takeoff":
                self.send(p_start, None, yaw_start, 0)
                ok = valid and np.linalg.norm(x[0:3] - p_start) < SETTLE_POS and np.linalg.norm(x[6:9]) < SETTLE_VEL
                self.settle_since = (self.settle_since or now) if ok else None
                if self.settle_since is not None and now - self.settle_since >= SETTLE_HOLD:
                    self.set_phase("hover_start")
                elif t_ph > TAKEOFF_MAX:
                    self.sup.fail(now, "takeoff", "did not settle at the start point")
                return
            if self.phase == "hover_start":
                self.send(p_start, [0, 0, 0], yaw_start, 0)
                if t_ph >= HOVER_START_S:
                    self.active_t0 = now
                    self.set_phase("active")
                return
            if self.phase == "active":
                ta = now - self.active_t0
                if ta >= active_s:
                    self.end_p, self.end_yaw = (REF.ref_at(a.ref, REF.DURATION, a.yaw_mode).p, REF.ref_at(
                        a.ref, REF.DURATION, a.yaw_mode).yaw) if a.mode in ("b0", "b1", "nmpc", "px4cl") else (p_start, yaw_start)
                    if a.mode == "axis":
                        self.end_p, self.end_yaw = axis_plan()[-1][2], axis_plan()[-1][3]
                    self.set_phase("hold_end")
                elif a.mode in ("b0", "b1"):
                    r = REF.ref_at(a.ref, ta + a.stream_lead, a.yaw_mode)   # stress: ahead by the uplink median
                    self.send(r.p, r.v, r.yaw, 0, r.a if a.mode == "b1" else None)
                    return
                elif a.mode in ("excite", "excite_hi"):
                    tt, vv, pp = self.exc_tab                  # built in __init__, before arming
                    i = min(int(ta / 0.005), len(tt) - 1)
                    self.send(pp[i], vv[i], yaw_start, 0)
                    return
                elif a.mode == "axis":
                    acc = 0.0
                    for nm, d, p, yw in axis_plan():
                        if ta < acc + d:
                            if not self.events or self.events[-1]["event"] != f"axis {nm}":
                                self.event(f"axis {nm}")
                            self.send(p, None, yw, 0)
                            break
                        acc += d
                    return
                elif a.mode == "stale":
                    if ta >= 8.0 and not self.cut_sent:
                        self.cut_sent = True
                        m = Float64MultiArray()
                        m.data = [now, now + 3.0]
                        self.pub_cut.publish(m)
                        self.event("mocap cut sent [t, t + 3 s)")
                    self.send(p_start, [0, 0, 0], yaw_start, 0)
                    return
                else:                                              # NMPC modes
                    sp = self.nmpc_setpoint(now)
                    if sp is None:
                        self.send(p_start, [0, 0, 0], yaw_start, 0)
                    elif sp == "missed":                           # hold in THIS cycle (stall_seed1: a skipped
                        self.hold_p = x[0:3].copy() if valid else p_start      # publication left a 40 ms gap)
                        self.hold_yaw = x[5] if valid else yaw_start
                        self.event(f"supervisor: {self.sup.reasons[0]}")
                        self.send(self.hold_p, [0, 0, 0], self.hold_yaw, 2)
                    else:
                        p, v, yw = sp
                        if not np.isfinite(yw):                    # S5b: the reference's yaw, passed through
                            yw = (REF.ref_yaw(a.ref, now - self.active_t0, a.yaw_mode) if a.lean_callbacks
                                  else REF.ref_at(a.ref, now - self.active_t0, a.yaw_mode).yaw)
                        self.send(p, v, yw, 1)
                    return
            if self.phase == "hold_end":
                self.send(self.end_p, [0, 0, 0], self.end_yaw, 0)
                if now - self.phase_t0 >= HOLD_END_S:          # (t_ph is stale when active ended this call)
                    self.set_phase("land")

    # HIL-K retry (3.2 step 4): --clock-topic remaps the node's sim-time source (e.g. /clock_thin from clock_relay.py)
    rclpy.init(args=["--ros-args", "-r", f"/clock:={a.clock_topic}"] if a.clock_topic else None)
    if a.switch_interval > 0:              # (2026-12-06, go-node-speed-hilk 3.2) how soon a waiting thread (the solve
        sys.setswitchinterval(a.switch_interval)   # worker on a reply or a new job) gets the GIL; scheduling only
    node = Arena()
    # (go-replay-rule-hilk 2.2) the node's own full (generation 2) collections, with wall time, length and phase:
    # one monotonic call per collection; the phase is read, not computed (no clock call inside the GC)
    gc_full, gc_t0 = [], [0.0]

    def gc_cb(ph, inf):
        if inf.get("generation") != 2:
            return
        if ph == "start":
            gc_t0[0] = time.monotonic()
        else:
            gc_full.append({"wall": gc_t0[0], "ms": 1e3 * (time.monotonic() - gc_t0[0]),
                            "phase": getattr(node, "phase", None), "collected": inf.get("collected")})
    gc.callbacks.append(gc_cb)
    t_wall0 = time.monotonic()
    try:
        while rclpy.ok() and node.phase != "done" and time.monotonic() - t_wall0 < a.wall_limit:
            rclpy.spin_once(node, timeout_sec=0.01)
        if node.phase != "done":
            node.finish("incomplete", f"wall-time limit {a.wall_limit} s")
    finally:
        if nmpc:
            node.jobs.put(None)
            node.solver.close()
        if node.odom_raw is not None:                     # (--lean-callbacks) the odom log, by the original function
            uw = B.YawUnwrapper()
            for (t_av, mono, ts, tss, pf, vf, po, qq, ve, av) in node.logs.pop("odom_raw"):
                s_ = B.odometry_to_state(pf, po, qq, vf, ve, av, uw, ts, tss)
                node.logs["odom"].append([t_av, mono, ts * 1e-6, tss * 1e-6, float(s_.valid), *s_.x])
        for k, v in node.logs.items():
            np.savez_compressed(out / f"{k}.npz", a=np.array(v, float))
        np.savez_compressed(out / "cbspans.npz", a=np.array(node.cb_spans, float).reshape(-1, 4),
                            kinds=np.array(node.cb_kinds))
        tl = np.array(node.logs["ticks"], float) if node.logs["ticks"] else np.zeros((0, 17))
        label = run_label(a.gt_topic, a.px4cl_point if cl else None)
        if nmpc and node.hil:
            label = "HIL engineering (Gazebo SITL plant, KV260 board solver over TCP; no tracking claim); " + label
        gc.callbacks.remove(gc_cb)                            # (the after-run collection is not the node's run)
        rss_end = {"rss_kb": rss_kb(), "t_sim": node.now(), "gc_freeze_count": gc.get_freeze_count()}
        if a.gc_pause_active:     # what the freeze left behind: the objects one full collection frees after the run
            gc.unfreeze()         # (the node has stopped spinning; a stall here costs nothing)
            w0 = time.monotonic()
            rss_end["after_full_collect"] = {"collected": gc.collect(), "rss_kb": rss_kb(), "wall_start": w0}
        info = {"label": label, "px4cl_point": a.px4cl_point if cl else None,
                "mode": a.mode, "ref": a.ref, "yaw_mode": a.yaw_mode, "seed": a.seed,
                "solver": (f"board {a.remote}" if node.hil else a.solver) if nmpc else None,
                "weights": a.weights if cl else None,
                "nu": PLM.NU if cl else 4, "charge_mode": a.charge_mode if nmpc else None,
                "charge_times": a.charge_times, "switch_interval": a.switch_interval,
                "charge_fixed": a.charge_fixed, "gc_pause_active": bool(a.gc_pause_active),
                "lead": a.lead, "stall": [a.stall_at, a.stall_s], "ref_start": bool(a.ref_start),
                "state_est": a.state_est if cl else None, "state_est_L_px4_s": SE.L_PX4 if cl and a.state_est == "n2b" else None,
                "state_est_ticks": {"n2b": node.n2b_used, "fallback": node.n2b_fallback} if cl and a.state_est == "n2b" else None, "start": [*p_start, yaw_start], "active_s": active_s,
                "result": node.result, "supervisor": {"failed": node.sup.failed, "reasons": node.sup.reasons,
                                                      "counts": node.sup.counts,
                                                      "min_fence_margin": node.sup.min_fence_margin,
                                                      "min_safety_margin": node.sup.min_safety_margin,
                                                      "max_tilt_deg": node.sup.max_tilt_deg},
                "nmpc": {"ticks": node.k, "missed_deadlines": node.missed, "overruns_skipped": node.overruns,
                         "solves": int(len(tl))} if nmpc else None,
                "hil": hil_summary(node, a) if nmpc and node.hil else None,
                "staleness": {"limits_s": {"odom": a.stale_odom, "acc": a.stale_acc}, "ticks": a.stale_ticks,
                              **node.stale.counts},
                "stress": stress_summary(node, a),
                "tick_cpu": LS.chain_summary([r[7] for r in node.logs["tickx"]]),
                "tick_wall": LS.chain_summary([r[13] for r in node.logs["tickx"]]),
                "n2b_wall": LS.chain_summary([r[8] for r in node.logs["tickx"] if r[8] > 0]),
                "events": node.events, "active_t0": node.active_t0,
                "net_contacts": {"n_samples": len(node.contacts), "first": node.contacts[0] if node.contacts else None},
                "gt_off": bool(a.gt_off), "clock_topic": a.clock_topic or "/clock",
                "diag_config": {"label": "go-rtt-diagnostic-session 3.3: the run's timing configuration",
                                "switch_interval_s": sys.getswitchinterval(),
                                "time_source": "system" if a.system_time else "sim (/clock)",
                                "lean_callbacks": bool(a.lean_callbacks),
                                "cpuidle_disabled": cpuidle_state(),
                                "cpuidle_usage_delta": idle_delta(node.idle0),
                                "server_stamps": bool(node.hil and any(np.isfinite(r[12]) for r in node.logs["stages"]
                                                                      if len(r) > 12))},
                "rss": {"label": "node process RSS (kB, /proc/self/statm) entering and leaving active (before the GC "
                                 "change) and at the end; with --gc-pause-active, what one full collection frees "
                                 "after the run", **node.rss_points, "end": rss_end},
                "stalls": {"label": "largest wall-time gaps between executor callback entries and between stream "
                                    "publications, overall and per phase (report, not a gate; go-gc-freeze-hilk-rerun 2)",
                           **{f"{k}_gap": max(v.values(), key=lambda m: m["gap_ms"]) if v else None
                              for k, v in node.gap.items()},
                           **{f"{k}_gap_per_phase": v for k, v in node.gap.items()},
                           "first_callback_wall": node.first_cb_wall,
                           "gc_full": {"label": "the node's generation-2 collections during the run (wall start, "
                                                "length, phase); the after-run RSS collection not included",
                                       "n": len(gc_full), "list": gc_full}},
                "log_columns": {
                    "odom": "t_recv_sim t_recv_wall t_px4 t_px4_sample valid x(12)",
                    "gt": "t_sim x y z qw qx qy qz (ENU / FLU->ENU)",
                    "stream": "t_sim t_wall phase source(0 direct,1 plan,2 hold) p(3) v(3) yaw (arena ENU)",
                    "ticks": "k t_tick t_meas charge_solve charge t_apply wall_start wall_end sim_start sim_end "
                             "ready_by_t_apply J infeasible_stage_frac w_min w_max pred_over_tilt pred_max_tilt_deg "
                             "x_meas(12) x_pred(12) u0(4)",
                    "status": "t_sim nav_state arming_state failsafe", "fs": "t_sim offboard_lost local_pos_invalid",
                    "solves": "k t_apply x_pred(12) u_curr(4) warm(25x4) useq(25x4) xref(25x12) plan_xyz(26x3) J",
                    "hil": "k t_apply wall_start wall_end timed_out rtt_s t_compute_s t_hw_s",
                    "tickx": "k t_tick t_meas odom_age acc_age stale_acc n2b_attempted cpu_tick_s n2b_wall_s charge_node "
                             "charge_solve charge_up chain(t_apply - t_meas) wall_tick_s",
                    "lpos": "t_avail t_px4 t_px4_sample", "timesync": "t_sim t_px4 remote observed_offset "
                    "estimated_offset rtt (s)", "uplink": "t_release(PX4 receive) t_setpoint_stamp",
                    "mocap": "t_recv_sim t_recv_wall_monotonic t_capture",
                    "cbspans": "wall_start wall_end kind cpu_s (main-thread callbacks; kinds in cbspans.npz 'kinds'; "
                               "cpu_s = the callback's thread CPU time, since 2026-12-07)",
                    "stages": "k m_tick0 n2b_s m_tick1 m_job0 m_sent m_reply m_ready rtt_s t_compute_s t_hw_s m_call "
                              "t_srv_recv t_srv_send (the last two: the server's stamps, NaN without them) "
                              "(monotonic s; HIL: request built from m_call, sent at m_sent (by the tick since "
                              "2026-12-06), reply read at m_reply, by hil_link.RemoteSolver)"}}
        if a.mode == "b1":
            info["log_columns"]["accff"] = "t_sim a_ff_enu(3) a_ff_ned(3, as sent)"
        (out / "arena.json").write_text(json.dumps(info, indent=1, default=float))
        print(json.dumps({"result": node.result, "supervisor": info["supervisor"], "nmpc": info["nmpc"],
                          "hil": info["hil"]}, default=float))
        node.destroy_node()
        rclpy.shutdown()
    return 0 if (node.result or {}).get("outcome") == "complete" else 2


def stress_summary(node, a) -> dict:
    """The emulation's configuration and its realized delays; the realized chain t_apply - t_meas per solved tick."""
    def realized(q):
        return LS.chain_summary([r[1] - r[0] for r in q.realized]) if q is not None else None
    return {"active": node.stress, "down_odom": a.stress_down_odom, "down_lpos": a.stress_down_lpos,
            "node_s": a.stress_node, "solve": a.stress_solve, "up": a.stress_up, "stream_lead_s": a.stream_lead,
            "realized_down_odom": realized(node.q_odom), "realized_down_lpos": realized(node.q_lpos),
            "realized_up": realized(node.q_up),
            "chain_t_apply_minus_t_meas": LS.chain_summary([r[12] for r in node.logs["tickx"] if np.isfinite(r[12])])}


def hil_summary(node, a) -> dict:
    rows = np.array(node.logs["hil"], float) if node.logs["hil"] else np.zeros((0, 8))
    rtt = rows[rows[:, 4] == 0, 5] if len(rows) else np.zeros(0)

    def st(x):
        x = x[np.isfinite(x)]
        return {"n": int(x.size), "median_ms": 1e3 * float(np.median(x)), "p99_ms": 1e3 * float(np.percentile(x, 99)),
                "max_ms": 1e3 * float(x.max())} if x.size else {"n": 0}
    ticks = max(node.k, 1)
    n_miss = len(node.hil_missed)
    return {"label": "HIL engineering (KV260 board solver over TCP; no tracking claim)", "remote": a.remote,
            "backend": node.solver.backend, "model": node.solver.model, "expected_model": a.remote_model,
            "config": node.solver.config, "deadline_ms": 1e3 * a.remote_deadline,
            "ticks": node.k, "missed_ticks": n_miss, "timeouts": node.hil_timeouts, "late_after_t_apply": node.hil_late,
            "max_consecutive_missed": node.hil_max_consec, "miss_frac": n_miss / ticks,
            "limits": {"max_consecutive": a.hil_max_consecutive, "max_miss_frac": a.hil_max_miss_frac},
            "link_fail": bool(n_miss / ticks > a.hil_max_miss_frac or node.hil_max_consec >= a.hil_max_consecutive),
            "rtt": st(rtt), "server_compute": st(rows[:, 6] if len(rows) else np.zeros(0)),
            "pl_run": st(rows[:, 7] if len(rows) else np.zeros(0))}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", required=True, choices=("b0", "b1", "nmpc", "px4cl", "excite", "excite_hi", "axis", "stale", "nmpc_hover",
                                                      "stall"))
    ap.add_argument("--weights", type=int, default=1, help="S5b: the PX4CL weight set W1-W6 (PX4CL_W)")
    ap.add_argument("--px4cl-point", default="mockup_s5a", help="H0: the PX4CL model point (params/px4cl_points)")
    ap.add_argument("--ref", default="R1", choices=REF.NAMES)
    ap.add_argument("--yaw-mode", default="tangent", choices=("tangent", "constant"))
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--solver", default="float", choices=("float", "hw", "half"))
    ap.add_argument("--charge-mode", default="board_distribution", choices=("board_distribution", "fixed_max"))
    ap.add_argument("--duration", type=float, default=60.0)
    ap.add_argument("--lead", type=float, default=0.0)
    ap.add_argument("--stall-at", type=int, default=0)
    ap.add_argument("--stall-s", type=float, default=1.0)
    ap.add_argument("--gt-topic", default="/model/x500_sniff_mocap_0/odometry_gt")
    ap.add_argument("--wall-limit", type=float, default=900.0)
    ap.add_argument("--out", required=True)
    ap.add_argument("--state-est", default="node", choices=("node", "n2b"),
                    help="N1, px4cl mode: the solver's starting state: node (80 ms difference, held; default) or n2b "
                         "(state_est.n2b_state: PX4's ax/ay, L_PX4 10 ms, model propagation with the sent setpoints)")
    ap.add_argument("--ref-start", action="store_true",
                    help="(c) C3/C4, px4cl mode: u_curr of the first solve = the reference's start velocity (default: 0)")
    ap.add_argument("--remote", default=None, help="HIL (px4cl mode): HOST:PORT of px4cl_server.py on the KV260")
    ap.add_argument("--lean-callbacks", action="store_true",
                    help="(go-callbacks-vehicle-bench 2) cheaper odometry and stream callbacks, the same outputs: "
                         "lean odometry conversion, reused setpoint messages, plain-float NED conversion")
    ap.add_argument("--system-time", action="store_true",
                    help="use_sim_time off: the node runs on system time, as on the vehicle (the vehicle-rate bench)")
    ap.add_argument("--remote-model", default=None,
                    help="HIL: refuse to run unless the server reports this model= (e.g. px4cl_x500_est_h0_W8_axis)")
    ap.add_argument("--remote-deadline", type=float, default=0.05, help="HIL: s (wall) per solve; later = miss")
    ap.add_argument("--hil-max-consecutive", type=int, default=3, help="HIL: consecutive misses that end the trial")
    ap.add_argument("--hil-max-miss-frac", type=float, default=0.01, help="HIL: missed-tick fraction = link failure")
    # 2026-12-06 (go-k2-hilk-delay-stress section 3): the vehicle node's staleness limits (px4cl mode) and the
    # delay-stress emulation (link_stress.py; every flag off by default)
    ap.add_argument("--stale-odom", type=float, default=0.030, help="s: odometry older than this at a tick = stale")
    ap.add_argument("--stale-acc", type=float, default=0.080, help="s: ax/ay older than this = stale (N2b fallback)")
    ap.add_argument("--stale-ticks", type=int, default=3, help="consecutive stale ticks -> supervisor hold and land")
    ap.add_argument("--stress-down-odom", default=None, help="stress: odometry delivery delay (link_stress.Dist spec)")
    ap.add_argument("--stress-down-lpos", default=None, help="stress: vehicle_local_position delivery delay")
    ap.add_argument("--stress-node", type=float, default=0.0, help="stress: s of node time added to the charge")
    ap.add_argument("--stress-solve", default=None, help="stress: solve-time sample file for the charge")
    ap.add_argument("--stress-up", default=None, help="stress: setpoint delivery delay to PX4 (also in the charge)")
    ap.add_argument("--stream-lead", type=float, default=0.0,
                    help="s: setpoints are sent this far ahead (b0/b1: the reference; px4cl: the plan in force)")
    # 2026-12-06 (go-dstress-hilk-retry section 3.2 step 4): switchable HIL-K fixes, both off by default
    ap.add_argument("--gt-off", action="store_true",
                    help="no ground-truth subscription (HIL-K: net contact is judged from the PC recording)")
    ap.add_argument("--clock-topic", default=None, help="remap /clock (HIL-K: /clock_thin from clock_relay.py)")
    ap.add_argument("--charge-times", default=None,
                    help="CSV (relative to app/x500) of solve-part charge samples instead of the board solve times "
                         "(HIL-K: the board's measured d_node + RTT); the charge stays sample + T_HOST_PX4")
    ap.add_argument("--switch-interval", type=float, default=0.0,
                    help="s: sys.setswitchinterval for the node process (0 = Python's default, 5 ms)")
    ap.add_argument("--gc-pause-active", action="store_true",
                    help="pause Python's cyclic garbage collector during the active phase (collect before and after)")
    ap.add_argument("--charge-fixed", type=float, default=None,
                    help="s: a constant solve-part charge on every tick (charge = this + T_HOST_PX4); HIL-K and "
                         "SIL C3N-F use 0.037 (go-fixed-charge-hilk section 2)")
    ap.add_argument("--no-tick-logs", action="store_true",
                    help="(profiling) skip the per-tick solves/ticks/tickx rows; the stream and stages logs stay")
    a = ap.parse_args(argv)
    if a.remote and a.mode != "px4cl":
        ap.error("--remote needs --mode px4cl")
    if a.remote_model and not a.remote:
        ap.error("--remote-model needs --remote")
    if a.ref_start and a.mode != "px4cl":
        ap.error("--ref-start needs --mode px4cl")
    if a.charge_fixed is not None and (a.charge_times or a.stress_solve):
        ap.error("--charge-fixed excludes --charge-times and --stress-solve")
    if a.state_est != "node" and a.mode != "px4cl":
        ap.error("--state-est needs --mode px4cl")
    Path(a.out).mkdir(parents=True, exist_ok=True)
    return run(a)


if __name__ == "__main__":
    sys.exit(main())
