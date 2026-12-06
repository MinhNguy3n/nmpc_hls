"""Delay-stress emulation for the SITL node (2026-12-06, .copilot/chats/2026-12-06-claude-to-claude-x500-go-k2-hilk-
delay-stress.md section 3). Pure Python (no ROS), used by sitl/arena_node.py behind --stress-* flags (default off).

The real link's chain is modelled where it happens, not added to the charge:
  downlink  each odometry / vehicle_local_position message becomes available to the node d_down after its arrival
            (drawn per message); its timestamp_sample is untouched, so N2b's t_meas stays the true sample time and the
            propagation to t_apply covers the delay. A message never overtakes an earlier one: its release time is
            max(arrival + d, the previous release) (order preserved, no reordering of the buffers).
  node      d_node, added to the charge.
  solve     the charge's solve term, drawn from a sample file (HIL W8's measured RTTs).
  uplink    each setpoint reaches PX4 d_up after it is sent (a FIFO delivery queue, the same order rule); the charge
            includes a d_up draw, so t_apply is when the plan reaches PX4.
Distribution specs (Dist.parse):
  none                     0
  fixed:S                  S seconds
  samples:FILE             an empirical sample file (one value per line, '#' comments, one header line), drawn
                           uniformly with replacement
  lognormal:MED,P99        a lognormal with that median and 99th percentile (seconds)
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent


def load_samples(path) -> np.ndarray:
    p = Path(path)
    if not p.is_absolute():
        p = HERE / p
    rows = [ln for ln in p.read_text().splitlines() if ln.strip() and not ln.startswith("#")]
    return np.array([float(v) for v in rows[1:]])          # rows[0]: the header


@dataclass
class Dist:
    kind: str = "none"
    value: float = 0.0
    samples: np.ndarray | None = None
    mu: float = 0.0
    sigma: float = 0.0
    spec: str = "none"

    @staticmethod
    def parse(spec: str | None) -> "Dist":
        if not spec or spec == "none":
            return Dist()
        kind, _, arg = spec.partition(":")
        if kind == "fixed":
            return Dist("fixed", float(arg), spec=spec)
        if kind == "samples":
            return Dist("samples", samples=load_samples(arg), spec=spec)
        if kind == "lognormal":
            med, p99 = (float(v) for v in arg.split(","))
            sigma = math.log(p99 / med) / 2.3263478740408408          # z(0.99)
            return Dist("lognormal", mu=math.log(med), sigma=sigma, spec=spec)
        raise ValueError(f"unknown delay spec {spec!r}")

    @property
    def active(self) -> bool:
        return self.kind != "none"

    def draw(self, rng) -> float:
        if self.kind == "none":
            return 0.0
        if self.kind == "fixed":
            return self.value
        if self.kind == "samples":
            return float(self.samples[rng.integers(len(self.samples))])
        return float(math.exp(self.mu + self.sigma * rng.standard_normal()))

    def median(self) -> float:
        if self.kind == "none":
            return 0.0
        if self.kind == "fixed":
            return self.value
        if self.kind == "samples":
            return float(np.median(self.samples))
        return math.exp(self.mu)


@dataclass
class DelayQueue:
    """FIFO delivery with per-item delays; release times never decrease (no overtaking)."""
    dist: Dist
    rng: np.random.Generator
    items: deque = field(default_factory=deque)
    last_release: float = -math.inf
    realized: list = field(default_factory=list)        # (arrival, release, drawn delay)

    def push(self, t_arrival: float, item) -> float:
        d = self.dist.draw(self.rng)
        rel = max(t_arrival + d, self.last_release)
        self.last_release = rel
        self.items.append((rel, item))
        self.realized.append((t_arrival, rel, d))
        return rel

    def pop_ready(self, now: float) -> list:
        """[(release time, item)] of every item due by `now`, in arrival order."""
        out = []
        while self.items and self.items[0][0] <= now + 1e-12:
            out.append(self.items.popleft())
        return out


def chain_summary(values) -> dict:
    v = np.asarray([x for x in values if np.isfinite(x)], float)
    if not v.size:
        return {"n": 0}
    return {"n": int(v.size), "median_ms": 1e3 * float(np.median(v)), "p99_ms": 1e3 * float(np.percentile(v, 99)),
            "max_ms": 1e3 * float(v.max())}


@dataclass
class StaleGuard:
    """The vehicle node's staleness limits (go-k2-hilk-delay-stress section 3; real-link plan section 4): at a tick,
    odometry older than odom_s = stale (no solve: the previous plan is held); ax/ay older than acc_s = stale (N2b falls
    back to the node estimate); `ticks` consecutive stale ticks (either kind) trip the supervisor (hold, then land)."""
    odom_s: float = 0.030
    acc_s: float = 0.080
    ticks: int = 3
    run: int = 0
    counts: dict = field(default_factory=lambda: {"odom": 0, "acc": 0, "consecutive_max": 0})

    def update(self, odom_age: float, acc_age: float, use_acc: bool) -> tuple[bool, bool, bool]:
        """(stale odometry, stale ax/ay, trip) for one tick."""
        so = odom_age > self.odom_s
        sa = use_acc and acc_age > self.acc_s
        if so or sa:
            self.run += 1
            self.counts["odom"] += int(so)
            self.counts["acc"] += int(sa)
            self.counts["consecutive_max"] = max(self.counts["consecutive_max"], self.run)
        else:
            self.run = 0
        return so, sa, self.run >= self.ticks


def due_plan(expected: dict, ready: dict, node_now: float, lead: float):
    """The plan the 50 Hz stream sends at node time node_now (sitl/arena_node.py nmpc_setpoint): a setpoint sent now is
    meant for PX4 at now + lead, so the plan in force is the latest k with t_apply(k) <= node_now + lead. It counts as
    on time if its solve was done (ready[k], sim time) by max(t_apply(k) - lead, node_now), i.e. by the time the stream
    first needs it. Returns (k or None, on_time, the PX4 time the setpoint is meant for).
    Uplink accounting (go-dstress-hilk-retry section 2.3): the charge holds one d_up draw (t_apply = t_tick + node +
    solve + d_up); the lead (the median d_up) makes the stream start sending plan k at t_apply - lead, so it reaches PX4
    near t_apply: d_up is counted once. Without the lead it would be sent from t_apply and arrive d_up later (twice)."""
    t_px4 = node_now + lead
    due = [k for k, ta in expected.items() if ta <= t_px4]
    if not due:
        return None, True, t_px4
    kd = max(due)
    return kd, kd in ready and ready[kd] <= max(expected[kd] - lead, node_now) + 1e-9, t_px4
