"""3-D OptiTrack emulator for the X500 SITL (S2): the car's mocap emulator (app/rc_car/mocap_emulator.py)
extended to a full pose. Plain Python, tested in test_s2_offline.py. SITL; mockup sniff-drone constants.

Profile: the car's `realistic_guess` mocap profile (app/rc_car/params/command_chain.yaml); ALL VALUES ARE
PLACEHOLDERS (lab facts pending, measurement doc section 10). Applied to 3-D:
  position noise: noise_xy on x, y AND z (PLACEHOLDER_: the profile has no z value);
  attitude noise: a small rotation with standard deviation noise_yaw about each body axis (PLACEHOLDER_: the
  profile has a yaw value only);
  delay: T_mocap + Wi-Fi (base + exponential jitter + spikes) as the car, plus T_link (the companion -> Pixhawk
  serial link, actuator profile realistic_guess T_link) on the path to PX4. Frames are delivered in arrival order.
Paired seeds as the car's emulator: one SeedSequence per seed, a stream per random component, and a fixed number
of draws per frame (6 normals, 1 exponential, 2 + 2 uniforms) whether or not used.
cut(t0, t1): no frames captured in [t0, t1) (the stale-odometry test).
"""

from __future__ import annotations

from dataclasses import dataclass
import heapq
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "rc_car"))
import mocap_emulator as CAR  # noqa: E402
import yaml  # noqa: E402

T_LINK = 0.004      # s, PLACEHOLDER_ actuator_profiles.realistic_guess.T_link (KV260 -> Pixhawk serial)
STREAMS = ("noise", "jitter", "spike", "drop")


def load_profile(name: str = "realistic_guess") -> CAR.MocapProfile:
    return CAR.load_profile(name)


def chain_t_link(name: str = "realistic_guess") -> float:
    y = yaml.safe_load(CAR.DEFAULT_CHAIN.read_text())
    return float(y["actuator_profiles"][name]["T_link"])


def small_rotation(rv) -> np.ndarray:
    rv = np.asarray(rv, float)
    a = np.linalg.norm(rv)
    if a < 1e-12:
        return np.eye(3)
    k = rv / a
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


@dataclass(frozen=True)
class Frame3:
    capture: float
    arrival: float          # at the companion (mocap + Wi-Fi)
    arrival_px4: float      # at PX4 (+ T_link)
    p: np.ndarray           # arena ENU
    R: np.ndarray           # FLU -> ENU
    spike: bool


class Mocap3D:
    def __init__(self, profile: CAR.MocapProfile, seed: int, t_link: float = T_LINK):
        self.p, self.t_link = profile, t_link
        children = np.random.SeedSequence(int(seed)).spawn(len(STREAMS))
        self.rng = {n: np.random.default_rng(c) for n, c in zip(STREAMS, children)}
        self.next_frame = -math.inf
        self.burst_left = 0
        self.queue: list = []
        self.seq = 0
        self.cuts: list[tuple[float, float]] = []
        self.stats = {"truth": 0, "frames": 0, "dropped": 0, "cut": 0, "spikes": 0}

    def cut(self, t0: float, t1: float) -> None:
        self.cuts.append((t0, t1))

    def on_truth(self, capture: float, p_enu, R_enu_flu) -> None:
        self.stats["truth"] += 1
        period = 1.0 / self.p.rate_hz
        if capture < self.next_frame - 1e-9:
            return
        self.next_frame = max(self.next_frame + period, capture + 0.5 * period) if math.isfinite(self.next_frame) \
            else capture + period
        r = self.rng
        n = r["noise"].standard_normal(6)
        jit = r["jitter"].standard_exponential()
        u_spike, u_size = r["spike"].random(2)
        u_drop, u_len = r["drop"].random(2)
        if any(a <= capture < b for a, b in self.cuts):
            self.stats["cut"] += 1
            return
        if self.burst_left == 0 and u_drop < self.p.drop_prob:
            self.burst_left = 1 + min(int(u_len * self.p.drop_burst_max), self.p.drop_burst_max - 1)
        if self.burst_left > 0:
            self.burst_left -= 1
            self.stats["dropped"] += 1
            return
        p = np.asarray(p_enu, float) + self.p.noise_xy * n[0:3]
        R = np.asarray(R_enu_flu, float) @ small_rotation(self.p.noise_yaw * n[3:6])
        wifi = self.p.wifi_base + self.p.wifi_jitter_mean * float(jit)
        spike = u_spike < self.p.spike_prob
        if spike:
            wifi += self.p.spike_min + (self.p.spike_max - self.p.spike_min) * float(u_size)
            self.stats["spikes"] += 1
        arr = capture + self.p.T_mocap + wifi
        f = Frame3(capture, arr, arr + self.t_link, p, R, spike)
        heapq.heappush(self.queue, (f.arrival_px4, self.seq, f))
        self.seq += 1
        self.stats["frames"] += 1

    def due(self, now: float) -> list[Frame3]:
        out = []
        while self.queue and self.queue[0][0] <= now + 1e-12:
            out.append(heapq.heappop(self.queue)[2])
        return out

    def mean_delay(self) -> float:
        """Expected capture -> PX4 delay without spikes (for EKF2_EV_DELAY)."""
        return self.p.T_mocap + self.p.wifi_base + self.p.wifi_jitter_mean + self.t_link
