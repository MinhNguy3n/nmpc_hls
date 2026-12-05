"""Charged solve time per tick (amendment C.1). Plain Python. SITL; mockup sniff-drone constants.

Each tick's charge = a draw from the board's measured solve_call_seconds distribution (engine_10x40 run
20261121T025444Z_rk4_100x5, n = 500: median 26.35, p95 26.51, p99 26.93, max 27.31 ms; copied with its source
sha256 into params/board_solve_times_20261121T025444Z.csv) + T_HOST_PX4, the host -> PX4 path.
T_HOST_PX4 = T_link of the car's chain (KV260 -> Pixhawk serial, uXRCE-DDS): 4 ms, PLACEHOLDER_.
Draws are seeded with the trial seed. The conservative variant charges a fixed max (27.31 ms) + T_HOST_PX4.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
TIMES_CSV = HERE / "params/board_solve_times_20261121T025444Z.csv"
T_HOST_PX4 = 0.004      # s, PLACEHOLDER_ (app/rc_car/params/command_chain.yaml actuator_profiles.realistic_guess.T_link)


def load_times(path: Path = TIMES_CSV) -> np.ndarray:
    rows = [ln for ln in Path(path).read_text().splitlines() if ln and not ln.startswith("#")]
    return np.array([float(v) for v in rows[1:]])            # header: solve_call_seconds


class ChargedDelay:
    def __init__(self, seed: int, mode: str = "board_distribution", times: np.ndarray | None = None):
        self.times = load_times() if times is None else np.asarray(times, float)
        self.mode = mode
        self.rng = np.random.default_rng(np.random.SeedSequence([int(seed), 26350]))

    def draw(self) -> tuple[float, float]:
        """(solve charge, total charge = solve + host->PX4 link), seconds."""
        if self.mode == "board_distribution":
            s = float(self.times[self.rng.integers(len(self.times))])
        elif self.mode == "fixed_max":
            s = float(self.times.max())
        else:
            raise ValueError(self.mode)
        return s, s + T_HOST_PX4
