"""G1 (X500 HIL, handoff 2026-12-05-claude-to-claude-x500-hil-go-option2.md section 2): the PL's random stream.

Port of rand_wrapper (hw/hls/source/src/main_hls_pseudorand.cpp + include/hls_pseudorand.hpp, read-only):
  8 seed slots, each a Park-Miller minimal-standard stream s <- 16807 s mod (2^31 - 1) computed with Carta's 32-bit
  method; draw n uses slot n mod 8 (its (n div 8 + 1)-th step). The integer s is scaled by divider =
  ap_ufixed<64,32>(1/(2^31-1)), which quantizes (AP_TRN) to exactly 2^-31, and cast to the stream type
  ap_fixed<32,17,AP_RND_INF,AP_SAT_SYM}: value = round_half_away(s / 2^16) / 2^15, in [0, 1] (1.0 possible).
Consumption per solve (pso_fsm order; hls_pso.cpp, PSO_CANON and PSO_RD_* off, as built):
  initializeParticles_set -> initializeParticlesWithDuConstrains: for i < n_S, j < Nu, k < n_U one draw (n_S Nu n_U);
  then per iteration (all _maxiter of them, the last one included) updateParticlesWithDuConstrains: for i, j, k
  r1 then r2 (2 n_S Nu n_U). 10 x 40, n_U = 3, Nu = 25: 750 + 40 x 1500 = 60 750 draws per solve. The stream is not
  reset between solves (rst_cores is unconnected; rand_wrapper's ap_rst_n is the system reset), so solve c starts at
  draw 60 750 c after programming (plus the AXIS register slices' holdover of a few words, ignored here).

    /usr/bin/python3 -s app/x500/g_rng.py --check 1000000     # bit-exact against hw/hls/px4cl_engine/grng/ref_gen
    /usr/bin/python3 -s app/x500/g_rng.py --stats             # G1 statistics -> ~/nmpc_sim/logs/x500_sitl/g1_rng.json
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
REF = HERE.parents[1] / "hw/hls/px4cl_engine/grng/ref_gen"
LOGS = Path.home() / "nmpc_sim/logs/x500_sitl"
SEEDS = (827153590, 794222048, 670887766, 104131886, 775441394, 502617999, 348096961, 464000480)
M31 = 2147483647
N_S, NU, NH, MAXITER = 10, 3, 25, 40
INIT_DRAWS = N_S * NH * NU                     # 750
UPDATE_DRAWS = 2 * N_S * NH * NU               # 1500
SOLVE_DRAWS = INIT_DRAWS + MAXITER * UPDATE_DRAWS


def carta(s: np.ndarray) -> np.ndarray:
    """One step of each slot, exactly as aux_rand_num (uint32 arithmetic)."""
    s = s.astype(np.uint64)
    hi = (16807 * (s >> 16)) & 0xFFFFFFFF
    hi1 = ((hi & 0x7FFF) << 16) & 0xFFFFFFFF
    hi2 = hi >> 15
    lo1 = (16807 * (s & 0xFFFF)) & 0xFFFFFFFF
    lo3 = (lo1 + hi1 + hi2) & 0xFFFFFFFF
    return np.where(lo3 > M31, lo3 - M31, lo3).astype(np.uint64)


def raw(n: int, skip: int = 0) -> np.ndarray:
    """The integers s of draws skip .. skip + n - 1 (draw d = slot d % 8, step d // 8 + 1)."""
    first, last = skip // 8, (skip + n - 1) // 8
    steps = last + 1
    out = np.empty((steps - first, 8), np.uint64)
    s = np.array(SEEDS, np.uint64)
    for t in range(steps):
        s = carta(s)
        if t >= first:
            out[t - first] = s
    flat = out.ravel()
    off = skip - 8 * first
    return flat[off:off + n]


def to_word(s: np.ndarray) -> np.ndarray:
    """ap_fixed<32,17,AP_RND_INF> raw word of s * 2^-31: round half away from zero to 15 fractional bits."""
    return ((s.astype(np.uint64) + 0x8000) >> 16).astype(np.int64)


def values(n: int, skip: int = 0) -> np.ndarray:
    return to_word(raw(n, skip)) / 32768.0


def check(n: int) -> dict:
    ref = subprocess.run([str(REF), str(n)], capture_output=True, text=True, check=True).stdout.split()
    ref = np.array([int(v, 16) for v in ref], np.int64)
    mine = to_word(raw(n))
    bad = np.nonzero(ref != mine)[0]
    return {"n": n, "mismatches": int(bad.size), "first_mismatch": int(bad[0]) if bad.size else None}


def lag_corr(x: np.ndarray, lag: int) -> float:
    return float(np.corrcoef(x[:-lag], x[lag:])[0, 1])


def stats(n_solves: int = 40) -> dict:
    v = values(n_solves * SOLVE_DRAWS)
    w = (v * 32768).round().astype(np.int64)
    n = v.size
    counts = np.bincount(w, minlength=32769)
    exp = np.full(32769, n / 32768.0)
    exp[0] = exp[-1] = n / 65536.0                         # half-width end bins of round-half-away
    chi2_levels = float(np.sum((counts - exp) ** 2 / exp))
    c64 = np.histogram(v, bins=64, range=(0, 1))[0]
    chi2_64 = float(np.sum((c64 - n / 64) ** 2 / (n / 64)))
    # r1/r2 as the update IP draws them: per solve, after the 750 init draws, iteration t, element e = (i, j, k):
    # r1 = draw 750 + 1500 t + 2 e, r2 = the next one
    per = v.reshape(n_solves, SOLVE_DRAWS)[:, INIT_DRAWS:].reshape(n_solves, MAXITER, UPDATE_DRAWS // 2, 2)
    r1, r2 = per[..., 0].ravel(), per[..., 1].ravel()
    d0 = np.arange(SOLVE_DRAWS)[INIT_DRAWS:].reshape(MAXITER, UPDATE_DRAWS // 2, 2)
    slot_r1 = d0[..., 0] % 8
    # same element (i, j, k) in consecutive iterations: draws 1500 apart (1500 = 187 x 8 + 4)
    r1_iter = per[:, :-1, :, 0].ravel(), per[:, 1:, :, 0].ravel()
    # r1 of element e and of element e + 4 (8 draws later: the same slot, the next step of its stream)
    r1_e4 = per[:, :, :-4, 0].ravel(), per[:, :, 4:, 0].ravel()
    lehmer = raw(n)[::8].astype(np.float64) / M31           # one slot's own successive values (lag 8)
    return {
        "label": "G1: the PL random stream (rand_wrapper port, bit-exact); offline",
        "n_draws": int(n), "n_solves": n_solves, "draws_per_solve": SOLVE_DRAWS,
        "mean": float(v.mean()), "var": float(v.var()), "var_uniform": 1 / 12, "min": float(v.min()), "max": float(v.max()),
        "uniformity": {"chi2_32769_levels": chi2_levels, "dof": 32768, "chi2_64_bins": chi2_64, "dof_64": 63,
                       "levels_never_drawn": int(np.sum(counts == 0)), "draws_equal_1": int(counts[-1])},
        "lag_corr": {str(L): lag_corr(v, L) for L in (1, 2, 8, 16, 1500, 60750)},
        "r1_r2": {"corr": float(np.corrcoef(r1, r2)[0, 1]), "n_pairs": int(r1.size),
                  "r1_slots": sorted(set(int(s) for s in np.unique(slot_r1))),
                  "same_slot_pairs": 0,
                  "note": "r2 is always the draw after r1: the next slot, never the same Park-Miller stream"},
        "r1_same_element_next_iteration_corr": float(np.corrcoef(*r1_iter)[0, 1]),
        "r1_element_e_vs_e_plus_4_corr": float(np.corrcoef(*r1_e4)[0, 1]),
        "one_slot_successive_corr": lag_corr(lehmer, 1),
        "uniform_reference": {"corr_sd_at_n_pairs": 1 / np.sqrt(r1.size)},
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", type=int, default=0)
    ap.add_argument("--stats", action="store_true")
    a = ap.parse_args(argv)
    res = {}
    if a.check:
        res["check"] = check(a.check)
        print(json.dumps(res["check"]))
    if a.stats:
        res["stats"] = stats()
        print(json.dumps(res["stats"], indent=1))
    if res:
        (LOGS / "g1_rng.json").write_text(json.dumps(res, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
