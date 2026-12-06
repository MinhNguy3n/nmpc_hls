"""bench_flags.py, consistency rule v2 (go-rule-v2-real-link section 2.3): the tests must be able to fail.
Pure-logic tests, plus checks with the W8 half C model and its box-shifted copies on recorded inputs (skipped cleanly
when a binary or the logs are missing)."""

from __future__ import annotations

from pathlib import Path
import sys

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_s5b as A5  # noqa: E402
import arith_check as AC  # noqa: E402
import bench_flags as BF  # noqa: E402
import build_px4cl as BP  # noqa: E402
import px4cl_model as M  # noqa: E402

BOX = BP.O2_SETS[8][4]
L = BF.LSB


def test_k_is_fixed():
    assert isinstance(BF.K_LSB, int) and BF.K_LSB >= 1


def test_snap_recovers_the_q17_15_value_from_decimal_text():
    rng = np.random.default_rng(1)
    for n in [0, 1, 2, 3, 113, 115, 267, 270, *rng.integers(0, 2 ** 31 - 1, 2000)]:
        J = int(n) * L
        for txt in (f"{J:.6f}", repr(J)):        # %.6f: px4cl_server.py's "Jrecomputed" and main_hls_validate's "J"
            assert BF.snap(float(txt)) == J
    assert BF.snap(0.003448) == 113 * L and BF.snap(0.00351) == 115 * L      # HIL R1 k 237: exactly 2 LSB
    assert BF.snap(0.008148) == 267 * L and BF.snap(0.00824) == 270 * L      # HIL R1 k 786: exactly 3 LSB
    assert BF.snap(float(f"{33542.741943359375:.9g}")) != 33542.741943359375  # a 9-significant-digit text is not enough


def test_logic_floor_and_away_from_the_box():
    k = BF.K_LSB
    far = np.full(25, 0.5)
    assert BF.classify(0.001 + k * L, 0.001, far, None) == "ok"                  # the floor: k LSB at J = 0.001
    assert BF.classify(0.001 + (k + 2) * L, 0.001, far, None) == "flag"          # k + 2 LSB at a small J, off the box
    assert BF.classify(1.0, 1.0099, far, None) == "ok"                            # the 1 % branch at larger J
    assert BF.classify(1.0, 1.02, far, None) == "flag"


def test_logic_edge_band_and_shifts():
    edge = np.r_[np.full(10, 0.9), 1.0004, np.full(14, 0.9)]
    assert BF.classify(0.3, 9507.0, edge, {"1.001": 0.3001, "0.999": 9510.0}) == "edge_flip"   # either direction
    assert BF.classify(0.3, 9507.0, edge, {"1.001": 9507.0, "0.999": 0.3001}) == "edge_flip"
    assert BF.classify(0.3, 9507.0, edge, {"1.001": 9507.0, "0.999": 9510.0}) == "flag"        # no shift restores
    out = np.r_[np.full(10, 0.9), 1.005, np.full(14, 0.9)]
    assert BF.classify(0.3, 9507.0, out, {"1.001": 0.3001, "0.999": 0.3001}) == "flag"         # outside the band
    s = BF.summary([{"cls": "ok", "d_lsb": 1.0}, {"cls": "edge_flip", "d_lsb": 9e8, "stages_in_band": [5]}])
    assert (s["within"], s["edge_flips"], s["edge_flip_stages"], s["flags"], s["pass"]) == (1, 1, [5], 0, True)
    assert not BF.summary([{"cls": "flag", "d_lsb": 9.0}])["pass"]


@pytest.fixture(scope="module")
def w8():
    bins = BF.binaries(8)
    missing = [str(b) for b in bins.values() if not b.exists()]
    if missing:
        pytest.skip(f"W8 half binaries not built: {missing}")
    run = A5.A3.latest("hilw8_c3n_R1_seed6_*")
    if run is None:
        pytest.skip("no HIL W8 R1 seed-6 run")
    saved = (M.U_SCALE, M.SOLVER, M.POINT)              # restored after: other tests use the default point
    M.use_point("x500_est_h0")
    S = A5.unpack_solves(np.load(run / "solves.npz")["a"], 3)
    j = int(np.where(S["k"][:, 0] == 796)[0][0])
    yield bins, S["x_pred"][j], S["xref"][j], S["useq"][j], float(S["J"][j, 0]), S
    M.U_SCALE, M.SOLVER, M.POINT = saved


def test_r1_k796_is_an_edge_flip_and_a_moved_J_is_a_flag(w8):
    bins, x, xref, u, J, _ = w8
    c = BF.check_plan(bins, x, xref, u, J, BOX)
    assert c["cls"] == "edge_flip" and 5 in c["stages_in_band"]
    assert BF.check_plan(bins, x, xref, u, 1.1 * J, BOX)["cls"] == "flag"        # the broken edge case (J_pl +10 %)


def test_a_real_mismatch_off_the_box_is_flagged_and_the_floor_holds(w8):
    bins, _, _, _, _, S = w8
    j = int(np.where(S["k"][:, 0] == 600)[0][0])                                   # a steady tick, J < 0.01
    x, xref, u = S["x_pred"][j], S["xref"][j], S["useq"][j]
    assert BF.axy_ratios(x, u, BOX).max() < 0.99
    Jh = AC.run_tool(bins[None], ["cost"], [*x, *xref, *np.ravel(u)])["J"][0]
    assert Jh < 0.01
    for sc in BF.BOX_SHIFTS:                             # the shifted copies change nothing off the box
        assert AC.run_tool(bins[sc], ["cost"], [*x, *xref, *np.ravel(u)])["J"][0] == Jh
    k = BF.K_LSB
    assert BF.check_plan(bins, x, xref, u, Jh + k * L, BOX)["cls"] == "ok"
    assert BF.check_plan(bins, x, xref, u, Jh + (k + 2) * L, BOX)["cls"] == "flag"


def test_the_box_shift_is_not_free_outside_the_band(w8):
    bins, x, xref, u, J, _ = w8
    u = np.asarray(u, float)
    lo, hi = 1.0, 1.2                                    # scale the plan until its peak |a| is 1.005 x box
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if BF.axy_ratios(x, u * mid, BOX).max() < 1.005:
            lo = mid
        else:
            hi = mid
    us = u * hi
    r = BF.axy_ratios(x, us, BOX)
    assert 1.004 < r.max() < 1.006 and not np.any((r >= 0.999) & (r <= 1.001))
    Jh = AC.run_tool(bins[None], ["cost"], [*x, *xref, *us.ravel()])["J"][0]
    assert Jh > 1000                                     # the penalty is on
    c = BF.check_plan(bins, x, xref, us, J, BOX)        # a J_pl without the penalty
    assert c["cls"] == "flag" and c["J_shift"] is None
