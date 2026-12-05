"""bench_flags.py (go-hil-w8-c3n section 3): the edge-flip rule must still flag a real cost mismatch.
Pure-logic tests, plus checks with the W8 half C model on a recorded C3 input (skipped if the binary or logs are
missing)."""

from __future__ import annotations

import json
from pathlib import Path
import sys

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import arith_check as AC  # noqa: E402
import arith_check_px4cl as AP  # noqa: E402
import bench_flags as BF  # noqa: E402
import build_px4cl as BP  # noqa: E402
import px4cl_model as M  # noqa: E402

BOX = BP.O2_SETS[8][4]


def test_classify_logic():
    assert BF.classify(1.0, 1.005, None, None) == "ok"
    assert BF.classify(0.30, 9507.0, 0.301, 1.0002) == "edge_flip"          # on the edge, inward restores J_pl
    assert BF.classify(0.30, 9507.0, 0.301, 0.95) == "flag"                 # inward agrees but far from the box
    assert BF.classify(0.30, 9507.0, 9507.0, 1.0002) == "flag"              # on the edge, inward does not restore
    assert BF.classify(0.30, 0.45, 0.45, 0.80) == "flag"                    # a real mismatch away from the box
    assert BF.classify(0.30, 9507.0, 0.301, 1.0011) == "flag"               # just outside the 0.1 % band
    s = BF.summary([{"cls": c, "rel": r} for c, r in (("ok", 0.001), ("edge_flip", 1.0), ("ok", 0.004))])
    assert (s["within"], s["edge_flips"], s["other_flags"], s["pass"]) == (2, 1, 0, True)
    assert not BF.summary([{"cls": "flag", "rel": 0.5}])["pass"]


@pytest.fixture(scope="module")
def w8_record():
    half = BP.binary(8, half=True, point="x500_est_h0", clamp="axis")
    if not half.exists():
        pytest.skip("W8 half binary not built")
    saved = (M.U_SCALE, M.SOLVER, M.POINT)              # restored after: other tests use the default point
    M.use_point("x500_est_h0")
    try:
        s = AP.sample_inputs(100, pattern="c_eval_C3_*")[0]
    except ValueError:
        M.U_SCALE, M.SOLVER, M.POINT = saved
        pytest.skip("no C3 records")
    yield half, s
    M.U_SCALE, M.SOLVER, M.POINT = saved


def test_a_real_mismatch_away_from_the_box_is_flagged(w8_record):
    half, s = w8_record
    xref = np.asarray(s["xref"]).reshape(25, 12)
    u = np.tile(np.asarray(s["x"][3:6]) / M.U_SCALE, (25, 1))          # hold the current velocity: inside the box
    assert BF.axy_over_box(s["x"], u, BOX) < 0.99
    J = AC.run_tool(half, ["cost"], [*s["x"], *xref.ravel(), *u.ravel()])["J"][0]
    assert BF.check_plan(half, s["x"], xref, u, J, BOX)["cls"] == "ok"
    bad = BF.check_plan(half, s["x"], xref, u, 1.5 * J, BOX)                             # the PL "reports" +50 %
    assert bad["cls"] == "flag" and bad["J_half_inward"] is not None


def test_the_recorded_w8_edge_flip_is_classified_as_one(w8_record):
    half, _ = w8_record
    f = AP.LOGS / "w8_flag_diag.json"
    if not f.exists():
        pytest.skip("no w8_flag_diag.json")
    plans = [p for p in json.loads(f.read_text())["plans"] if p["flagged"]]
    samples = {(s["run"], s["k"]): s for s in AP.sample_inputs(100, pattern="c_eval_C3_*")}
    p = plans[0]
    s = samples[(p["run"], p["k"])]
    xref = np.asarray(s["xref"]).reshape(25, 12)
    c = BF.check_plan(half, s["x"], xref, p["u"], p["J_hw"], BOX)
    assert c["cls"] == "edge_flip"
    c = BF.check_plan(half, s["x"], xref, p["u"], 3.0 * p["J_hw"], BOX)                 # same plan, wrong J: a flag
    assert c["cls"] == "flag"
