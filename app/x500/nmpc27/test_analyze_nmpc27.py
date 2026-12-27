"""Plan Task 6: unit tests of analyze_nmpc27.py on synthetic diffs and synthetic logs (written before any evaluation
run). One smoke test reads an existing engineering run (Task 5's RTF check) if it is on disk; it is skipped otherwise.

    $ACADOS_PY -m pytest -q app/x500/nmpc27/test_analyze_nmpc27.py
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_nmpc27 as AN  # noqa: E402

MM = 1e-3


def rows(rmse_mm: dict, invalid=()) -> dict:
    """{seed: row} with the given RMSE (mm); seeds in `invalid` are marked not valid; None means a missing run."""
    out = {}
    for s in AN.SEEDS:
        v = rmse_mm.get(s)
        out[s] = None if v is None else {"run": f"run{s}", "rmse_3d_m": v * MM, "valid": s not in invalid}
    return out


def cell(diffs_mm, first_invalid=(), second_invalid=(), missing=()):
    """A pair cell whose diffs (first - second) are diffs_mm, second arm at 100 mm."""
    second = rows({s: 100.0 for s in AN.SEEDS}, second_invalid)
    first = rows({s: 100.0 + d for s, d in zip(AN.SEEDS, diffs_mm) if s not in missing}, first_invalid)
    for s in AN.SEEDS[len(diffs_mm):]:
        first[s] = None
        second[s] = None
    return AN.pair_cell(first, second)


# ---------------------------------------------------------------- decide through pair_cell (unchanged rule)
def test_decide_is_the_unchanged_function():
    import analyze_s5b as A5
    assert AN.decide is A5.decide and AN.DELTA_M == 0.01


def test_better_needs_median_below_minus_delta_and_every_diff_negative():
    c = cell([-15, -12, -20, -11, -14, -16, -13, -18, -12, -15])
    assert c["verdict"] == "better" and c["n"] == 10 and c["negative_pairs"] == 10
    assert c["median_diff_m"] == pytest.approx(-0.0145)


def test_one_positive_diff_turns_better_into_no_worse():
    c = cell([-15, -12, -20, -11, -14, -16, -13, -18, -12, +2])
    assert c["median_diff_m"] < -AN.DELTA_M and c["verdict"] == "no worse"


def test_no_worse_and_worse_boundaries():
    assert cell([-5] * 10)["verdict"] == "no worse"
    assert cell([10] * 10)["verdict"] == "no worse"                # median = delta exactly: <= delta
    assert cell([10.5] * 10)["verdict"] == "worse or inconclusive"
    assert cell([15, 14, 16, 13, 15, 17, 12, 15, 14, 16])["verdict"] == "worse or inconclusive"


def test_a_failed_run_of_the_first_arm_blocks_better_and_no_worse():
    c = cell([-15] * 10, first_invalid=(3,))
    assert c["fails_first_arm"] == [3] and c["n"] == 10 and c["verdict"] == "worse or inconclusive"


def test_a_missing_run_of_the_first_arm_is_a_failure_and_drops_its_pair():
    c = cell([-15] * 10, missing=(4,))
    assert c["n"] == 9 and 4 in c["fails_first_arm"] and c["verdict"] == "worse or inconclusive"


def test_a_failure_of_the_second_arm_only_is_listed_and_keeps_its_pair():
    c = cell([-15] * 10, second_invalid=(7,))
    assert c["second_failed_seeds"] == [7] and c["n"] == 10 and c["verdict"] == "better"


def test_fewer_than_5_pairs_is_incomplete():
    c = cell([-15] * 4)
    assert c["n"] == 4 and c["verdict"] == "incomplete"


# ---------------------------------------------------------------- hypothesis verdicts
def cells_for(name, verdict_diffs: dict):
    return {ref: cell(d) for ref, d in verdict_diffs.items()}


def test_h3_needs_better_on_r1_and_r2():
    assert AN.hypothesis("H3", cells_for("H3", {"R1": [-15] * 10, "R2": [-14] * 10}))["overall"] == "confirmed"
    assert AN.hypothesis("H3", cells_for("H3", {"R1": [-15] * 10, "R2": [-5] * 10}))["overall"] == "refuted"


def test_h4_no_worse_on_all_three_and_better_counts_as_no_worse():
    ok = AN.hypothesis("H4", cells_for("H4", {"R1": [-3] * 10, "R2": [4] * 10, "R3": [-15] * 10}))
    assert ok["overall"] == "confirmed" and ok["verdicts"]["R3"] == "better"
    bad = AN.hypothesis("H4", cells_for("H4", {"R1": [-3] * 10, "R2": [12] * 10, "R3": [0] * 10}))
    assert bad["overall"] == "refuted"


def test_h2_claims_are_fixed_per_outcome():
    b = AN.hypothesis("H2", cells_for("H2", {"R3": [-30] * 10}))
    n = AN.hypothesis("H2", cells_for("H2", {"R3": [-2] * 10}))
    w = AN.hypothesis("H2", cells_for("H2", {"R3": [25] * 10}))
    assert (b["overall"], n["overall"], w["overall"]) == ("confirmed", "confirmed", "refuted")
    assert b["claim"].startswith("constraints beat") and "immaterial" in n["claim"] and w["claim"] == "H2 refuted"


def test_an_incomplete_reference_makes_the_hypothesis_incomplete():
    h = AN.hypothesis("H4", cells_for("H4", {"R1": [-3] * 10, "R2": [-3] * 3, "R3": [-3] * 10}))
    assert h["overall"] == "incomplete"


def test_hypothesis_arms_match_the_plan():
    assert AN.HYPS["H2"]["first"] == "sqpB" and AN.HYPS["H2"]["second"] == "sqpA" and AN.HYPS["H2"]["refs"] == ("R3",)
    assert AN.HYPS["H3"]["second"] == "sqpBnoN2b" and AN.HYPS["H3"]["refs"] == ("R1", "R2")
    assert (AN.HYPS["H4"]["first"], AN.HYPS["H4"]["second"]) == ("sqpBrc", "sqpBconv")   # both at r_c (2026-12-26)
    assert AN.HYPS["H4"]["refs"] == ("R1", "R2", "R3")


# ---------------------------------------------------------------- H1's wall-time result-ready (from the tick start)
def synthetic_logs(n=100, wait_ms=20.0, queue_ms=0.5, compute_ms=10.0, diag_ms=0.1, slow=()):
    """Ticks every 50 ms. The state is received wait_ms (wall) before the tick starts (m_tick0); the job starts
    queue_ms after m_tick0 (m_job0); the plan is stored compute_ms later (m_ready; 45 ms on the ticks in `slow`).
    Odom has extra rows between ticks and is unsorted. Returns ticks, stages, odom, sqp."""
    ticks, stages, sqp = np.zeros((n, 44)), np.zeros((n, 14)), np.zeros((n, 19))
    odom_rows = []
    for k in range(n):
        t_meas, m0 = 1.0 + 0.05 * k, 100.0 + 0.05 * k
        c = 45.0 if k in slow else compute_ms
        ticks[k, AN.TK_K], ticks[k, AN.TK_TMEAS], ticks[k, AN.TK_READY] = k, t_meas, 1
        stages[k, AN.ST_K], stages[k, AN.ST_TICK0] = k, m0
        stages[k, AN.ST_JOB0] = m0 + queue_ms * 1e-3
        stages[k, AN.ST_READY] = m0 + (queue_ms + c) * 1e-3
        odom_rows.append([0, m0 - wait_ms * 1e-3, 0, t_meas, 1] + [0] * 12)
        odom_rows.append([0, m0 + 0.02, 0, t_meas + 0.02, 1] + [0] * 12)        # a later message, not used
        sqp[k, AN.SQ["k"]], sqp[k, AN.SQ["t_diag_us"]] = k, diag_ms * 1e3
    return ticks, stages, np.array(odom_rows[::-1]), sqp


def rr_of(**kw):
    return AN.result_ready_ms(*synthetic_logs(**kw))


def test_result_ready_runs_from_tick_start_to_plan_ready_plus_diagnostics():
    r = rr_of()
    assert np.allclose(r["result_ready"], 0.5 + 10.0 + 0.1)                   # m_ready - m_tick0 + t_diag
    assert np.allclose(r["compute"], 10.1)                                    # m_ready - m_job0 + t_diag
    assert np.allclose(r["state_wait"], 20.0) and r["unmatched"] == 0        # context only


def test_the_arrival_wait_does_not_enter_result_ready():
    a, b = rr_of(wait_ms=2.0), rr_of(wait_ms=35.0)
    assert np.allclose(a["result_ready"], b["result_ready"])
    t = AN.timing_summary(b["result_ready"])
    assert t["late_42"] == 0 and t["pass"] is True                           # 35 ms wait + 10.6 ms ready: not late


def test_late_counts_against_42_ms_with_46_for_context():
    t = AN.timing_summary(rr_of(slow=(10, 20))["result_ready"])              # 0.5 + 45 + 0.1 = 45.6 ms on two ticks
    assert t["late_42"] == 2 and t["late_46_context"] == 0 and t["max"] == pytest.approx(45.6)
    assert t["pass"] is False and t["margin_max_to_46_ms_context"] == pytest.approx(0.4)


def test_over_the_charge_counts_in_both():
    t = AN.timing_summary(rr_of(compute_ms=47.0)["result_ready"])
    assert t["late_42"] == 100 and t["late_46_context"] == 100


def test_p99_gate_passes_when_every_tick_is_within_42_ms():
    t = AN.timing_summary(rr_of(compute_ms=30.0)["result_ready"])
    assert t["pass"] is True and t["late_42"] == 0 and t["p99"] == pytest.approx(30.6)
    assert t["margin_p99_to_42_ms"] == pytest.approx(11.4)


def test_an_unlogged_state_affects_only_the_context_wait():
    ticks, stages, odom, sqp = synthetic_logs()
    ticks[5, AN.TK_TMEAS] += 0.001                            # no odom row with this sample time
    r = AN.result_ready_ms(ticks, stages, odom, sqp)
    assert r["unmatched"] == 1 and np.isnan(r["state_wait"][5]) and np.isfinite(r["result_ready"][5])


def test_a_tick_without_a_stages_or_sqp_row_has_no_result_ready():
    ticks, stages, odom, sqp = synthetic_logs()
    r = AN.result_ready_ms(ticks, stages[1:], odom, sqp)
    assert np.isnan(r["result_ready"][0]) and np.isfinite(r["result_ready"][1])
    r = AN.result_ready_ms(ticks, stages, odom, sqp[:-1])
    assert np.isnan(r["result_ready"][-1]) and AN.timing_summary(r["result_ready"])["n"] == 99


# ---------------------------------------------------------------- one real engineering run (skipped if absent)
def test_per_run_on_an_rtf_check_run():
    run = AN.A5.A3.latest("nmpc27_rtf0p5_sqpB_R1_seed6_*")
    if run is None:
        pytest.skip("no RTF-check run on disk")
    AN.HW.PC.use_point(AN.HW.AH0.POINT)
    AN.A5.validated_params = AN.HW.AH0.h0_params
    AN.HW.M.use_point(AN.HW.AH0.POINT)
    r = AN.per_run(run)
    q = r["sqp"]
    assert r["valid"] and r["rmse_3d_m"] > 0 and r["world"].startswith("world arena_7x8 ")
    assert q["requests"] == 800 and q["accepted"] == 800 and q["state_unmatched_context"] == 0
    assert q["result_ready_ms"]["n"] == 800 and q["node_late_total"] == 0 and q["result_ready_ms"]["late_42"] == 0
    assert q["result_ready_ms"]["max"] < 10.0                       # PC: the tick-to-ready time is a few ms
    assert q["state_wait_ms_context"]["median"] > q["result_ready_ms"]["median"]   # at RTF 0.5 the wait dominates
