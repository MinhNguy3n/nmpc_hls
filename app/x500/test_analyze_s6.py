"""Unit tests for analyze_s6.py (STOP S6 review, item 1): the pairing, the two stop rules and the verdict logic on
synthetic inputs with known answers. The code under test is the version that produced the S6 numbers, unchanged:
only the log loaders (analyze_s3.latest, analyze_s6.analyze_run, analyze_s2.load / analyze_b0, and for time_errors
the ground-truth and path-error helpers) are replaced by synthetic stand-ins. No log, no Gazebo, no solver.
"""

from __future__ import annotations

import re
from pathlib import Path
import sys

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_s6 as AS6  # noqa: E402

SEEDS = AS6.SEEDS
REFS = ("R1", "R2")
D = 0.01  # delta, 1 cm (both references)


def per_seed(base: float, step: float = 0.0) -> list[float]:
    return [base + step * i for i in range(len(SEEDS))]


def install(monkeypatch, fresh: dict, old_b0: dict | None = None, old_w3: dict | None = None,
            invalid: set = frozenset(), missing: set = frozenset(), missing_old_b0: set = frozenset()):
    """fresh[arm][ref] = 5 RMSEs (m) by seed order; old_b0 / old_w3[ref] likewise (default: equal to the fresh run).
    invalid / missing: {(arm, ref, seed)}; missing_old_b0: {(ref, seed)} without an S5a re-run.
    Run 'paths' are tuples; the fakes look them up."""
    old_b0 = old_b0 or fresh["b0"]
    old_w3 = old_w3 or fresh["w3"]

    def latest(pattern: str):
        m = re.fullmatch(r"s6_blk_(b0|b1|w3)_(R\d)_seed(\d+)_\*", pattern)
        if m:
            key = (m[1], m[2], int(m[3]))
            return None if key in missing else ("fresh", *key)
        m = re.fullmatch(r"s5_b0rerun_(R\d)_seed(\d+)_2\*", pattern)
        if m:
            return None if (m[1], int(m[2])) in missing_old_b0 else ("old", "b0", m[1], int(m[2]))
        m = re.fullmatch(r"s5b_eval_(R\d)_seed(\d+)_\*", pattern)
        if m:
            return ("old", "w3", m[1], int(m[2]))
        raise AssertionError(f"unexpected pattern {pattern}")

    def rmse(path):
        kind, arm, ref, s = path
        table = fresh[arm] if kind == "fresh" else {"b0": old_b0, "w3": old_w3}[arm]
        return table[ref][SEEDS.index(s)]

    monkeypatch.setattr(AS6.A5.A3, "latest", latest)
    monkeypatch.setattr(AS6, "analyze_run",
                        lambda p: {"rmse_3d_m": rmse(p), "valid": (p[1], p[2], p[3]) not in invalid})
    monkeypatch.setattr(AS6.A2, "load", lambda p: p)
    monkeypatch.setattr(AS6.A2, "analyze_b0", lambda p: {"rmse_3d_m": rmse(p)})


def s6_like() -> dict:
    """Shaped like the S6 block: B0 ~0.424, B1 ~0.176, W3 ~0.13, seed-dependent so mis-pairing would show."""
    return {"b0": {r: per_seed(0.424, 0.0005) for r in REFS},
            "b1": {r: per_seed(0.176, -0.0003) for r in REFS},
            "w3": {r: per_seed(0.125, 0.002) for r in REFS}}


def test_better_case_pairs_by_seed_and_reference(monkeypatch):
    f = s6_like()
    f["w3"]["R2"] = per_seed(0.140, -0.002)          # a different seed order on R2
    install(monkeypatch, f)
    out = AS6.block()
    assert out["complete"] and not out["stopped_before_pairing"]
    for name, (a, b) in {"A_b1_vs_b0": ("b1", "b0"), "B_w3_vs_b1": ("w3", "b1")}.items():
        for ref in REFS:
            c = out["comparisons"][name][ref]
            assert [p["seed"] for p in c["pairs"]] == list(SEEDS)
            for i, p in enumerate(c["pairs"]):
                assert p[a] == f[a][ref][i] and p[b] == f[b][ref][i]
                assert p["diff_m"] == pytest.approx(f[a][ref][i] - f[b][ref][i], abs=1e-15)
            diffs = [f[a][ref][i] - f[b][ref][i] for i in range(5)]
            assert c["median_diff_m"] == pytest.approx(np.median(diffs))
            assert c["range_m"] == pytest.approx([min(diffs), max(diffs)])
            assert c["failed_seeds"] == [] and c["verdict"] == "better"


def test_regression_table_has_all_ten_pairs_and_signed_diffs(monkeypatch):
    f = s6_like()
    old = {r: [x - 0.001 for x in f["b0"][r]] for r in REFS}
    install(monkeypatch, f, old_b0=old)
    out = AS6.block()
    reg = out["regression"]["b0_vs_s5a_rerun"]
    assert len(reg) == 10 and {(x["ref"], x["seed"]) for x in reg} == {(r, s) for r in REFS for s in SEEDS}
    assert all(x["diff_m"] == pytest.approx(0.001) for x in reg)
    assert len(out["regression"]["w3_vs_s5b_eval_descriptive"]) == 10
    assert out["stops"]["b0_regression_over_1cm"] == [] and not out["stopped_before_pairing"]


@pytest.mark.parametrize("dev, stops", [(0.0099, False), (0.0101, True), (-0.0101, True)])
def test_stop1_fresh_b0_vs_s5a_rerun(monkeypatch, dev, stops):
    f = s6_like()
    old = {r: list(f["b0"][r]) for r in REFS}
    old["R2"][3] -= dev                               # fresh - old = dev on R2 seed 4 only
    install(monkeypatch, f, old_b0=old)
    out = AS6.block()
    hit = out["stops"]["b0_regression_over_1cm"]
    assert out["stopped_before_pairing"] is stops
    assert [(x["ref"], x["seed"]) for x in hit] == ([("R2", 4)] if stops else [])
    assert (out["comparisons"] == {}) is stops


def test_stop1_missing_s5a_rerun_stops_not_skips(monkeypatch):
    install(monkeypatch, s6_like(), missing_old_b0={("R1", 3)})
    out = AS6.block()
    assert out["complete"] is True                                  # every fresh run is there
    assert out["stops"]["b0_regression_missing_s5a_rerun"] == [{"ref": "R1", "seed": 3}]
    assert len(out["regression"]["b0_vs_s5a_rerun"]) == 9           # the other nine are still reported
    assert out["stopped_before_pairing"] is True and out["comparisons"] == {}


def test_no_missing_s5a_rerun_no_stop(monkeypatch):
    install(monkeypatch, s6_like())
    out = AS6.block()
    assert out["stops"]["b0_regression_missing_s5a_rerun"] == [] and not out["stopped_before_pairing"]


def test_w3_regression_is_descriptive_only(monkeypatch):
    f = s6_like()
    old = {r: [x + 0.05 for x in f["w3"][r]] for r in REFS}   # 5 cm off: reported, never a stop
    install(monkeypatch, f, old_w3=old)
    out = AS6.block()
    assert not out["stopped_before_pairing"]
    assert all(x["diff_m"] == pytest.approx(-0.05) for x in out["regression"]["w3_vs_s5b_eval_descriptive"])


@pytest.mark.parametrize("arm, ref, spread, stops", [("b1", "R2", 0.0105, True), ("b0", "R1", 0.0105, True),
                                                     ("b0", "R1", 0.0095, False), ("w3", "R1", 0.05, False)])
def test_stop2_baseline_range(monkeypatch, arm, ref, spread, stops):
    f = s6_like()
    f[arm][ref] = [0.2, 0.2 + spread, 0.2, 0.2, 0.2] if arm != "w3" else [0.10, 0.10 + spread, 0.10, 0.10, 0.10]
    old = {r: list(f["b0"][r]) for r in REFS}         # keep stop 1 out of it
    install(monkeypatch, f, old_b0=old)
    out = AS6.block()
    if arm != "w3":
        assert out["stops"]["baseline_ranges"][f"{arm}_{ref}"]["range_m"] == pytest.approx(spread)
    assert out["stops"]["baseline_range_over_1cm"] == ([f"{arm}_{ref}"] if stops else [])
    assert out["stopped_before_pairing"] is stops
    assert set(out["stops"]["baseline_ranges"]) == {"b0_R1", "b0_R2", "b1_R1", "b1_R2"}   # W3 has no range stop


def test_missing_run_stops_before_pairing(monkeypatch):
    install(monkeypatch, s6_like(), missing={("w3", "R1", 2)})
    out = AS6.block()
    assert out["complete"] is False and out["stopped_before_pairing"] and out["comparisons"] == {}


@pytest.mark.parametrize("w3_r1, verdict", [
    ([0.165, 0.165, 0.165, 0.165, 0.165], "better"),                    # every diff -1.1 cm, median < -delta
    ([0.160, 0.161, 0.180, 0.160, 0.182], "no worse"),                  # median < -delta but two pairs positive
    ([0.181, 0.181, 0.181, 0.181, 0.181], "no worse"),                  # median +0.5 cm <= delta
    ([0.196, 0.196, 0.196, 0.196, 0.196], "worse or inconclusive"),     # median +2 cm > delta
])
def test_comparison_b_verdicts(monkeypatch, w3_r1, verdict):
    f = s6_like()
    f["b1"] = {r: [0.176] * 5 for r in REFS}
    f["w3"]["R1"] = w3_r1
    install(monkeypatch, f)
    out = AS6.block()
    assert out["comparisons"]["B_w3_vs_b1"]["R1"]["verdict"] == verdict
    assert out["comparisons"]["B_w3_vs_b1"]["R2"]["verdict"] == "better"


def test_failed_run_blocks_better_for_its_own_comparison_only(monkeypatch):
    install(monkeypatch, s6_like(), invalid={("w3", "R1", 3), ("b1", "R2", 5)})
    out = AS6.block()
    cb, ca = out["comparisons"]["B_w3_vs_b1"], out["comparisons"]["A_b1_vs_b0"]
    assert cb["R1"]["failed_seeds"] == [3] and cb["R1"]["verdict"] == "worse or inconclusive"
    assert ca["R2"]["failed_seeds"] == [5] and ca["R2"]["verdict"] == "worse or inconclusive"
    # failures count against the arm under test (the S3 rule), not against the baseline of a comparison:
    assert cb["R2"]["failed_seeds"] == [] and cb["R2"]["verdict"] == "better"
    assert ca["R1"]["verdict"] == "better"


def test_decide_boundaries():
    dec = AS6.A5.decide
    assert dec([-D] * 5, [], D) == "no worse"                  # "better" needs median strictly below -delta
    assert dec([-D - 1e-9] * 5, [], D) == "better"
    assert dec([D] * 5, [], D) == "no worse"                   # median exactly +delta is still "no worse"
    assert dec([-0.05] * 4, [], D) == "incomplete"
    assert dec([-0.05] * 5, [1], D) == "worse or inconclusive"


def test_time_errors_window_peak_and_late_rmse(monkeypatch):
    t0, dt = 10.0, 0.5
    tg = np.arange(0.0, 60.0, dt)
    def e_of(ta):                                              # known error profile vs time since the start
        if abs(ta - 1.0) < 1e-9:
            return 2.0
        if abs(ta - 20.0) < 1e-9:
            return 0.6
        return 1.0 if ta < 5.0 else 0.3
    monkeypatch.setattr(AS6.A2, "active_window", lambda info: (t0, t0 + 40.0))
    monkeypatch.setattr(AS6.A2, "gt_states", lambda gt: (tg, np.zeros((len(tg), 12))))
    monkeypatch.setattr(AS6.REF, "path_errors", lambda ref, t, p, yaw: {"e3d": e_of(t)})
    r = AS6.time_errors({"info": {"ref": "R1", "yaw_mode": "fixed"}, "gt": None})
    ta = tg[(tg >= t0) & (tg <= t0 + 40.0)] - t0
    late = np.array([e_of(t) for t in ta if t >= 5.0])
    assert r["rmse_t5_m"] == pytest.approx(np.sqrt(np.mean(late ** 2)))
    assert (r["peak_m"], r["peak_t_s"]) == (2.0, 1.0)
    assert (r["peak_after_t5_m"], r["peak_after_t5_t_s"]) == (0.6, 20.0)
