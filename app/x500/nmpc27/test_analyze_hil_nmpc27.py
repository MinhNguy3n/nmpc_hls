"""Synthetic tests of analyze_hil_nmpc27.evaluate (H1's verdict logic); no run folders needed."""

from pathlib import Path

import numpy as np
import pytest

import analyze_hil_nmpc27 as AH

SEEDS = range(1, 11)
KEYS = ("wait", "prep", "fb", "total", "other", "diag", "result_ready")


def row(rmse, valid=True):
    sq = {"requests": 800, "accepted": 800, "nlp_status_other": 0, "nlp_status_2_iter_limit": 0,
          "qp_status_nonzero": 0, "node_late_total": 0, "state_wait_ms_context": {"median": 15.0}}
    return {"run": f"r{rmse}", "valid": valid, "rmse_3d_m": rmse, "rmse_t_lt5_m": rmse, "rmse_t_ge5_m": rmse,
            "max_tilt_deg": 8.0, "sqp": sq}


def arrays(rr):
    rr = np.asarray(rr, float)
    return {"result_ready": rr, "split": {k: np.nan_to_num(rr) for k in KEYS}}


def setup(hil_rmse=0.05, b1_rmse=0.08, sil_sqpB=0.05, rr=None, n=10, invalid=()):
    rr = np.full(800, 20.0) if rr is None else rr
    hil = {ref: {s: (row(hil_rmse, (ref, s) not in invalid) if s <= n else None) for s in SEEDS} for ref in AH.AN.REFS}
    sil = {"b1": {ref: {s: row(b1_rmse + 0.001 * s) for s in SEEDS} for ref in AH.AN.REFS},
           "sqpB": {ref: {s: row(sil_sqpB) for s in SEEDS} for ref in AH.AN.REFS}}
    runs = {ref: {s: ({"arrays": arrays(rr), "checks": {}} if s <= n else None) for s in SEEDS} for ref in AH.AN.REFS}
    return hil, sil, runs


@pytest.fixture(autouse=True)
def no_smoke(monkeypatch):
    monkeypatch.setattr(AH, "SMOKE", Path("/nonexistent/hil_smoke.json"))


def test_confirmed():
    r = AH.evaluate(*setup())
    assert r["H1"]["verdicts"] == {"R1": "better", "R2": "better"}
    assert r["H1"]["timing_half_pass"] and r["H1"]["overall"] == "confirmed"
    assert r["timing_block"]["ticks"] == 30 * 800 and r["H1"]["late_ticks_block"] == 0


def test_one_late_tick_refutes():
    rr = np.full(800, 20.0)
    rr[5] = 42.5
    r = AH.evaluate(*setup(rr=rr))
    assert r["H1"]["late_ticks_block"] == 30 and r["H1"]["overall"] == "refuted"


def test_missing_result_ready_fails_timing():
    rr = np.full(800, 20.0)
    rr[3] = np.nan
    r = AH.evaluate(*setup(rr=rr))
    assert r["H1"]["ticks_without_result_ready"] == 30 and not r["H1"]["timing_half_pass"]
    assert r["H1"]["overall"] == "refuted"


def test_no_worse_refutes():
    r = AH.evaluate(*setup(hil_rmse=0.085))
    assert r["H1"]["verdicts"]["R1"] in ("no worse", "worse or inconclusive") and r["H1"]["overall"] == "refuted"


def test_failed_hil_run_blocks_better():
    r = AH.evaluate(*setup(invalid={("R2", 4)}))
    assert r["H1"]["verdicts"]["R2"] != "better" and r["H1"]["overall"] == "refuted"


def test_incomplete():
    r = AH.evaluate(*setup(n=4))
    assert r["H1"]["overall"] == "incomplete"


def test_secondary_label():
    r = AH.evaluate(*setup(hil_rmse=0.055, sil_sqpB=0.05))
    assert all(c["label"] == "matches" for c in r["secondary_hil_vs_sil_sqpB"].values())
    r = AH.evaluate(*setup(hil_rmse=0.065, sil_sqpB=0.05))
    assert all(c["label"] == "does not match" for c in r["secondary_hil_vs_sil_sqpB"].values())
