"""Tests of hil_smoke.py (plan Task 7): the per-tick split, the scheduling checks and the smoke rule, on synthetic
run folders (no board data)."""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import analyze_nmpc27 as AN  # noqa: E402
import hil_smoke as HS  # noqa: E402


def make_run(tmp_path, n=50, wait_ms=2.0, total_ms=20.0, other_ms=0.5, diag_ms=0.8):
    st = np.full((n, 14), np.nan)
    sq = np.zeros((n, 19))
    for i in range(n):
        k, m0 = i + 1, 1000.0 + 0.05 * i
        st[i, AN.ST_K], st[i, AN.ST_TICK0] = k, m0
        st[i, AN.ST_JOB0] = m0 + wait_ms * 1e-3
        st[i, AN.ST_READY] = m0 + (wait_ms + total_ms + other_ms) * 1e-3
        sq[i, AN.SQ["k"]] = k
        sq[i, AN.SQ["t_prep_us"]], sq[i, AN.SQ["t_fb_us"]] = 1e3, (total_ms - 1.0) * 1e3
        sq[i, AN.SQ["t_total_us"]], sq[i, AN.SQ["t_diag_us"]] = total_ms * 1e3, diag_ms * 1e3
    np.savez(tmp_path / "stages.npz", a=st)
    np.savez(tmp_path / "sqp.npz", a=sq)
    return tmp_path


def test_split_adds_up_to_result_ready(tmp_path):
    sp = HS.split_ms(make_run(tmp_path))
    assert sp["n"] == 50
    assert sp["wait"]["median"] == pytest.approx(2.0) and sp["other"]["median"] == pytest.approx(0.5, abs=1e-6)
    assert sp["result_ready"]["median"] == pytest.approx(2.0 + 20.0 + 0.5 + 0.8)
    assert sp["first_tick0_mono"] == pytest.approx(1000.0)


def write_sched(run, solver_policy="SCHED_FIFO", solver_cpus="3", other_cpus="0-2", governor="performance",
                t_set=999.0, ok=True):
    cf = {f"cpu{i}": {"governor": governor, "cur_khz": "1333333", "min_khz": "299999", "max_khz": "1333333"}
          for i in range(4)}
    side = {"cpufreq": cf, "sched_rt_runtime_us": "950000", "sched_rt_period_us": "1000000"}
    (run / "sched_settings.json").write_text(json.dumps({"node_cpus_at_start": "0-2", "before": side, "after": side}))
    rows = [{"t_mono": 998.0, "tid": 10, "comm": "x500_node", "policy": "SCHED_OTHER", "rt_priority": 0,
             "cpus_allowed": other_cpus, "last_cpu": 0},
            {"t_mono": 998.0, "tid": 11, "comm": "x500_solver", "policy": "SCHED_OTHER", "rt_priority": 0,
             "cpus_allowed": "0-2", "last_cpu": 1},
            {"t_mono": 999.5, "tid": 11, "comm": "x500_solver", "policy": solver_policy,
             "rt_priority": 80 if solver_policy == "SCHED_FIFO" else 0, "cpus_allowed": solver_cpus, "last_cpu": 3}]
    (run / "threads_sched.json").write_text(json.dumps({"rows": rows}))
    (run / "sched_helper.jsonl").write_text(json.dumps({"ev": "thread_set", "t_mono": t_set, "tid": 11,
                                                        "policy": solver_policy, "priority": 80, "cpus": [3],
                                                        "ok": ok, "errors": []}) + "\n")


def test_sched_as_planned(tmp_path):
    write_sched(tmp_path)
    r = HS.sched_check(tmp_path, first_tick0=1000.0)
    assert r["settings_as_planned"] and r["solver_fifo_cpu3"] and r["fifo_before_first_tick"]
    assert r["fifo_set_before_first_tick_s"] == pytest.approx(1.0) and r["sched_rt_before"] == ("950000", "1000000")


@pytest.mark.parametrize("kw", [dict(solver_policy="SCHED_OTHER"), dict(solver_cpus="0-3"), dict(other_cpus="0-3"),
                                dict(governor="userspace"), dict(t_set=1000.5), dict(ok=False)])
def test_sched_not_as_planned(tmp_path, kw):
    write_sched(tmp_path, **kw)
    assert HS.sched_check(tmp_path, first_tick0=1000.0)["settings_as_planned"] is False


def test_sched_missing_files_are_reported(tmp_path):
    r = HS.sched_check(tmp_path, first_tick0=1000.0)
    assert r["sched_settings"] == r["threads_sched"] == r["sched_helper"] == "missing"
    assert r["settings_as_planned"] is False


def test_smoke_rule_branches():
    ok = {"n": 10, "p99": 30.0, "late_42": 0}
    assert HS.smoke_rule(ok, 1).startswith("p99 <= 42 ms: go on")
    assert "late ticks" in HS.smoke_rule({**ok, "late_42": 2}, 1)
    assert "rebuild once with HPIPM SPEED" in HS.smoke_rule({**ok, "p99": 43.0}, 1)
    assert "H1 refuted on timing" in HS.smoke_rule({**ok, "p99": 43.0}, 2)
    assert "incomplete" in HS.smoke_rule({"n": 0}, 1)
