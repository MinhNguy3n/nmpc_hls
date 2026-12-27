"""Synthetic tests of analyze_hil_speed.evaluate and binary (no run folders)."""

import json

import numpy as np

import analyze_hil_speed as AS
from test_analyze_hil_nmpc27 import arrays, row

SEEDS = range(1, 11)


def setup(rr=None, path="/home/ubuntu/x500_hil/nmpc27/build_sqp_ros_speed/x500_node", sha="abc", tilt=True):
    rr = np.full(800, 30.0) if rr is None else rr
    rows = {s: row(0.06) for s in SEEDS}
    runs = {s: {"arrays": arrays(rr), "qp_iter": np.full(800, 22.0),
                "checks": {"tilt_check_pass": tilt, "scheduling_as_planned": True},
                "binary": {"cpp_bin": path, "sha256": sha, "is_speed_build": path.split("/")[-2] == AS.SPEED_BUILD}}
            for s in SEEDS}
    others = {"sil_b1": {s: row(0.24) for s in SEEDS}, "hil_balance": {s: row(0.069) for s in SEEDS}}
    return rows, runs, others


def test_clean_block():
    r = AS.evaluate(*setup())
    assert r["runs_complete_valid_speed_binary_scheduled"] and r["zero_late_and_p99_le_42"] and r["late_42"] == 0
    assert r["descriptive_rows_R3"]["sil_b1"]["verdict"] == "better"


def test_wrong_binary_flags_block():
    r = AS.evaluate(*setup(path="/home/ubuntu/x500_hil/nmpc27/build_sqp_ros/x500_node"))
    assert not r["runs_complete_valid_speed_binary_scheduled"] and not r["binary"]["all_speed_build"]


def test_late_tick():
    rr = np.full(800, 30.0)
    rr[0] = 42.1
    r = AS.evaluate(*setup(rr=rr))
    assert r["late_42"] == 10 and not r["zero_late_and_p99_le_42"]


def test_binary_reads_runner_cmd(tmp_path):
    (tmp_path / "runner_cmd.json").write_text(json.dumps(
        {"cpp_bin": "/x/build_sqp_ros_speed/x500_node", "cpp_bin_sha256": "f00"}))
    b = AS.binary(tmp_path)
    assert b["is_speed_build"] and b["sha256"] == "f00"
    assert not AS.binary(tmp_path / "missing")["is_speed_build"]


def r12_inputs(rr=None, sha="abc", hil_rmse=0.06, r3_late=0):
    per_ref, runs_r12 = {}, {}
    for ref in ("R1", "R2"):
        rows, runs, others = setup(rr=rr, sha=sha)
        rows = {s: row(hil_rmse) for s in SEEDS}
        others = {"sil_b1": {s: row(0.075 + 0.001 * s) for s in SEEDS}, "hil_balance": {s: row(0.06) for s in SEEDS}}
        per_ref[ref] = AS.evaluate(rows, runs, others, ref)
        runs_r12[ref] = runs
    r3 = {"binary": {"sha256": ["abc"]}, "runs_complete_valid_speed_binary_scheduled": True, "late_42": r3_late}
    return per_ref, runs_r12, r3


def test_r12_statement_holds():
    r = AS.evaluate_r12(*r12_inputs())
    assert r["same_binary_as_r3_block"] and r["zero_late_r12"] and r["vs_sil_b1_decide"] == {"R1": "better", "R2": "better"}
    assert r["combined_statement"]["holds"] and r["timing_r12"]["ticks"] == 20 * 800
    assert "descriptive_rows_R1" in r["per_ref"]["R1"]


def test_r12_other_binary_or_late_or_tracking_breaks_statement():
    assert not AS.evaluate_r12(*r12_inputs(sha="zzz"))["combined_statement"]["holds"]
    rr = np.full(800, 30.0)
    rr[7] = 42.01
    r = AS.evaluate_r12(*r12_inputs(rr=rr))
    assert r["late_42"] == 20 and not r["combined_statement"]["holds"]
    assert not AS.evaluate_r12(*r12_inputs(hil_rmse=0.079))["combined_statement"]["holds"]
    assert not AS.evaluate_r12(*r12_inputs(r3_late=1))["combined_statement"]["holds"]
