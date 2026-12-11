"""sitl/sup_check.py (go-cube-supervisor-desk 2.5): the desk test's sequence check on synthetic run folders."""

from __future__ import annotations

import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent / "sitl"))
import sup_check as S  # noqa: E402

T0 = 1797000000.0


def make_run(tmp: Path, node: list, px4: list, mocap_ev: list = (), sup: list = (), outcome=None, killed=False,
             console: list = ()) -> Path:
    r = tmp / "run1"
    (r / "mocap").mkdir(parents=True)
    evs = [{"event": e, "t_sim": T0 + t, "wall": t, "phase": "x"} for t, e in node]
    if killed:
        (r / "raw").mkdir()
        (r / "raw" / "events.jsonl").write_text("".join(json.dumps(e) + "\n" for e in evs) + '{"event": "tor')
        (r / "arena.log").write_text("".join(f"[INFO] [{T0 + t:.9f}] [x500_arena]: {e}\n" for t, e in console))
    else:
        (r / "node_summary.json").write_text(json.dumps({"events": evs, "result": outcome}))
    rows = ["wall,kind,v1,v2,v3,px4_timestamp_us,v5,v6"] + [f"{T0 + t},{k},{a},{b},{c},0,0,0" for t, k, a, b, c in px4]
    (r / "mocap" / "px4_monitor.csv").write_text("\n".join(rows) + "\n")
    (r / "mocap" / "desk_mocap.json").write_text(json.dumps({"events": [[T0 + t, m] for t, m in mocap_ev]}))
    (r / "sup_events.txt").write_text("".join(f"{T0 + t} {m}\n" for t, m in sup))
    return r


PX4_START = [(-9, "status", 4, 1, 0), (-9, "land", 1, 1, 1), (-9, "fs", 1, 0, 0), (1.2, "status", 14, 1, 0),
             (2.3, "status", 14, 2, 0), (4.0, "land", 0, 0, 0)]
PX4_LAND = [(60.0, "status", 18, 2, 0), (66.0, "land", 1, 1, 1), (68.0, "status", 18, 1, 0)]
NODE_ACTIVE = [(0.0, "HIL: solver"), (0.1, "phase preflight"), (2.4, "phase takeoff"), (3.5, "phase hover_start"),
               (6.5, "phase active")]


def run_check(r: Path, test: str) -> tuple[int, dict]:
    rc = S.main([str(r), "--test", test, "--json", str(r / "c.json")])
    return rc, json.loads((r / "c.json").read_text())


def test_t1_the_baseline_passes(tmp_path):
    node = NODE_ACTIVE + [(46.5, "phase hold_end"), (49.5, "phase land"), (68.5, "done: complete ")]
    r = make_run(tmp_path, node, PX4_START + PX4_LAND, outcome={"outcome": "complete", "reason": ""})
    rc, res = run_check(r, "T1")
    assert rc == 0 and res["ok"] and all(s["ok"] for s in res["steps"])


def test_t1_fails_when_px4_disarms_before_landing_or_the_outcome_differs(tmp_path):
    node = NODE_ACTIVE + [(13.0, "done: failed disarmed: disarmed by PX4 in active at t=1")]
    px4 = PX4_START + [(13.0, "status", 14, 1, 0)]                          # the 11 s pre-flight auto-disarm
    rc, res = run_check(make_run(tmp_path, node, px4, outcome={"outcome": "failed", "reason": "x"}), "T1")
    assert rc == 1 and not res["ok"]
    assert [s["step"] for s in res["steps"] if not s["ok"]][0] == "node: phase hold_end (40 s of active)"


def test_out_of_order_is_named(tmp_path):
    node = NODE_ACTIVE + [(46.5, "phase hold_end"), (49.5, "phase land"), (68.5, "done: complete ")]
    px4 = PX4_START + [(40.0, "status", 18, 2, 0), (66.0, "land", 1, 1, 1), (68.0, "status", 18, 1, 0)]
    rc, res = run_check(make_run(tmp_path, node, px4, outcome={"outcome": "complete"}), "T1")
    bad = [s for s in res["steps"] if not s["ok"]]
    assert rc == 1 and any("out of order" in s["note"] for s in bad)     # Land at 40 s, before the node's NAV_LAND


def test_t0_takeoff_failure_passes(tmp_path):
    node = [(0.1, "phase preflight"), (2.4, "phase takeoff"),
            (32.5, "supervisor: takeoff: did not settle at the start point at t=1"), (34.5, "phase land"),
            (50.0, "done: failed takeoff: did not settle at the start point at t=1")]
    px4 = PX4_START + [(34.6, "status", 18, 2, 0), (45.0, "land", 1, 1, 1), (47.0, "status", 18, 1, 0)]
    rc, _ = run_check(make_run(tmp_path, node, px4, outcome={"outcome": "failed"}), "T0")
    assert rc == 0


def test_t2_cut_then_stale_then_land(tmp_path):
    node = NODE_ACTIVE + [(16.6, "supervisor: stale: mocap age 0.102 s > 0.1 at t=1"), (18.6, "phase land"),
                          (40.0, "done: failed stale: mocap age 0.102 s > 0.1 at t=1")]
    px4 = PX4_START + [(18.7, "status", 18, 2, 0), (30.0, "land", 1, 1, 1), (32.0, "status", 18, 1, 0)]
    r = make_run(tmp_path, node, px4, mocap_ev=[(16.5, "cut start (a 10.0 s, d 3.0 s)"), (19.5, "cut end")],
                 outcome={"outcome": "failed"})
    assert run_check(r, "T2")[0] == 0


def test_t3_killed_node_uses_raw_events_and_the_console(tmp_path):
    px4 = PX4_START + [(17.6, "fs", 1, 0, 0), (17.6, "status", 18, 2, 1), (30.0, "land", 1, 1, 1),
                       (32.0, "status", 18, 1, 1)]
    r = make_run(tmp_path, NODE_ACTIVE[:-1], px4, sup=[(6.6, "node phase active seen"), (16.6, "node killed (SIGKILL)")],
                 killed=True, console=[(7.3, "phase active")])                # active only in the console
    rc, res = run_check(r, "T3")
    assert rc == 0 and res["node_outcome"] is None


def test_t4_user_disarm(tmp_path):
    node = NODE_ACTIVE + [(17.0, "done: failed disarmed: disarmed by PX4 in active at t=1")]
    px4 = PX4_START + [(16.9, "status", 14, 1, 0)]
    r = make_run(tmp_path, node, px4, sup=[(16.6, "disarm prompted")], outcome={"outcome": "failed"})
    assert run_check(r, "T4")[0] == 0


def test_arming_outside_the_test_fails(tmp_path):
    node = NODE_ACTIVE + [(17.0, "done: failed disarmed: disarmed by PX4 in active at t=1")]
    px4 = [(-5, "status", 4, 2, 0)] + PX4_START + [(16.9, "status", 14, 1, 0), (25.0, "status", 14, 2, 0)]
    r = make_run(tmp_path, node, px4, sup=[(16.6, "disarm prompted")], outcome={"outcome": "failed"})
    rc, res = run_check(r, "T4")
    assert rc == 1 and res["outside_the_test"] == {"armed_before_the_node": 1, "armed_again_after_the_final_disarm": 1}


@pytest.mark.parametrize("test", sorted(S.EXPECTED))
def test_every_test_starts_with_offboard_then_arming(test):
    labels = [lab for lab, _ in S.EXPECTED[test]]
    assert labels[:3] == ["PX4 in Offboard (nav_state 14)", "PX4 armed", "node: phase takeoff"]
