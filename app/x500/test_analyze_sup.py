"""analyze_sup.py (go-cube-supervisor-desk 2.7): the timing chains on a synthetic ULog and run folder."""

from __future__ import annotations

import json
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import analyze_sup as AS  # noqa: E402
from test_sup_check import NODE_ACTIVE, PX4_START, T0, make_run  # noqa: E402

OFF = 5000.0   # timesync estimated_offset (us): board time = (px4 - OFF) * 1e-6


def csv_topic(d: Path, topic: str, rows: list[dict]):
    keys = list(rows[0])
    (d / f"log_9_{topic}_0.csv").write_text(",".join(keys) + "\n" + "".join(
        ",".join(str(r[k]) for k in keys) + "\n" for r in rows))


def px4us(t_rel: float) -> int:
    return int(round((T0 + t_rel) * 1e6 + OFF))


def ulog(d: Path, land_at=60.0, test="T1"):
    d.mkdir()
    csv_topic(d, "timesync_status", [{"timestamp": px4us(t), "estimated_offset": OFF} for t in range(-20, 100, 5)])
    cmds = [{"timestamp": px4us(1.19), "command": 176, "param1": 1.0, "from_external": 1},
            {"timestamp": px4us(2.29), "command": 400, "param1": 1.0, "from_external": 1}]
    if test != "T3":
        cmds.append({"timestamp": px4us(land_at - 0.02), "command": 21, "param1": 0.0, "from_external": 1})
    csv_topic(d, "vehicle_command", cmds)
    csv_topic(d, "vehicle_command_ack", [{"timestamp": px4us(c["timestamp"] / 1e6 - T0 - OFF / 1e6 + 0.004),
                                          "command": c["command"], "result": 0} for c in cmds])
    nav = [(-10, 4), (1.2, 14), (land_at, 18)]
    csv_topic(d, "vehicle_status", [{"timestamp": px4us(t), "nav_state": n, "arming_state": 1} for t, n in nav])
    csv_topic(d, "actuator_armed", [{"timestamp": px4us(t), "armed": a} for t, a in
                                    ((-10, 0), (2.3, 1), (land_at + 8.0, 0))])
    csv_topic(d, "vehicle_land_detected", [{"timestamp": px4us(t), "landed": v} for t, v in
                                           ((-10, 1), (4.0, 0), (land_at + 6.0, 1))])
    csv_topic(d, "failsafe_flags", [{"timestamp": px4us(t), "offboard_control_signal_lost": v} for t, v in
                                    ((-10, 1), (1.0, 0), (land_at - 0.1, 1 if test == "T3" else 0))])
    csv_topic(d, "offboard_control_mode", [{"timestamp": px4us(t), "position": 1} for t in np.arange(1.0, 16.6, 0.1)])


def test_t1_chains_map_the_ulog_to_the_board_clock(tmp_path):
    node = NODE_ACTIVE + [(46.5, "phase hold_end"), (49.5, "phase land"), (68.5, "done: complete ")]
    px4 = PX4_START + [(60.0, "status", 18, 2, 0), (66.0, "land", 1, 1, 1), (68.0, "status", 18, 1, 0)]
    r = make_run(tmp_path, node, px4, outcome={"outcome": "complete"})
    np.savez(r / "status.npz", a=np.array([[T0 + 1.25, 14, 1, 0], [T0 + 2.35, 14, 2, 0]]))
    ulog(tmp_path / "csv")
    rc = AS.main([str(r), "--tests", "T1", "--ulog-csv", str(tmp_path / "csv"), "--out", str(tmp_path / "e.json")])
    e = json.loads((tmp_path / "e.json").read_text())["tests"][0]
    assert rc == 0 and e["sequence_ok"]
    off = {s["step"]: s for s in e["chains"]["offboard request"]["steps"]}
    assert off["PX4 ack"]["ms_from_previous"] == pytest.approx(4.0, abs=0.01)      # the offset removed
    assert off["PX4 state change"]["t"] == pytest.approx(T0 + 1.2, abs=1e-6)
    assert off["the node's receipt"]["ms_from_previous"] == pytest.approx(50.0, abs=0.01)
    land = {s["step"]: s for s in e["chains"]["land"]["steps"]}
    assert land["nav_state 18"]["t"] == pytest.approx(T0 + 60.0, abs=1e-6)
    assert land["landed"]["ms_from_previous"] == pytest.approx(6000.0, abs=0.01)
    assert land["disarmed"]["ms_from_previous"] == pytest.approx(2000.0, abs=0.01)


def test_t3_offboard_loss_chain(tmp_path):
    px4 = PX4_START + [(17.6, "fs", 1, 0, 0), (17.6, "status", 18, 2, 1), (30.0, "land", 1, 1, 1),
                       (32.0, "status", 18, 1, 1)]
    r = make_run(tmp_path, NODE_ACTIVE, px4, sup=[(16.6, "node killed (SIGKILL)")], killed=True)
    ulog(tmp_path / "csv", land_at=17.6, test="T3")
    AS.main([str(r), "--tests", "T3", "--ulog-csv", str(tmp_path / "csv"), "--out", str(tmp_path / "e.json")])
    c = json.loads((tmp_path / "e.json").read_text())["tests"][0]["chains"]["offboard loss"]
    st = {s["step"].split(" ->")[0]: s for s in c["steps"]}
    assert c["nav_state_after"] == 18
    assert st["the last offboard_control_mode in the ULog"]["t"] == pytest.approx(T0 + 16.5, abs=1e-3)
    assert st["offboard_control_signal_lost"]["ms_from_previous"] == pytest.approx(1000.0, abs=1.0)   # COM_OF_LOSS_T


def test_a_wrong_board_is_refused(tmp_path):
    from test_analyze_step4 import ulg
    with pytest.raises(SystemExit, match="REFUSED"):
        AS.main([str(tmp_path), "--tests", "T1", "--ulog-csv", str(tmp_path), "--fc", "cube-orange-plus",
                 "--ulog", str(ulg(tmp_path / "x.ulg", "CUBEPILOT_CUBEORANGE"))])


def test_t1_reports_thrust_and_the_hover_estimate_over_auto_land(tmp_path):
    node = NODE_ACTIVE + [(46.5, "phase hold_end"), (49.5, "phase land"), (68.5, "done: complete ")]
    px4 = PX4_START + [(60.0, "status", 18, 2, 0), (66.0, "land", 1, 1, 1), (68.0, "status", 18, 1, 0)]
    r = make_run(tmp_path, node, px4, outcome={"outcome": "complete"})
    d = tmp_path / "csv"
    ulog(d)
    ts = [(t, -(0.9 if t < 62 else 0.9 - 0.2 * (t - 62))) for t in np.arange(55.0, 70.0, 0.5)]
    csv_topic(d, "vehicle_thrust_setpoint", [{"timestamp": px4us(t), "xyz[0]": 0, "xyz[1]": 0, "xyz[2]": max(z, -1.0)}
                                             for t, z in ts])
    csv_topic(d, "hover_thrust_estimate", [{"timestamp": px4us(t), "hover_thrust": 0.5 + 0.01 * t}
                                           for t in range(0, 70, 5)])
    AS.main([str(r), "--tests", "T1", "--ulog-csv", str(d), "--out", str(tmp_path / "e.json"), "--thr-min", "0.12"])
    th = json.loads((tmp_path / "e.json").read_text())["tests"][0]["chains"]["land"]["thrust_and_hover_estimate"]
    assert th["thrust_at_land_start"] == pytest.approx(0.9) and th["thrust_at_landed"] == pytest.approx(0.1)
    assert th["hover_estimate_at_land_start"] == pytest.approx(1.1) and th["hover_estimate_at_landed"] == pytest.approx(1.15)
    assert th["land_detector_threshold_at_landed"] == pytest.approx(0.12 + 0.1 * (1.15 - 0.12))
