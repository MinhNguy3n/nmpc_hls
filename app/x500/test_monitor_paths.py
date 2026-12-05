"""Tests for sitl/monitor_paths.py (offline; no Gazebo): the gz text parser, arena.log events, the reference start
time from a wall-clock log stamp, and the error bookkeeping against analyze_s2 on a logged run."""

from __future__ import annotations

import collections
import json
from pathlib import Path
import sys

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "sitl"))
sys.path.insert(0, str(HERE))
import monitor_paths as M  # noqa: E402
import references as REF  # noqa: E402

SAMPLE = """header {
  stamp {
    sec: 12
    nsec: 500000000
  }
  data {
    key: "frame_id"
    value: "x500_est_mocap_0"
  }
}
child_frame_id: "x500_est_mocap_0"
pose {
  position {
    x: 2.0
    z: 1.5
  }
  orientation {
    w: 1
  }
}
twist {
  linear {
    x: 0.1
  }
}
header {
  stamp {
    sec: 12
    nsec: 504000000
  }
}
pose {
  position {
    x: 1.99
    y: 0.01
    z: 1.49
  }
}
"""


def test_parser_reads_stamp_and_position_and_zero_fields():
    p = M.OdomParser()
    out = [s for s in (p.feed(line) for line in SAMPLE.splitlines()) if s is not None]
    assert out == [pytest.approx((12.5, 2.0, 0.0, 1.5)), pytest.approx((12.504, 1.99, 0.01, 1.49))]


def test_parser_ignores_twist_linear_xyz():
    p = M.OdomParser()
    out = [s for s in (p.feed(line) for line in SAMPLE.splitlines()) if s is not None]
    assert all(abs(s[1] - 0.1) > 1e-9 for s in out)


def test_log_events(tmp_path):
    (tmp_path / "arena.log").write_text(
        "[INFO] [1796248140.450701169] [x500_arena]: phase hover_start\n"
        "[INFO] [1796248146.450644942] [x500_arena]: phase active\n"
        "[INFO] [1796248243.370519886] [x500_arena]: done: complete \n"
        '{"result": {"outcome": "complete"}}\n')
    ev = M.log_events(str(tmp_path))
    assert ev["active"] == pytest.approx(1796248146.450645)
    assert ev["outcome"] == "done: complete"


def test_log_events_missing_file(tmp_path):
    assert M.log_events(str(tmp_path)) == {}


def test_rtf_and_active_time_from_wall_stamp():
    # sim runs at RTF 0.5; the active phase starts at sim 30.0 s = wall 1000 + 60 s; the monitor notices 0.4 s later
    hist = collections.deque(maxlen=400)
    for k in range(200):
        wall = 1000.0 + 55.0 + k * 0.027
        hist.append((wall, (wall - 1000.0) * 0.5))
    rtf = M.rtf_estimate(hist)
    assert rtf == pytest.approx(0.5, abs=1e-9)
    t_active = hist[-1][1] - (hist[-1][0] - 1060.0) * rtf
    assert t_active == pytest.approx(30.0, abs=1e-9)


def test_rtf_needs_one_second_of_history():
    h = collections.deque([(1000.0 + 0.01 * k, 0.005 * k) for k in range(50)])
    assert M.rtf_estimate(h) is None


def test_track_restart_clears():
    tr = M.Track("R1")
    tr.add(10.0, (0, 0, 1))
    tr.t_active = 10.0
    tr.add(10.1, (0, 0, 1))
    tr.add(1.0, (0, 0, 0))                     # sim time went back: a new simulation
    assert tr.t_active is None and len(tr.t) == 1


def test_errors_match_reference_and_sign():
    tr = M.Track("R1")
    tr.t_active = 5.0
    for k in range(0, 300):
        t = 5.0 + 0.02 * k
        p = REF.ref_at("R1", t - 5.0).p + np.array([0.01, -0.02, 0.03])
        tr.add(t, p)
    te, e = tr.errors()
    assert len(te) == 300
    assert np.allclose(e, [0.01, -0.02, 0.03], atol=1e-9)


LOGS = Path.home() / "nmpc_sim/logs/x500_sitl"
RUN = sorted(LOGS.glob("e2_est_b1_R1_seed1_2026*"))


@pytest.mark.skipif(not RUN, reason="E2 log not present")
def test_rms_matches_analysis_on_a_logged_run():
    run = RUN[-1]
    info = json.loads((run / "arena.json").read_text())
    gt = np.load(run / "gt.npz")["a"]
    tr = M.Track(info["ref"], info["yaw_mode"])
    tr.t_active = info["active_t0"]
    for row in gt:
        tr.add(row[0], row[1:4])
    te, e = tr.errors()
    w = te <= REF.DURATION
    rms = float(np.sqrt(np.mean(np.sum(e[w] ** 2, axis=1))))
    import analyze_s2 as A2
    ref = A2.analyze_b0(A2.load(run))["rmse_3d_m"]
    assert rms == pytest.approx(ref, abs=5e-4)
