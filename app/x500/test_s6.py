"""S6 (B1) offline tests: the reference's analytic acceleration (the feed-forward B1 sends) and its frame."""

from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import references as REF  # noqa: E402
import state_bridge as B  # noqa: E402

A_ENV = 9.81 * math.tan(math.radians(10.0))


@pytest.mark.parametrize("name", REF.NAMES)
def test_b1_feedforward_is_the_derivative_of_the_reference_velocity(name):
    h = 1e-4
    for t in np.linspace(0.01, REF.DURATION - 0.01, 400):
        r = REF.ref_at(name, t)
        fd = (REF.ref_at(name, t + h).v - REF.ref_at(name, t - h).v) / (2 * h)
        assert np.allclose(r.a, fd, atol=1e-6)


def test_b1_feedforward_r3_nmpc2027():
    """R3's feed-forward acceleration: 0.75^2 / 0.43 = 1.308 m/s^2, inside the 10 deg envelope and below a_sat (9 deg)."""
    ts = np.r_[np.linspace(-1.0, REF.DURATION + 1.0, 40001), 0.0, REF.DURATION]
    a = np.array([REF.ref_at("R3", t).a for t in ts])
    n = np.hypot(a[:, 0], a[:, 1])
    assert np.abs(a[:, 2]).max() == 0.0 and n.max() == pytest.approx(0.75 ** 2 / 0.43)
    assert n.max() < A_ENV and n.max() < 9.81 * math.tan(math.radians(9.0))


@pytest.mark.parametrize("name", ("R1", "R2"))
def test_b1_feedforward_envelope_including_start_and_end(name):
    ts = np.r_[np.linspace(-1.0, REF.DURATION + 1.0, 40001), 0.0, REF.DURATION]
    a = np.array([REF.ref_at(name, t).a for t in ts])
    assert np.abs(a[:, 2]).max() == 0.0                                  # R2: z linear in time -> z'' = 0
    n = np.hypot(a[:, 0], a[:, 1])
    assert n.max() == pytest.approx(REF.RADIUS * REF.OMEGA ** 2) and n.max() < A_ENV
    assert n.max() == pytest.approx(0.197, abs=1e-3)
    for t in (0.0, 7.3, REF.DURATION):                                    # pointing at the centre
        r = REF.ref_at(name, t)
        assert np.allclose(np.cross(r.a[:2].tolist() + [0], r.p[:2].tolist() + [0]), 0, atol=1e-12)
        assert np.dot(r.a[:2], r.p[:2]) < 0
    assert np.allclose(REF.ref_at(name, -0.5).a, 0) and np.allclose(REF.ref_at(name, REF.DURATION + 0.5).a, 0)


def test_b1_acceleration_enu_to_ned():
    a_ned = B.T @ np.array([0.1, -0.2, 0.3])
    assert np.allclose(a_ned, [-0.2, 0.1, -0.3])


def test_b1_only_the_b1_branch_sends_acceleration():
    src = (HERE / "sitl" / "arena_node.py").read_text()
    import ast
    calls = [n for n in ast.walk(ast.parse(src)) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
             and n.func.attr == "send" and isinstance(n.func.value, ast.Name) and n.func.value.id == "self"]
    with_acc = [ast.unparse(c) for c in calls if len(c.args) > 4 or c.keywords]
    assert len(calls) == 12 and with_acc == ["self.send(r.p, r.v, r.yaw, 0, r.a if a.mode == 'b1' else None)"]
    assert "s.acceleration = [float(x) for x in B.T @ np.asarray(a_enu, float)] if a_enu is not None else NAN3" in src
