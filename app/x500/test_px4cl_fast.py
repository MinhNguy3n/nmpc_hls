"""px4cl_fast (go-node-speed-hilk 3.2) is bit-identical to the numpy reference: px4cl_model.solver_rollout and
state_est.propagate (the reference loop, kept as state_est.propagate_ref), on random states and inputs at both model
points, including the horizontal (9.81) and vertical acceleration saturations."""
from __future__ import annotations

import numpy as np
import pytest

import px4cl_fast as F
import px4cl_model as M
import state_est as SE


@pytest.fixture(autouse=True)
def _restore_point():
    p = M.POINT
    yield
    M.use_point(p)


@pytest.mark.parametrize("point", ["x500_est_h0", "mockup_s5a"])
def test_rollout_bit_identical(point):
    M.use_point(point)
    rng = np.random.default_rng(7)
    sat = 0
    for i in range(300):
        x0 = rng.normal(0, [1, 1, 1, 1, 1, 0.5, 2, 2, 0.1, 1, 1, 1]) * (8 if i % 10 == 0 else 1)
        u = rng.uniform(-100, 100, (25, 3)) * (3 if i % 7 == 0 else 1)
        a, b = M.solver_rollout(x0, u), F.solver_rollout(x0, u)
        assert a.shape == b.shape and np.array_equal(a, b), i
        sat += int(np.any(np.hypot(a[:, 6], a[:, 7]) > 5))
    assert sat > 0                                     # some cases exercise the large-acceleration branch


@pytest.mark.parametrize("point", ["x500_est_h0", "mockup_s5a"])
def test_propagate_bit_identical(point):
    M.use_point(point)
    rng = np.random.default_rng(11)
    for i in range(300):
        x0 = rng.normal(0, 1, 12)
        x0[8] = 0.0
        ts = np.sort(rng.uniform(-0.1, 0.1, 6))
        ps, vs = rng.normal(0, 1, (6, 3)), rng.normal(0, 0.6, (6, 3))
        if i % 9 == 0:
            vs[2, 1] = np.nan                             # the reference's nan_to_num path
        sp = SE.sp_from_log(ts, ps, vs)
        t0 = float(rng.uniform(-0.05, 0.0))
        t1 = t0 + float(rng.uniform(-0.01, 0.09))
        a, b = SE.propagate_ref(x0, t0, t1, sp), F.propagate(x0, t0, t1, sp)
        assert np.array_equal(a, b), i
        assert np.array_equal(SE.propagate(x0, t0, t1, sp), a)


def test_ref_p_is_ref_at_p():
    import references as REF
    rng = np.random.default_rng(3)
    for name in REF.NAMES:
        for t in np.r_[rng.uniform(-5, 50, 2000), 0.0, REF.DURATION, -1e-9]:
            for ym in ("tangent", "constant"):
                assert np.array_equal(np.array(REF.ref_p(name, float(t))), REF.ref_at(name, float(t), ym).p)


def test_sp_from_log_index_and_nan_to_num():
    rng = np.random.default_rng(5)
    for _ in range(200):
        ts = np.sort(rng.uniform(0, 1, int(rng.integers(1, 30))))
        if len(ts) > 3:
            ts[2] = ts[1]                                   # ties
        sp = SE.sp_from_log(ts, list(range(len(ts))), list(range(len(ts))))
        for t in np.r_[rng.uniform(-0.2, 1.2, 50), ts]:
            j_ref = int(np.clip(np.searchsorted(ts, t, side="right") - 1, 0, len(ts) - 1))
            assert sp(float(t))[0] == j_ref
    v = np.array([np.nan, np.inf, -np.inf, 1.5, -0.0, 0.0])
    assert np.array_equal(np.array([F._nan_to_num(float(x)) for x in v]), np.nan_to_num(v))
