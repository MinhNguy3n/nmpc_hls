"""Tests for the S5a closed-loop model (px4cl_model.py) and its identification helpers (ident_px4cl.py)."""

from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ident_px4cl as ID  # noqa: E402
import px4cl_model as M  # noqa: E402


def test_hover_is_an_equilibrium():
    x = np.zeros(12)
    x[2] = x[11] = 1.5
    assert np.allclose(M.derivative(x, [0, 0, 0], M.Params()), 0)


def test_position_setpoint_integrates_velocity_setpoint():
    x = np.zeros(12)
    t, xs = M.simulate(x, [0.0], [[0.4, -0.2, 0.1]], 1.0, M.Params())
    assert np.allclose(xs[-1, 9:12], [0.4, -0.2, 0.1], atol=1e-9)


def test_constant_velocity_setpoint_is_tracked_in_steady_state():
    x = np.zeros(12)
    t, xs = M.simulate(x, [0.0], [[0.5, 0.0, 0.0]], 30.0, M.Params(tau_xy=0.3))
    assert xs[-1, 3] == pytest.approx(0.5, abs=1e-3)              # v -> v_sp
    assert xs[-1, 0] - xs[-1, 9] == pytest.approx(0.0, abs=1e-3)  # p -> p_sp (no lag in steady state)


def test_acceleration_lag_and_saturation():
    P = M.Params(tau_xy=0.5, a_xy_max=1.0)
    x = np.zeros(12)
    x[9] = 10.0                                                   # large position error -> saturated a_cmd
    a_cmd = M.accel_command(x, [0, 0, 0], P)
    assert math.hypot(a_cmd[0], a_cmd[1]) == pytest.approx(1.0)
    xs = x.copy()
    for _ in range(int(0.5 / 0.005)):                             # one time constant
        xs = M.rk4(xs, [0, 0, 0], P, 0.005)
    assert 0.55 < xs[6] < 0.7                                     # ~ 1 - e^-1 of the saturated command
    Pz = M.Params(a_z_up=2.0, a_z_dn=1.0)
    x = np.zeros(12)
    x[11] = -10.0
    assert M.accel_command(x, [0, 0, 0], Pz)[2] == pytest.approx(-1.0)
    x[11] = 10.0
    assert M.accel_command(x, [0, 0, 0], Pz)[2] == pytest.approx(2.0)


def test_cascade_gains_match_px4_equations():
    P = M.Params()
    x = np.zeros(12)
    x[0], x[3], x[6], x[9] = 0.1, 0.2, 0.05, 0.4                  # p, v, a, p_sp in x
    u = [0.3, 0, 0]
    v_tot = 0.3 + P.Kp_xy * (0.4 - 0.1)
    expect = P.Kv_xy * (v_tot - 0.2) - P.Kd_xy * 0.05
    assert M.accel_command(x, u, P)[0] == pytest.approx(expect)


def test_step_discrete_equals_fine_simulation():
    x = np.zeros(12)
    u = [0.2, 0.1, -0.05]
    a = M.step_discrete(x, u, M.Params(), 0.05, 10)
    t, xs = M.simulate(x, [0.0], [u], 0.05, M.Params(), h=0.005)
    assert np.allclose(a, xs[-1], atol=1e-12)


def test_smooth_diff_and_rule():
    t = np.arange(0, 2, 0.01)
    v = np.stack([np.sin(t), t ** 2, 0 * t], axis=1)
    a = ID.smooth_diff(t, v)
    assert np.allclose(a[10:-10, 0], np.cos(t[10:-10]), atol=1e-3) and np.allclose(a[10:-10, 1], 2 * t[10:-10], atol=1e-6)
    assert ID.summarize(np.array([0.01, 0.02, 0.04, 0.05]))["pass"]
    assert not ID.summarize(np.array([0.06, 0.07, 0.08]))["pass"]
    assert ID.RULE == {"median_m": 0.05, "p90_m": 0.10}


def test_identification_recovers_known_parameters_on_synthetic_data():
    # synthetic log from the model itself: the fit must recover tau_xy and tau_z
    true = M.Params(tau_xy=0.4, tau_z=0.12, a_xy_max=3.0)
    t_sp = np.arange(0, 12, 0.02)
    v_sp = np.stack([0.4 * np.sin(0.7 * t_sp), 0.3 * np.sin(1.1 * t_sp + 1), 0.1 * np.sin(0.9 * t_sp)], axis=1)
    x0 = np.zeros(12)
    ts, xs = M.simulate(x0, t_sp, v_sp, 12.0, true, h=0.01)
    psp = np.stack([np.interp(t_sp, ts, xs[:, 9 + k]) for k in range(3)], axis=1)
    d = {"name": "synthetic", "t": ts, "p": xs[:, 0:3], "v": xs[:, 3:6], "a": xs[:, 6:9], "t_sp": t_sp,
         "p_sp": psp, "v_sp": v_sp, "t0": 0.0, "t1": 12.0, "p_sp_given": False}
    P, info = ID.fit([d], M.Params())
    assert P.tau_xy == pytest.approx(0.4, rel=0.05) and P.tau_z == pytest.approx(0.12, rel=0.15)
    assert np.median(ID.evaluate([d], P)) < 1e-3


# ---------------------------------------------------------------- S5b solver form and planner_cl
import planner_cl as PC  # noqa: E402


def test_solver_form_close_to_validated_model():
    rng = np.random.default_rng(9)
    PV = M.Params(tau_xy=0.530, tau_z=0.02, a_xy_max=13.4)
    for _ in range(30):
        x0 = np.concatenate([rng.uniform(-1, 1, 3), rng.uniform(-0.5, 0.5, 3), [*rng.uniform(-0.5, 0.5, 2), 0.0],
                             rng.uniform(-1, 1, 3)])
        u = rng.uniform(-100, 100, (25, 3))
        xs = x0.copy()
        for k in range(25):
            xs = M.step_discrete(xs, u[k] * M.U_SCALE, PV, 0.05, 10)
        S = M.solver_rollout(x0, u)[-1]
        assert np.linalg.norm(S[0:3] - xs[0:3]) < 0.01                       # < 1 cm at the 1.25 s horizon


def test_plan_setpoint_is_the_integral_of_the_velocity_setpoint():
    x0 = np.zeros(12)
    x0[9:12] = [1.0, 2.0, 1.5]
    u = np.tile([50.0, -25.0, 40.0], (25, 1))
    plan = PC.Plan(1, 10.0, PC.rollout(x0, u), u, 0.0)
    p, v, yaw = plan.setpoint(10.0 + 0.03)
    assert np.allclose(v, u[0] * M.U_SCALE) and np.isnan(yaw)
    assert np.allclose(p, [1.0, 2.0, 1.5] + 0.03 * u[0] * M.U_SCALE, atol=1e-9)
    assert np.allclose(plan.p_sp_at(10.0 + 0.5), [1.0, 2.0, 1.5] + 0.5 * u[0] * M.U_SCALE, atol=1e-9)


def test_planner_cl_diagnostics():
    u = np.zeros((25, 3))
    u[:, 0] = 100.0                                                           # 0.8 m/s > the validated 0.63
    x0 = np.zeros(12)
    d = PC.diagnostics(u, PC.rollout(x0, u))
    assert d["infeasible_stage_frac"] == 1.0 and d["pred_over_tilt"] == 0 and d["w_max"] > 0.1
    assert PC.A_ENV == pytest.approx(1.7298, abs=1e-3)


@pytest.mark.skipif(not PC.solver_binary(1).exists(), reason="PX4CL C model not built")
def test_px4cl_c_model_matches_python_solver_form():
    import subprocess
    rng = np.random.default_rng(4)
    x0 = np.concatenate([rng.uniform(-1, 1, 3), rng.uniform(-0.5, 0.5, 3), [0.3, -0.2, 0.0], rng.uniform(-1, 1, 3)])
    u = rng.uniform(-100, 100, (25, 3))
    r = subprocess.run([str(PC.solver_binary(1)), "trajectory"], capture_output=True, text=True, check=True,
                       input=" ".join(f"{v:.12g}" for v in [*x0, *np.zeros(300), *u.ravel()]))
    S = np.array([[float(v) for v in ln.split()[2:14]] for ln in r.stdout.splitlines() if ln.startswith("S ")])
    assert S.shape == (25, 12) and np.abs(S - M.solver_rollout(x0, u)[1:]).max() < 1e-6


# ---------------------------------------------------------------- S5b analysis
import analyze_s5b as AS  # noqa: E402


def test_s5b_unpack_solves_checks_the_width():
    nu = 3
    width = 2 + 12 + nu + 2 * 25 * nu + 300 + 78 + 1
    S = AS.unpack_solves(np.arange(2 * width, dtype=float).reshape(2, width), nu)
    assert S["useq"].shape == (2, 25, 3) and S["plan_xyz"].shape == (2, 26, 3) and S["J"][0, 0] == width - 1
    with pytest.raises(ValueError):
        AS.unpack_solves(np.zeros((2, width)), 4)


def test_s5b_extrapolation_fraction_counts_only_plan_ticks_in_the_active_window():
    st = np.zeros((6, 11))
    st[:, 0] = [0, 1, 2, 3, 4, 5]
    st[:, 3] = [1, 1, 1, 2, 1, 1]                       # source: 1 plan, 2 hold
    st[1, 7] = 0.7                                      # over 0.63 horizontally
    st[2, 9] = -0.25                                    # over 0.2 vertically
    st[3, 7] = 5.0                                      # a hold tick: not counted
    e = AS.extrapolation(st, 1.0, 4.0)
    assert e["n_ticks"] == 3 and e["frac"] == pytest.approx(2 / 3)


def test_s5b_decision_and_tie_break():
    assert AS.decide([-0.02, -0.03, -0.015, -0.02, -0.04], [], 0.01) == "better"
    assert AS.decide([0.005, -0.02, 0.0, 0.01, -0.03], [], 0.01) == "no worse"
    assert AS.decide([0.005, -0.02, 0.0, 0.01, -0.03], [3], 0.01) == "worse or inconclusive"
    assert AS.decide([0.0] * 4, [], 0.01) == "incomplete"
    assert AS.SIMPLICITY == (1, 2, 3, 4, 6, 5) and sorted(AS.SIMPLICITY) == list(AS.SETS)
