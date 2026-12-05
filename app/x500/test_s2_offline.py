"""S2 offline tests: supervisor, 3-D mocap emulator, charged delay, planner diagnostics, arena plans, and the
Luukkonen comparison. Host only (no ROS); the solver test needs the float C model (skipped without it)."""

from __future__ import annotations

import itertools
import math
from pathlib import Path
import sys

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "sitl"))
import arena_node as A  # noqa: E402
import charged_delay as CD  # noqa: E402
import mocap3d as M  # noqa: E402
import planner as PL  # noqa: E402
import references as REF  # noqa: E402
import rigid_body as RB  # noqa: E402
import state_bridge as B  # noqa: E402
import supervisor as SV  # noqa: E402


# ---------------------------------------------------------------- supervisor

def hover_state(p=(0, 0, 1.5), phi=0.0, theta=0.0):
    x = np.zeros(12)
    x[0:3] = p
    x[3], x[4] = phi, theta
    return x


def test_supervisor_ok_geofence_tilt_stale_latched():
    s = SV.Supervisor()
    assert s.check(0.0, "active", hover_state(), True, 0.01, 0.01) == "ok"
    assert s.check(0.1, "active", hover_state((2.6, 0, 1.5)), True, 0.01, 0.01) == "hold"      # x fence 2.5
    assert s.failed and s.reasons[0].startswith("geofence")
    assert s.check(0.1 + SV.HOLD_S + 0.01, "active", hover_state(), True, 0.01, 0.01) == "land"   # latched
    s = SV.Supervisor()
    assert s.check(0.0, "active", hover_state(phi=math.radians(10.5)), True, 0.0, 0.0) == "hold"
    assert s.reasons[0].startswith("tilt")
    s = SV.Supervisor()
    assert s.check(0.0, "active", hover_state(phi=math.radians(9.0)), True, 0.0, 0.0) == "ok"
    s = SV.Supervisor()
    assert s.check(0.0, "takeoff", hover_state((0, 0, 0.1)), True, 0.15, 0.0) == "hold"          # stale mocap
    assert s.reasons[0].startswith("stale")
    s = SV.Supervisor()
    assert s.check(0.0, "takeoff", hover_state((0, 0, 0.1)), True, 0.0, 0.0) == "ok"             # fence not yet
    s = SV.Supervisor()
    s.deadline_missed(3.0, "plan 7")
    assert s.check(3.02, "active", hover_state(), True, 0.0, 0.0) == "hold" and s.counts["deadline"] == 1


def test_tilt_deg():
    assert SV.tilt_deg(0, 0) == 0
    assert SV.tilt_deg(math.radians(10), 0) == pytest.approx(10)
    assert SV.tilt_deg(math.radians(6), math.radians(8)) == pytest.approx(
        math.degrees(math.acos(math.cos(math.radians(6)) * math.cos(math.radians(8)))))


# ---------------------------------------------------------------- mocap

def _feed(emu, t_end=3.0, rate=250.0):
    for t in np.arange(0, t_end, 1 / rate):
        emu.on_truth(t, [1.0, 2.0, 1.5], B.rot_zyx(0.05, -0.02, 1.0))
    return emu.due(1e9)


def test_mocap_paired_seeds_and_profile():
    prof = M.load_profile()
    f1 = _feed(M.Mocap3D(prof, 3))
    f2 = _feed(M.Mocap3D(prof, 3))
    f3 = _feed(M.Mocap3D(prof, 4))
    assert [f.capture for f in f1] == [f.capture for f in f2]
    assert all(np.allclose(a.p, b.p) for a, b in zip(f1, f2))
    assert not all(np.allclose(a.p, b.p) for a, b in zip(f1, f3[:len(f1)]))
    assert prof.rate_hz == 100.0 and M.chain_t_link() == pytest.approx(0.004)
    caps = np.array([f.capture for f in f1])
    d = np.diff(np.sort(caps))                         # 100 Hz from 250 Hz truth: 8 / 12 ms, mean 10 ms
    assert d.min() >= 0.008 - 1e-9 and abs(np.mean(d) - 0.010) < 0.0005
    for f in f1:
        assert f.arrival_px4 - f.arrival == pytest.approx(0.004)
        assert f.arrival - f.capture >= prof.T_mocap + prof.wifi_base - 1e-12
        assert np.linalg.norm(f.p - [1.0, 2.0, 1.5]) < 10 * prof.noise_xy * 3
    assert M.Mocap3D(prof, 1).mean_delay() == pytest.approx(0.005 + 0.003 + 0.002 + 0.004)


def test_mocap_cut_removes_frames():
    emu = M.Mocap3D(M.load_profile(), 1)
    emu.cut(1.0, 2.0)
    f = _feed(emu)
    assert not any(1.0 <= x.capture < 2.0 for x in f) and emu.stats["cut"] > 90


# ---------------------------------------------------------------- charged delay

def test_charged_delay_distribution_and_seed():
    t = CD.load_times()
    assert len(t) == 500
    assert np.median(t) * 1e3 == pytest.approx(26.35, abs=0.01) and t.max() * 1e3 == pytest.approx(27.31, abs=0.01)
    a = [CD.ChargedDelay(5).draw() for _ in range(1)]
    d1, d2 = CD.ChargedDelay(5), CD.ChargedDelay(5)
    s1 = [d1.draw() for _ in range(50)]
    assert s1 == [d2.draw() for _ in range(50)]
    assert all(total == pytest.approx(solve + CD.T_HOST_PX4) for solve, total in s1)
    assert all(solve in set(t) for solve, _ in s1)
    assert CD.ChargedDelay(1, "fixed_max").draw()[0] == pytest.approx(t.max())


# ---------------------------------------------------------------- planner

def test_rotor_thrusts_match_rigid_body_mixer_and_box_minimum():
    rng = np.random.default_rng(3)
    u = rng.uniform(-100, 100, (25, 4))
    w = PL.rotor_thrusts(u)
    for i in range(25):
        assert np.allclose(RB.u_of_w(w[i]), u[i])
    corners = np.array(list(itertools.product([-100, 100], repeat=4)), float)
    wc = PL.rotor_thrusts(corners)
    assert wc.min() == pytest.approx(-8.595) and wc.max() == pytest.approx(18.405)     # amendment B.2 figure
    assert np.allclose(PL.rotor_thrusts(np.zeros((1, 4))), 4.905)


def test_rollout_hover_and_plan_setpoint_interpolation():
    x0 = np.zeros(12)
    x0[2] = 1.5
    st = PL.rollout(x0, np.zeros((25, 4)))
    assert st.shape == (26, 12) and np.allclose(st[:, 2], 1.5, atol=1e-9)              # zero input = hover
    useq = np.zeros((25, 4))
    useq[:, 0] = 10.0                                                                   # climb
    st = PL.rollout(x0, useq)
    plan = PL.Plan(1, 10.0, st, useq, 0.0)
    p, v, y = plan.setpoint(10.0 + 2.5 * PL.TS)
    assert np.allclose(p, 0.5 * (st[2, 0:3] + st[3, 0:3])) and np.allclose(v, 0.5 * (st[2, 6:9] + st[3, 6:9]))
    assert np.allclose(plan.setpoint(9.0)[0], st[0, 0:3]) and np.allclose(plan.setpoint(99.0)[0], st[-1, 0:3])
    d = PL.diagnostics(useq, st)
    assert d["infeasible_stage_frac"] == 0.0 and d["pred_over_tilt"] == 0


def test_diagnostics_flags_infeasible_and_tilt():
    u = np.zeros((25, 4))
    u[:5, 1] = 100.0                                                                    # full roll torque
    st = PL.rollout(np.zeros(12), u)
    d = PL.diagnostics(u, st)
    assert d["infeasible_stage_frac"] == pytest.approx(5 / 25) and d["w_min"] < 0


@pytest.mark.skipif(not PL.solver_binary("float").exists(), reason="float C model not built")
def test_float_solver_serve_hover():
    s = PL.Solver(PL.solver_binary("float"), 7)
    try:
        x = np.zeros(12)
        x[2] = 1.5
        xref = np.tile(np.r_[0, 0, 1.5, 0, 0, 0, [0] * 6], (25, 1))
        seq = PL.PlanSequencer()
        for _ in range(3):
            useq, J = s.solve(x, xref, seq.u_curr, seq.warm)
            seq.update(useq)
        assert useq.shape == (25, 4) and np.all(np.abs(useq) <= 100) and np.isfinite(J)
        assert np.linalg.norm(PL.rollout(x, useq)[-1, 0:3] - [0, 0, 1.5]) < 0.5
    finally:
        s.close()


# ---------------------------------------------------------------- arena plans

def test_axis_plan_inside_fence_and_start_poses():
    for nm, d, p, yw in A.axis_plan():
        assert REF.fence_margin(p) >= 0.25, nm
    p, y = A.start_pose("b0", "R1", "tangent")
    assert np.allclose(p, [2, 0, 1.5]) and y == pytest.approx(math.pi / 2)
    assert np.allclose(A.start_pose("b0", "R2", "tangent")[0], [2, 0, 1.0])
    assert np.allclose(A.start_pose("stall", "R1", "tangent")[0], [0, 0, 1.5])


# ---------------------------------------------------------------- Luukkonen (2011), offline comparison
# T. Luukkonen, "Modelling and control of quadcopter", Aalto University, Mat-2.4108, Espoo, 22 Aug 2011
# (https://sal.aalto.fi/publications/pdf-files/eluu11_public.pdf), transcribed from the PDF pages:
#   eq. (4), p. 3:   nu = W_eta eta_dot, W_eta = [[1, 0, -S_th], [0, C_ph, C_th S_ph], [0, -S_ph, C_th C_ph]]
#   eq. (8), p. 3:   tau_B = [l k (-w2^2 + w4^2), l k (-w1^2 + w3^2), sum tau_Mi]
#   eq. (16), p. 5:  J = W_eta^T I W_eta (written out)
#   eq. (18), p. 5:  tau = tau_B = J eta_ddot + d/dt(J) eta_dot - 1/2 d/d eta (eta_dot^T J eta_dot)
#                    = J eta_ddot + C(eta, eta_dot) eta_dot
#   eq. (19), p. 6:  C11 ... C33 (below, as printed; C21 has psi_dot S_ph C_th where C12 has S_ph^2)
#   eq. (20), p. 6:  eta_ddot = J^-1 (tau_B - C(eta, eta_dot) eta_dot)
IXX, IYY, IZZ = 1.2, 1.2, 2.3


def _J(f, t):
    Sf, Cf, St, Ct = math.sin(f), math.cos(f), math.sin(t), math.cos(t)
    return np.array([[IXX, 0, -IXX * St], [0, IYY * Cf ** 2 + IZZ * Sf ** 2, (IYY - IZZ) * Cf * Sf * Ct],
                     [-IXX * St, (IYY - IZZ) * Cf * Sf * Ct, IXX * St ** 2 + IYY * Sf ** 2 * Ct ** 2 + IZZ * Cf ** 2 * Ct ** 2]])


def _C_printed(x):
    f, t = x[3], x[4]
    fd, td, pd = x[9:12]
    Sf, Cf, St, Ct = math.sin(f), math.cos(f), math.sin(t), math.cos(t)
    return np.array([
        [0,
         (IYY - IZZ) * (td * Cf * Sf + pd * Sf ** 2 * Ct) + (IZZ - IYY) * pd * Cf ** 2 * Ct - IXX * pd * Ct,
         (IZZ - IYY) * pd * Cf * Sf * Ct ** 2],
        [(IZZ - IYY) * (td * Cf * Sf + pd * Sf * Ct) + (IYY - IZZ) * pd * Cf ** 2 * Ct + IXX * pd * Ct,
         (IZZ - IYY) * fd * Cf * Sf,
         -IXX * pd * St * Ct + IYY * pd * Sf ** 2 * St * Ct + IZZ * pd * Cf ** 2 * St * Ct],
        [(IYY - IZZ) * pd * Ct ** 2 * Sf * Cf - IXX * td * Ct,
         (IZZ - IYY) * (td * Cf * Sf * St + fd * Sf ** 2 * Ct) + (IYY - IZZ) * fd * Cf ** 2 * Ct + IXX * pd * St * Ct
         - IYY * pd * Sf ** 2 * St * Ct - IZZ * pd * Cf ** 2 * St * Ct,
         (IYY - IZZ) * fd * Cf * Sf * Ct ** 2 - IYY * td * Sf ** 2 * Ct * St - IZZ * td * Cf ** 2 * Ct * St
         + IXX * td * Ct * St]])


def _Jdot_eta_d(x, h=1e-6):
    eta, ed = x[3:6], x[9:12]
    dJ = [(_J(*(eta + h * np.eye(3)[k])[:2]) - _J(*(eta - h * np.eye(3)[k])[:2])) / (2 * h) for k in range(3)]
    Jdot = sum(dJ[k] * ed[k] for k in range(3))
    grad = np.array([ed @ dJ[k] @ ed for k in range(3)])
    return Jdot @ ed, grad


def _random_x(rng, rates=True):
    x = np.zeros(12)
    x[3:5] = rng.uniform(-0.8, 0.8, 2)
    x[5] = rng.uniform(-3, 3)
    if rates:
        x[9:12] = rng.uniform(-2, 2, 3)
    return x


def test_luukkonen_J_is_eq16_and_torque_is_tau_B_confirmed():
    rng = np.random.default_rng(10)
    for _ in range(300):
        x = _random_x(rng, rates=False)
        W = B.euler_W(x[3], x[4])
        assert np.allclose(W.T @ RB.INERTIA @ W, _J(x[3], x[4]))                         # eq. (16) = W^T I W
        w = rng.uniform(0, 18, 4)
        # zero rates: the model's eta_ddot = J^-1 tau_B (eq. 18/20 with tau = tau_B, no W^T): CONFIRMED
        assert np.allclose(RB.solver_derivative_w(x, w)[9:12], np.linalg.solve(_J(x[3], x[4]), RB.body_torque(w)))


def test_model_rate_term_is_half_Jdot_not_luukkonen_C():
    rng = np.random.default_rng(11)
    worst_half, worst_pub, worst_lag = 0.0, 0.0, 0.0
    for _ in range(300):
        x = _random_x(rng)
        w = np.full(4, 4.905)
        c_model = RB.body_torque(w) - _J(x[3], x[4]) @ RB.solver_derivative_w(x, w)[9:12]
        jd, grad = _Jdot_eta_d(x)
        worst_half = max(worst_half, np.abs(c_model - 0.5 * jd).max())
        worst_pub = max(worst_pub, np.abs(c_model - _C_printed(x) @ x[9:12]).max())
        worst_lag = max(worst_lag, np.abs(c_model - (jd - 0.5 * grad)).max())
    assert worst_half < 1e-6                 # the model: J eta_ddot = tau_B - 1/2 Jdot eta_dot
    assert worst_pub > 0.5                   # NOT Luukkonen eq. (19)/(20) as printed: model != published
    assert worst_lag > 0.5                   # nor the Lagrangian term of eq. (18)


def test_lead_bound_keeps_setpoint_inside_the_plan():
    # A plan is used from its t_apply until the next plan's t_apply = t_apply + Ts + (charge spread <= 1.3 ms).
    # The setpoint at t + lead must stay inside the plan horizon (NH Ts) for the whole validity: lead <= 20 Ts holds.
    t = CD.load_times()
    spread = t.max() - t.min()
    worst = PL.TS + spread + 20 * PL.TS
    assert worst < PL.NH * PL.TS
    st = np.cumsum(np.ones((26, 12)), axis=0)                        # distinct states per stage
    plan = PL.Plan(1, 10.0, st, np.zeros((25, 4)), 0.0)
    p, _, _ = plan.setpoint(10.0 + worst)
    assert p[0] < st[-1, 0]                                           # not clamped at the horizon end


def test_excitation_stays_well_inside_the_fence_and_the_tilt_envelope():
    for seed in (201, 202, 203):
        tt = np.arange(0, A.EXC_STEP_S + A.EXC_SINE_S, 0.02)
        p0 = np.array([0.0, 0.0, 1.5])
        vv = np.array([A.excite_v(t, seed) for t in tt])
        pp = p0 + np.concatenate([[np.zeros(3)], np.cumsum((vv[1:] + vv[:-1]) / 2 * 0.02, axis=0)])
        assert min(REF.fence_margin(p) for p in pp) >= 0.5                  # >= 0.5 m inside the fence everywhere
        assert np.max(np.abs(pp[:, 0:2])) <= 1.6 and np.max(np.abs(pp[:, 2] - 1.5)) <= 0.5
        acc = np.diff(vv[A.EXC_STEPS.__len__():], axis=0) / 0.02
        sine = tt >= A.EXC_STEP_S
        a_sine = np.abs(np.diff(vv[sine], axis=0) / 0.02)
        assert np.max(np.hypot(a_sine[:, 0], a_sine[:, 1])) <= 1.73        # tilt envelope (10 deg) in the sine part
        assert np.max(np.hypot(vv[:, 0], vv[:, 1])) <= 0.6
    # +0.4 m/s for 2 s; the trapezoid across the two step edges is off by <= 1 mm per edge at 5 ms
    assert np.allclose(A.excite_p(5.0, 201, [0, 0, 1.5]), [0.8, 0, 1.5], atol=3e-3)
    assert not np.allclose(A.excite_v(40.0, 201), A.excite_v(40.0, 202))              # seeds differ


# ---------------------------------------------------------------- layer-2 safety trip (2026-11-24 decision)

def _xv(p, v):
    x = np.zeros(12)
    x[0:3], x[6:9] = p, v
    return x


@pytest.mark.parametrize("face, axis, sign, x_net", [("east", 0, 1, 3.5), ("west", 0, -1, 3.5), ("north", 1, 1, 4.0),
                                                     ("south", 1, -1, 4.0), ("ceiling", 2, 1, 5.0)])
def test_safety_trip_per_net_face(face, axis, sign, x_net):
    limit = x_net - SV.R_DRONE - SV.SAFETY_MARGIN                     # 3.02 / 3.52 / 4.52 along the normal
    base = np.array([0.0, 0.0, 1.5])
    for v_out, kb in ((0.0, SV.K_B_XY), (1.0, SV.K_B_XY if axis < 2 else SV.K_B_Z)):
        p = base.copy()
        v = np.zeros(3)
        v[axis] = sign * v_out
        p[axis] = sign * (limit - kb * v_out + 0.01)                  # 1 cm beyond the trip point
        assert SV.safety_margins(_xv(p, v))[face] == pytest.approx(-0.01)
        s = SV.Supervisor()
        assert s.check(0.0, "active", _xv(p, v), True, 0.0, 0.0) == "hold"
        assert s.reasons[0].startswith("safety") or s.reasons[0].startswith("geofence")
        p[axis] = sign * (limit - kb * v_out - 0.01)                  # 1 cm short: no safety trip from this face
        assert SV.safety_margins(_xv(p, v))[face] == pytest.approx(0.01)
    # inward speed does not count
    p = base.copy()
    p[axis] = sign * (limit - 0.05)
    v = np.zeros(3)
    v[axis] = -sign * 2.0
    assert SV.safety_margins(_xv(p, v))[face] == pytest.approx(0.05)


def test_safety_trip_floor():
    # floor: x = -z, x_net = 0: trip if z <= R_DRONE + MARGIN + K_B max(-vz, 0)
    assert SV.safety_margins(_xv([0, 0, 0.49], [0, 0, 0]))["floor"] == pytest.approx(0.01)
    assert SV.safety_margins(_xv([0, 0, 1.0], [0, 0, -0.6]))["floor"] == pytest.approx(1.0 - 0.48 - 0.6 * SV.K_B_Z)
    assert SV.safety_margins(_xv([0, 0, 1.0], [0, 0, +0.6]))["floor"] == pytest.approx(0.52)


def test_safety_trip_matches_the_crash_scenario_and_spares_the_hover():
    # the S3 crash: fence trip at y = 3.02 m moving outward at 1.65 m/s -> the safety rule trips well before
    # at 1.65 m/s outward the rule trips at y = 3.62 - 0.10 - 0.92 * 1.65 = 2.00 m, a metre before the fence
    assert SV.safety_margins(_xv([0.5, 2.5, 1.5], [0, 1.65, 0]))["north"] == pytest.approx(-0.498)
    # hovering at the fence with no outward speed: no safety trip (only the fence would fail it)
    assert min(SV.safety_margins(_xv([2.5, 3.0, 1.5], [0, 0, 0])).values()) > 0
    s = SV.Supervisor()
    assert s.check(0.0, "takeoff", _xv([0, 0, 0.1], [0, 0, 0.5]), True, 0.0, 0.0) == "ok"   # floor rule not in take-off


def test_net_contact():
    assert SV.net_contact([3.5 - 0.37, 0, 1.5]) == ["east"] and SV.net_contact([3.5 - 0.39, 0, 1.5]) == []
    assert SV.net_contact([0, -4.0 + 0.3, 1.5]) == ["south"] and SV.net_contact([0, 0, 4.7]) == ["ceiling"]
    assert SV.net_contact([0, 0, 0.2]) == []                         # the floor is not a net
