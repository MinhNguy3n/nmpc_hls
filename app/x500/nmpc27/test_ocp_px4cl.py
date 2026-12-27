"""Tests for ocp_px4cl.py: NMPC 2027 plan Task 3, tests (a)-(h).

Run (offline only, never during a Gazebo run; builds 4 solvers into c_generated/):
    . app/x500/nmpc27/env.sh
    systemd-run --user --scope -p MemoryMax=3G $ACADOS_PY -m pytest -q app/x500/nmpc27/test_ocp_px4cl.py
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import casadi as ca
import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import ocp_px4cl as O          # noqa: E402
import px4cl_model as M        # noqa: E402

M.use_point(O.POINT)           # px4cl_model's U_SCALE for the point (derivative_solver reads it)
P_SAT = O.plant_params()       # the reference model with a_xy_max = a_sat
KPV = O.GAINS["Kp_xy"] * O.GAINS["Kv_xy"]


def a_raw(x, u):
    return np.asarray(O.accel_raw(ca.DM(x), ca.DM(u))).ravel()


def inactive_samples(n, seed=2027):
    """States and inputs with the saturations clearly inactive (|a_cmd,xy| < 0.8 a_sat, a_cmd,z inside 80 %)."""
    rng = np.random.default_rng(seed)
    out = []
    while len(out) < n:
        x = np.zeros(O.NX12)
        x[0:3] = rng.uniform(-1, 1, 3)
        x[3:6] = rng.uniform(-0.3, 0.3, 3)
        x[6:8] = rng.uniform(-0.3, 0.3, 2)
        x[9:12] = x[0:3] + rng.uniform(-0.1, 0.1, 3)
        u = rng.uniform(-50, 50, 3)
        a = a_raw(x, u)
        if math.hypot(a[0], a[1]) < 0.8 * O.A_SAT and -0.8 * O.A_Z_DN < a[2] < 0.8 * O.A_Z_UP:
            out.append((x, u))
    return out


def hover15(p=(0.0, 0.0, 1.5)):
    x = np.zeros(O.NX)
    x[0:3] = p
    x[9:12] = p
    return x


def plant_step(x12, u_norm, sub=10):
    """The PX4CL solver form with the exact (non-smooth) saturation at a_sat, RK4 at 5 ms."""
    h = O.TS / sub
    f = lambda z: M.derivative_solver(z, u_norm, P_SAT)  # noqa: E731
    for _ in range(sub):
        k1 = f(x12)
        k2 = f(x12 + h / 2 * k1)
        k3 = f(x12 + h / 2 * k2)
        k4 = f(x12 + h * k3)
        x12 = x12 + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return x12


def r3_ref(t0):
    r, v = O.R3["radius"], O.R3["speed"]
    return O.circle_ref(t0 + np.arange(O.N + 1) * O.TS, r, O.R3["height"], v / r)


def r3_start():
    return hover15((O.R3["radius"], 0.0, O.R3["height"]))


@pytest.fixture(scope="module")
def solver():
    """solver(variant, mode, weights="W8m", hessian="GAUSS_NEWTON", fresh=False): built once per module; fresh=True
    returns a separate instance of the same generated solver (so option changes do not leak between tests)."""
    cache = {}

    def get(variant, mode, weights="W8m", hessian="GAUSS_NEWTON", fresh=False, lm=None):
        key = (variant, mode, weights, hessian, lm)
        if key not in cache:
            cache[key] = O.make_solver(variant, mode, weights, hessian=hessian, lm=lm)
        if fresh:
            return O.make_solver(variant, mode, weights, build=False, hessian=hessian, lm=lm)
        return cache[key]
    return get


def r1_ref(t0):
    return O.circle_ref(t0 + np.arange(O.N + 1) * O.TS, O.R1["radius"], O.R1["height"], 2 * math.pi / O.R1["period"])


def r1_start():
    return hover15((O.R1["radius"], 0.0, O.R1["height"]))


def r1_on_circle():
    """On R1 at t = 0 at the reference speed, with the steady centripetal acceleration (no entry transient)."""
    om = 2 * math.pi / O.R1["period"]
    x = r1_start()
    x[4] = om * O.R1["radius"]
    x[6] = -om * om * O.R1["radius"]
    return x


# ---------------------------------------------------------------- (a)
@pytest.mark.parametrize("variant", O.VARIANTS)
def test_a_dynamics_equal_reference_when_unsaturated(variant):
    """(a) Saturation inactive: the CasADi dynamics equal px4cl_model.derivative_solver to 1e-9. Variant A is
    evaluated with its smoothing switched off (eps = eps_n = 0: smax = max exactly); the frozen-eps smoothing error
    is bounded separately below."""
    f = O.f_cont(variant, eps=0.0, eps_n=0.0) if variant == "A" else O.f_cont("B")
    for x, u in inactive_samples(300):
        np.testing.assert_allclose(np.asarray(f(x, u)).ravel(), M.derivative_solver(x, u, P_SAT), rtol=0, atol=1e-9)


def test_a_frozen_smoothing_error_is_small():
    """With the frozen eps = 0.05, eps_n = 1e-3, variant A departs from the exact clamp by O(eps^2) when inactive."""
    f = O.f_cont("A")
    worst = max(np.abs(np.asarray(f(x, u)).ravel() - M.derivative_solver(x, u, P_SAT)).max()
                for x, u in inactive_samples(300))
    print(f"\nvariant A, frozen eps: max |xdot - xdot_ref| = {worst:.2e} (|a_cmd,xy| < 0.8 a_sat)")
    assert worst < 2e-2


# ---------------------------------------------------------------- (b)
@pytest.mark.parametrize("direction", [(1.0, 0.0), (0.6, -0.8)])
def test_b_smax_matches_formula(direction):
    """(b) Variant A's smax at |a| = 0 and at 3 a_sat equals the frozen formula."""
    a = ca.SX.sym("a", 2)
    fs = ca.Function("s", [a], [O.sat_scale(a)])
    for n in (0.0, 3 * O.A_SAT):
        av = n * np.asarray(direction)
        ne = math.sqrt(n * n + O.EPS_N ** 2)
        expect = 0.5 * (O.A_SAT + ne + math.sqrt((O.A_SAT - ne) ** 2 + O.EPS ** 2))
        assert abs(float(fs(av)) - expect) < 1e-12
    # at 3 a_sat the applied horizontal command sits at a_sat (to O(eps^2))
    x = np.zeros(O.NX12)
    x[9] = 3 * O.A_SAT / KPV * direction[0]
    x[10] = 3 * O.A_SAT / KPV * direction[1]
    ac = np.asarray(O.accel_applied(ca.DM(x), ca.DM.zeros(3), "A")).ravel()
    assert abs(math.hypot(ac[0], ac[1]) - O.A_SAT) < 1e-3


# ---------------------------------------------------------------- (c)
def test_c_variant_b_residuals_nonpositive_on_feasible_rollout():
    """(c) On a feasible rollout, every variant B constraint residual (soft h, hard rate and box) is <= 0. The rollout
    is hand-made (not solver output): the test checks the constraint expressions and bounds, not the solver."""
    F = O.stage_map("B")
    xs, us, init, mid, term = O.constraint_sets("B")
    f0 = ca.Function("h0", [xs, us], [init[0]])
    fm = ca.Function("h", [xs, us], [mid[0]])
    fe = ca.Function("he", [xs], [term[0]])
    du = np.asarray(O.load_weights("W8m")["du_max"])
    x = hover15()
    useq = [np.array([10.0, -10.0, 5.0]) * min(1.0, (k + 1) / 2) for k in range(O.N)]
    worst = -np.inf
    for k, u in enumerate(useq):
        fun, lo, hi = (f0, init[1], init[2]) if k == 0 else (fm, mid[1], mid[2])
        h = np.asarray(fun(x, u)).ravel()
        worst = max(worst, (h - hi).max(), (lo - h).max())
        worst = max(worst, (np.abs(u - x[12:15]) - du).max(), (np.abs(u) - O.U_MAX).max())
        x = np.asarray(F(x, u)).ravel()
    h = np.asarray(fe(x)).ravel()
    worst = max(worst, (h - term[2]).max(), (term[1] - h).max())
    assert worst <= 0.0


# ---------------------------------------------------------------- (d)
FIELDS = ("x", "u", "pi", "lam", "sl", "su")
TIGHT = (("tol_stat", 1e-10), ("tol_eq", 1e-10), ("tol_ineq", 1e-10), ("tol_comp", 1e-10))
QP_TIGHT = (("qp_tol_stat", 1e-12), ("qp_tol_eq", 1e-12), ("qp_tol_ineq", 1e-12), ("qp_tol_comp", 1e-12))
X_PHYS = np.r_[np.ones(O.NX12), O.U_SCALE]       # u_prev in m/s; x[0:12] already in SI


REFS = {"R1": (r1_start, r1_ref), "R1-on": (r1_on_circle, r1_ref), "R3": (r3_start, r3_ref)}
# (variant, reference, weights), registered form: no solver regularisation in any arm (deviation 2026-12-26 withdraws
# the 2026-12-25 regularisation). B on R1 and R3 for every candidate; A on R1 at speed with W8m and A on R3 with W8m-r2
# (the Task 3 cases). A on R3 with W8m is not a pass/fail case: with R = 0 and the smoothed saturation active, A's
# optimal inputs are not unique, so it has no converged reference; it is recorded as a finding (test_d_finding_...).
D_CASES = ([("B", r, w) for r in ("R1", "R3") for w in ("W8m", "W8m-rhalf", "W8m-r2")]
           + [("A", "R1-on", "W8m"), ("A", "R3", "W8m-r2")])
FINDING_CASE = ("A", "R3", "W8m")
N_SOLVES = 20                      # chained solves of 100 iterations each (2000), as in Task 3


def _start_conv(variant, refname, weights, hessian, solver):
    start, ref = REFS[refname]
    s = solver(variant, "conv", weights, hessian, fresh=True)
    s.set(0, "lbx", start())
    s.set(0, "ubx", start())
    O.set_reference(s, ref(0.0))
    for k, v in TIGHT + QP_TIGHT:
        s.options_set(k, v)
    return s


def converged_reference(variant, refname, weights, solver):
    """A converged solution from hover (KKT residuals <= 1e-10, as in Task 3): the study's converged-arm
    settings (GN, merit line search, no regularisation); if GN-SQP does not converge, an exact-Hessian SQP built for
    this test only. Up to 20 chained solves of 100 iterations (2000)."""
    status = -1
    for hessian in ("GAUSS_NEWTON", "EXACT"):
        s = _start_conv(variant, refname, weights, hessian, solver)
        for _ in range(N_SOLVES):            # chained solves continue from the last iterate (max_iter 100 each)
            status = s.solve()
            if status == 0:
                return s, hessian
    raise AssertionError(f"{variant} {refname} {weights}: no converged reference (status {status})")


def rti_step_from(conv, variant, refname, weights, solver):
    """One RTI step (QP to 1e-12) warm-started on conv's iterate: max change of states (SI) and setpoints (m/s)."""
    rti = solver(variant, "rti", weights, fresh=True)
    start, ref = REFS[refname]
    rti.set(0, "lbx", start())
    rti.set(0, "ubx", start())
    O.set_reference(rti, ref(0.0))
    for k, v in QP_TIGHT:
        rti.options_set(k, v)
    sol = {(f, k): conv.get(k, f) for f in FIELDS for k in range(O.N + 1) if not (f in ("u", "pi") and k == O.N)}
    for (f, k), v in sol.items():
        rti.set(k, f, v)
    status = rti.solve()
    dx = max(np.abs((rti.get(k, "x") - sol[("x", k)]) * X_PHYS).max() for k in range(O.N + 1))
    du = max(np.abs((rti.get(k, "u") - sol[("u", k)]) * O.U_SCALE).max() for k in range(O.N))
    return status, float(dx), float(du)


@pytest.mark.parametrize("variant,refname,weights", D_CASES)
def test_d_rti_on_converged_solution_is_stationary(variant, refname, weights, solver):
    """(d) An RTI warm-started on a converged solution changes it by < 1e-6 (states in SI, setpoints in m/s).
    The QP is solved to 1e-12 here so that the check measures the RTI fixed point, not the QP tolerance."""
    conv, hessian = converged_reference(variant, refname, weights, solver)
    status, dx, du = rti_step_from(conv, variant, refname, weights, solver)
    assert status == 0
    print(f"\n{variant} {refname} {weights} (reference: {hessian} SQP): RTI step on the converged solution: "
          f"|dx| {dx:.1e}, |du| {du:.1e} m/s")
    assert dx < 1e-6 and du < 1e-6


def test_d_finding_variant_a_r3_w8m_not_unique(solver):
    """Finding, not a pass/fail check (deviation 2026-12-26): A on R3 with W8m (R = 0), saturation active. The
    reference solve (GN, then exact Hessian; 2000 iterations each) is run and recorded: status, iterations, the KKT
    residuals reached, and one RTI step from its last iterate. Written to results/finding_d_A_R3_W8m.json."""
    import json
    variant, refname, weights = FINDING_CASE
    rec = {"case": list(FINDING_CASE), "regularisation": O.LM_C, "tol_kkt": 1e-10,
           "max_iter_per_attempt": 100 * N_SOLVES, "attempts": []}
    for hessian in ("GAUSS_NEWTON", "EXACT"):
        s = _start_conv(variant, refname, weights, hessian, solver)
        iters, status = 0, -1
        for _ in range(N_SOLVES):
            status = s.solve()
            iters += int(s.get_stats("sqp_iter"))
            if status == 0:
                break
        res = [float(r) for r in np.atleast_1d(s.get_residuals())]
        st, dx, du = rti_step_from(s, variant, refname, weights, solver)
        rec["attempts"].append({"hessian": hessian, "status": int(status), "iterations": iters,
                                "residuals_stat_eq_ineq_comp": res, "rti_status": int(st),
                                "rti_step_dx_si": dx, "rti_step_du_mps": du})
        print(f"\nFINDING {variant} {refname} {weights} ({hessian}): status {status} after {iters} it, residuals "
              f"{', '.join(f'{r:.1e}' for r in res)}; RTI step from the last iterate |dx| {dx:.1e}, |du| {du:.1e} m/s")
        assert all(math.isfinite(r) for r in res) and math.isfinite(dx) and math.isfinite(du)
    out = Path(__file__).resolve().parent / "results" / "finding_d_A_R3_W8m.json"
    out.parent.mkdir(exist_ok=True)
    out.write_text(json.dumps(rec, indent=1) + "\n")


# ---------------------------------------------------------------- (e)
P3_FACTOR, P3_FLOOR = 1.5, 0.05     # A-vs-B drift check (written 2026-12-25 as P3; kept without the regularisation,
                                    # deviation 2026-12-26): A's jitter <= max(1.5 x B's, B's + 0.05 m/s^2)


def sat_xy(a):
    """PX4's exact horizontal clamp at a_sat (what the plant's attitude loop gets)."""
    n = math.hypot(a[0], a[1])
    return np.asarray(a[:2]) * (min(1.0, O.A_SAT / n) if n > 0 else 1.0)


def ticks_on_plant(s, n=200):
    """n RTI ticks with the PX4CL plant on R3 from hover, warm start by shifting. Asserts P2 (NLP and QP status 0 on
    every tick); returns the realised stage-0 saturated horizontal commands (n x 2) and the final plant state."""
    for k in range(O.N + 1):                 # cold start
        s.set(k, "x", r3_start())
        if k < O.N:
            s.set(k, "u", np.zeros(O.NU))
    x12, u_prev = r3_start()[0:12], np.zeros(O.NU)
    cmds, errs = [], []
    for i in range(n):
        x0 = np.r_[x12, u_prev]
        if i > 0:                            # shift the previous solution by one stage
            xs = [s.get(k, "x") for k in range(O.N + 1)]
            us = [s.get(k, "u") for k in range(O.N)]
            for k in range(O.N):
                s.set(k, "x", xs[k + 1])
                s.set(k, "u", us[min(k + 1, O.N - 1)])
        s.set(0, "x", x0)
        s.set(0, "lbx", x0)
        s.set(0, "ubx", x0)
        ref = r3_ref(i * O.TS)
        O.set_reference(s, ref)
        status = s.solve()
        qp = np.atleast_1d(s.get_stats("qp_stat"))
        assert status == 0 and np.all(qp == 0), f"tick {i}: status {status}, qp {qp}"      # P2
        u = s.get(0, "u")
        cmds.append(sat_xy(a_raw(x12, u)))
        x12 = plant_step(x12, u)
        u_prev = u
        errs.append(np.linalg.norm(x12[0:3] - ref[1]))
    assert np.all(np.isfinite(x12))
    assert float(np.sqrt(np.mean(np.square(errs[100:])))) < 0.3    # sanity only (value not reported: R3 is H2's cell)
    return np.array(cmds)


@pytest.mark.parametrize("weights", ("W8m", "W8m-rhalf", "W8m-r2"))
def test_e_200_ticks_on_px4cl_plant_p2_p3(weights, solver):
    """(e) The PX4CL model (exact saturation at a_sat) as the plant: 200 RTI ticks on R3 from hover for B and A under
    the weight set, no solver regularisation (deviation 2026-12-26). P2: no NLP or QP failure on any tick (both variants). P3: A's
    flat-direction drift does not reach the plant: the tick-to-tick RMS change of the realised saturated stage-0
    command is <= max(1.5 x B's, B's + 0.05 m/s^2)."""
    jit = {}
    for variant in ("B", "A"):
        c = ticks_on_plant(solver(variant, "rti", weights, fresh=True))
        jit[variant] = float(np.sqrt(np.mean(np.sum(np.diff(c, axis=0) ** 2, axis=1))))
    bound = max(P3_FACTOR * jit["B"], jit["B"] + P3_FLOOR)
    print(f"\n{weights}: P2 ok (200 ticks, status 0, both variants); P3 jitter A {jit['A']:.4f}, B {jit['B']:.4f}, "
          f"bound {bound:.4f} m/s^2")
    assert jit["A"] <= bound


# ---------------------------------------------------------------- (f)
def test_f_variant_a_jacobian_finite_at_hover():
    """(f) The variant A dynamics Jacobian is finite at a_cmd = 0 (hover). Without eps_n it is not (why eps_n)."""
    x, u = hover15(), np.zeros(O.NU)
    assert np.allclose(a_raw(x[0:12], u), 0.0)
    for eps_n, finite in ((O.EPS_N, True), (0.0, False)):
        xs, us = ca.SX.sym("x", O.NX12), ca.SX.sym("u", O.NU)
        e = O.xdot12(xs, us, "A", O.EPS, eps_n)
        J = ca.Function("J", [xs, us], [ca.jacobian(e, ca.vertcat(xs, us))])
        assert np.all(np.isfinite(np.asarray(J(x[0:12], u)))) == finite
    F = O.stage_map("A")
    xs, us = ca.SX.sym("x", O.NX), ca.SX.sym("u", O.NU)
    J = ca.Function("JF", [xs, us], [ca.jacobian(F(xs, us), ca.vertcat(xs, us))])
    assert np.all(np.isfinite(np.asarray(J(x, u))))


# ---------------------------------------------------------------- (g)
def boundary_states():
    """States with |a_cmd,xy| = a_sat exactly (at rest, and moving with a lagged acceleration)."""
    x1 = hover15()
    x1[9] += O.A_SAT / KPV                                   # a_cmd = Kv Kp (p_sp - p) = (a_sat, 0)
    x2 = hover15()
    x2[3:5], x2[6:8] = (0.3, -0.2), (0.4, 0.5)
    u2 = np.array([20.0, -30.0, 0.0])
    a0 = a_raw(x2[0:12], u2)[0:2]
    d = np.array([0.6, 0.8])                                 # solve |a0 + Kv Kp e d| = a_sat for e > 0
    b, c = 2 * a0 @ d, a0 @ a0 - O.A_SAT ** 2
    e = (-b + math.sqrt(b * b - 4 * c)) / 2
    x2[9:11] += e / KPV * d
    return [(x1, np.zeros(O.NU)), (x2, u2)]


@pytest.mark.parametrize("variant", O.VARIANTS)
def test_g_stage_sensitivity_matches_finite_differences_on_boundary(variant):
    """(g) On the saturation boundary, the stage's forward sensitivity (4 RK4 substeps) matches central finite
    differences to 1e-4. The test is substantive for variant A (the smoothed saturation is in its dynamics); for B,
    whose dynamics carry no saturation term, it only checks the unsaturated stage map at the same states."""
    F = O.stage_map(variant)
    xs, us = ca.SX.sym("x", O.NX), ca.SX.sym("u", O.NU)
    J = ca.Function("J", [xs, us], [ca.jacobian(F(xs, us), ca.vertcat(xs, us))])
    for x, u in boundary_states():
        a = a_raw(x[0:12], u)
        assert abs(math.hypot(a[0], a[1]) - O.A_SAT) < 1e-12
        z = np.r_[x, u]
        Jad = np.asarray(J(x, u))
        Jfd = np.zeros_like(Jad)
        for i in range(z.size):
            h = 1e-6 * max(1.0, abs(z[i]))
            zp, zm = z.copy(), z.copy()
            zp[i] += h
            zm[i] -= h
            fp = np.asarray(F(zp[:O.NX], zp[O.NX:])).ravel()
            fm = np.asarray(F(zm[:O.NX], zm[O.NX:])).ravel()
            Jfd[:, i] = (fp - fm) / (2 * h)
        err = np.abs(Jad - Jfd).max()
        print(f"\nvariant {variant}: max |J_AD - J_FD| on the boundary = {err:.1e}")
        assert err < 1e-4


# ---------------------------------------------------------------- (h)
def test_h_variants_differ_only_in_the_saturation_term():
    """(h) Variant A carries the same soft v_xy constraint as B (expression, bounds, slack penalties); cost and hard
    constraints are identical; A has no a_cmd constraint. B's other soft rows (a_cmd,xy and the a_cmd,z box, on node 0
    and nodes 1..N-1) are the saturation treatment itself, the one intended difference."""
    A, B = O.build_ocp("A"), O.build_ocp("B")
    rng = np.random.default_rng(7)

    def fn(m, expr):
        return ca.Function("h", [m.x, m.u], [expr])
    hA, hB = fn(A.model, A.model.con_h_expr), fn(B.model, B.model.con_h_expr)
    heA = ca.Function("he", [A.model.x], [A.model.con_h_expr_e])
    heB = ca.Function("he", [B.model.x], [B.model.con_h_expr_e])
    assert A.model.con_h_expr.shape[0] == 1 and B.model.con_h_expr.shape[0] == 3
    for _ in range(50):
        x, u = rng.normal(size=O.NX), rng.uniform(-100, 100, O.NU)
        assert abs(float(hA(x, u)) - float(np.asarray(hB(x, u)).ravel()[2])) < 1e-14
        assert abs(float(heA(x)) - float(heB(x))) < 1e-14
    cA, cB = A.constraints, B.constraints
    assert cA.lh[0] == cB.lh[2] and cA.uh[0] == cB.uh[2] and np.array_equal(cA.lh_e, cB.lh_e)
    for k in ("zl", "zu", "Zl", "Zu"):
        assert getattr(A.cost, k)[0] == getattr(B.cost, k)[2]
        assert np.array_equal(getattr(A.cost, f"{k}_e"), getattr(B.cost, f"{k}_e"))
    for k in ("W_0", "W", "W_e", "Vx", "Vu", "Vx_e"):
        assert np.array_equal(getattr(A.cost, k), getattr(B.cost, k))
    for k in ("lbu", "ubu", "C", "D", "lg", "ug", "x0"):
        assert np.array_equal(getattr(cA, k), getattr(cB, k))
    h0 = A.model.con_h_expr_0
    assert h0 is None or (hasattr(h0, "shape") and h0.shape[0] == 0) or (isinstance(h0, list) and not h0)
