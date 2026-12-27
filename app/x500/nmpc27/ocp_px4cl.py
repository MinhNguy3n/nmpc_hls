"""NMPC 2027 (plan Task 3): acados OCP on the PX4CL solver form, with PX4's tilt saturation treated two ways.

  variant A: a smoothed saturation of a_cmd in the dynamics (+ the soft |v_xy| envelope);
  variant B: no saturation in the dynamics; |a_cmd,xy| <= a_sat, the a_cmd,z box and |v_xy| <= v_valid as soft
             path constraints.

Everything frozen comes from the pre-registered plan (nmpc_sqp_rti/input/ideas/nmpc2027-sqp-rti-px4cl-plan.md,
"Frozen parameters") and its deviations log; the cost is weights.json (W8 -> W8m, with sources).

State (15) = [p (3), v (3), a (3), p_sp (3), u_prev (3)]: the 12 PX4CL solver-form states (px4cl_model.py; a_z is
held at 0, v_z' = a_cmd,z) plus the previous input, for the PSO's hard rate bound (u_prev_0 = the applied command).
Input (3) = the velocity setpoint, normalized (+-100 = the x500_est_h0 v_sp box). One stage = 50 ms = 4 RK4
substeps, as a discrete map (integrator DISCRETE), so the frozen integration is exactly what acados differentiates.

Usage:  . app/x500/nmpc27/env.sh;  $ACADOS_PY app/x500/nmpc27/ocp_px4cl.py --variant B --mode rti --weights W8m
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import casadi as ca
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))           # app/x500: px4cl_model
import px4cl_model as M                         # noqa: E402

# ---------------------------------------------------------------- frozen parameters (plan, "Frozen parameters")
POINT = "x500_est_h0_sat9"                     # x500_est_h0 with a_xy_max = a_sat (params/px4cl_points)
G = 9.81
TILT_DEG = 9.0                                  # PX4 MPC_TILTMAX_AIR in every new run
TS = 0.05                                       # s, one stage = one node tick
N = 25                                          # stages (1.25 s horizon)
N_SUB = 4                                       # RK4 substeps per stage (h = 12.5 ms)
EPS = 0.05                                      # m/s^2, smax / smin smoothing (variant A)
EPS_N = 1e-3                                    # m/s^2, smoothed norm |a|_eps (variant A; finite Jacobian at hover)
SLACK_L1 = 1e3                                  # linear slack penalty (normalized constraints)
SLACK_L2 = 1e2                                  # quadratic slack penalty
COND_N = 5                                      # HPIPM partial condensing horizon
LM_C = 0.0                                      # acados levenberg_marquardt: none in any arm (registered form; the
                                                # 2026-12-25 regularisation 1.525e-5 is withdrawn, deviation
                                                # 2026-12-26: it biased the one-iteration RTI). Kept as a parameter
CONV_TOL = 1e-6                                 # converged arm: KKT residuals
CONV_MAX_ITER = 100
NX12, NX, NU = 12, 15, 3
VARIANTS = ("A", "B")
MODES = ("rti", "conv")
GEN_DIR = HERE / "c_generated"
WEIGHTS_FILE = HERE / "weights.json"

_D = M.load_point(POINT)
A_SAT = float(_D["a_xy_max"])                   # 1.554 m/s^2 = g tan 9 deg
if A_SAT != G * math.tan(math.radians(TILT_DEG)):
    raise ValueError(f"{POINT}: a_xy_max {A_SAT!r} is not g tan 9 deg")
GAINS = _D["gains"]
U_SCALE = np.array([_D["v_xy_box"], _D["v_xy_box"], _D["v_z_box"]], float) / 100.0   # m/s per normalized unit
TAU_XY = float(_D["tau_xy"])
A_Z_UP, A_Z_DN = float(_D["a_z_up"]), float(_D["a_z_dn"])
V_VALID_XY = float(_D["v_valid_xy"])
U_MAX = 100.0


def plant_params() -> M.Params:
    """px4cl_model's solver-form Params of the point (a_xy_max = a_sat): the reference implementation."""
    return M.point_params(_D)


# ---------------------------------------------------------------- smooth primitives
def smax(x, y, eps):
    return 0.5 * (x + y + ca.sqrt((x - y) ** 2 + eps ** 2))


def smin(x, y, eps):
    return 0.5 * (x + y - ca.sqrt((x - y) ** 2 + eps ** 2))


def accel_raw(x, u_norm):
    """a_cmd before any saturation, PX4CL solver form (a_z = 0): Kv (u + Kp (p_sp - p) - v) - Kd a."""
    kp = ca.vertcat(GAINS["Kp_xy"], GAINS["Kp_xy"], GAINS["Kp_z"])
    kv = ca.vertcat(GAINS["Kv_xy"], GAINS["Kv_xy"], GAINS["Kv_z"])
    kd = ca.vertcat(GAINS["Kd_xy"], GAINS["Kd_xy"], GAINS["Kd_z"])
    p, v, a, psp = x[0:3], x[3:6], x[6:9], x[9:12]
    u = u_norm * ca.DM(U_SCALE)
    a_used = ca.vertcat(a[0], a[1], 0)
    return kv * (u + kp * (psp - p) - v) - kd * a_used


def sat_scale(a_xy, eps=EPS, eps_n=EPS_N):
    """Variant A's horizontal divisor s = smax(a_sat, |a_xy|_eps); a_xy is scaled by a_sat / s."""
    n = ca.sqrt(a_xy[0] ** 2 + a_xy[1] ** 2 + eps_n ** 2)
    return smax(A_SAT, n, eps)


def accel_applied(x, u_norm, variant: str, eps=EPS, eps_n=EPS_N):
    """The acceleration command the dynamics use: smoothed saturation (A) or none (B)."""
    a_cmd = accel_raw(x, u_norm)
    if variant == "B":
        return a_cmd
    if variant != "A":
        raise ValueError(f"variant {variant!r}")
    s = sat_scale(a_cmd[0:2], eps, eps_n)
    a_z = smin(A_Z_UP, smax(-A_Z_DN, a_cmd[2], eps), eps)
    return ca.vertcat(a_cmd[0] * A_SAT / s, a_cmd[1] * A_SAT / s, a_z)


def xdot12(x, u_norm, variant: str, eps=EPS, eps_n=EPS_N):
    """Continuous 12-state solver-form dynamics (as px4cl_model.derivative_solver, with the variant's saturation)."""
    ac = accel_applied(x, u_norm, variant, eps, eps_n)
    v, a = x[3:6], x[6:9]
    return ca.vertcat(v, a[0], a[1], ac[2], (ac[0] - a[0]) / TAU_XY, (ac[1] - a[1]) / TAU_XY, 0, u_norm * ca.DM(U_SCALE))


def f_cont(variant: str, eps=EPS, eps_n=EPS_N) -> ca.Function:
    x, u = ca.SX.sym("x", NX12), ca.SX.sym("u", NU)
    return ca.Function(f"f_{variant}", [x, u], [xdot12(x, u, variant, eps, eps_n)], ["x", "u"], ["xdot"])


def stage_expr(x15, u, variant: str, eps=EPS, eps_n=EPS_N):
    """One 50 ms stage: N_SUB RK4 substeps of the 12-state part; u_prev+ = u."""
    h = TS / N_SUB
    x = x15[0:NX12]
    for _ in range(N_SUB):
        k1 = xdot12(x, u, variant, eps, eps_n)
        k2 = xdot12(x + h / 2 * k1, u, variant, eps, eps_n)
        k3 = xdot12(x + h / 2 * k2, u, variant, eps, eps_n)
        k4 = xdot12(x + h * k3, u, variant, eps, eps_n)
        x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return ca.vertcat(x, u)


def stage_map(variant: str, eps=EPS, eps_n=EPS_N) -> ca.Function:
    x, u = ca.SX.sym("x", NX), ca.SX.sym("u", NU)
    return ca.Function(f"F_{variant}", [x, u], [stage_expr(x, u, variant, eps, eps_n)], ["x", "u"], ["x_next"])


# ---------------------------------------------------------------- path constraints (normalized: bounds +-1)
_AZ_MID = 0.5 * (A_Z_UP - A_Z_DN)
_AZ_HALF = 0.5 * (A_Z_UP + A_Z_DN)


def h_acc(x, u):
    """[|a_cmd,xy|^2 / a_sat^2 <= 1, (a_cmd,z - mid) / half in [-1, 1]] (variant B)."""
    a = accel_raw(x, u)
    return ca.vertcat((a[0] ** 2 + a[1] ** 2) / A_SAT ** 2, (a[2] - _AZ_MID) / _AZ_HALF)


def h_vel(x):
    """|v_xy|^2 / v_valid^2 <= 1 (both variants)."""
    return (x[3] ** 2 + x[4] ** 2) / V_VALID_XY ** 2


H_ACC_BOUNDS = (np.array([-1.0, -1.0]), np.array([1.0, 1.0]))    # |.|^2 >= -1 never binds
H_VEL_BOUNDS = (np.array([-1.0]), np.array([1.0]))


def constraint_sets(variant: str):
    """(expr, lh, uh) for the initial node, the intermediate nodes and the terminal node, as symbolic functions of
    (x, u). "Stages 1..25": a_cmd on the 25 stages k = 0..24 (it needs u_k); v_xy on the nodes 1..25 (v_0 is fixed)."""
    x, u = ca.SX.sym("x", NX), ca.SX.sym("u", NU)
    ha, hv = h_acc(x, u), h_vel(x)
    if variant == "B":
        init = (ha, *H_ACC_BOUNDS)
        mid = (ca.vertcat(ha, hv), np.r_[H_ACC_BOUNDS[0], H_VEL_BOUNDS[0]], np.r_[H_ACC_BOUNDS[1], H_VEL_BOUNDS[1]])
    elif variant == "A":
        init = None
        mid = (hv, *H_VEL_BOUNDS)
    else:
        raise ValueError(f"variant {variant!r}")
    term = (hv, *H_VEL_BOUNDS)
    return x, u, init, mid, term


# ---------------------------------------------------------------- weights
def load_weights(name: str) -> dict:
    d = json.loads(WEIGHTS_FILE.read_text())
    w = dict(d["sets"][name])
    w["R_reg"] = float(d["R_reg"])
    return w


def solver_name(variant: str, mode: str, weights: str) -> str:
    return f"px4cl_{variant}_{mode}_{weights.replace('-', '_')}"


# ---------------------------------------------------------------- OCP
def build_ocp(variant: str = "B", mode: str = "rti", weights: str = "W8m", hessian: str = "GAUSS_NEWTON",
              name: str | None = None, lm: float | None = None):
    """The OCP. hessian = "EXACT" exists only for test (d)'s converged reference of variant A (not a study arm).
    name: the generated solver's name (default: variant, mode and weights); the node's solvers use node_name()."""
    from acados_template import AcadosModel, AcadosOcp

    if variant not in VARIANTS or mode not in MODES:
        raise ValueError(f"variant {variant!r}, mode {mode!r}")
    w = load_weights(weights)
    if lm is None:                              # the study's setting: no regularisation in any arm
        lm = LM_C
    if name is None:
        name = (solver_name(variant, mode, weights) + ("" if hessian == "GAUSS_NEWTON" else "_exact")
                + ("_lm" if lm > 0 else ""))     # a regularised solver is never a study arm

    model = AcadosModel()
    model.name = name
    x, u = ca.SX.sym("x", NX), ca.SX.sym("u", NU)
    model.x, model.u = x, u
    model.disc_dyn_expr = stage_expr(x, u, variant)

    ocp = AcadosOcp()
    ocp.name = name                             # a stable C prefix (acados otherwise appends a hash)
    ocp.model = model
    so = ocp.solver_options
    so.N_horizon = N
    so.tf = N * TS

    # cost: LINEAR_LS, y = [p; u] on nodes 0..N-1 (position weight 0 on the fixed node 0), y_e = p_N
    Vx = np.zeros((6, NX)); Vx[0:3, 0:3] = np.eye(3)
    Vu = np.zeros((6, NU)); Vu[3:6, 0:3] = np.eye(3)
    r = np.asarray(w["R"], float) + w["R_reg"]
    ocp.cost.cost_type_0 = ocp.cost.cost_type = "LINEAR_LS"
    ocp.cost.Vx_0, ocp.cost.Vu_0 = Vx, Vu
    ocp.cost.W_0 = np.diag(np.r_[0.0, 0.0, 0.0, r])
    ocp.cost.yref_0 = np.zeros(6)
    ocp.cost.Vx, ocp.cost.Vu = Vx, Vu
    ocp.cost.W = np.diag(np.r_[np.asarray(w["Q"], float), r])
    ocp.cost.yref = np.zeros(6)
    ocp.cost.cost_type_e = "LINEAR_LS"
    ocp.cost.Vx_e = Vx[0:3, :]
    ocp.cost.W_e = np.diag(np.asarray(w["Qf"], float))
    ocp.cost.yref_e = np.zeros(3)
    so.cost_scaling = np.ones(N + 1)            # the PSO sums stage costs without a time-step factor

    # hard: x_0; input box; rate bound on u_k - u_prev_k (k = 0..N-1)
    c = ocp.constraints
    c.x0 = np.zeros(NX)
    c.lbu, c.ubu, c.idxbu = -U_MAX * np.ones(NU), U_MAX * np.ones(NU), np.arange(NU)
    du = np.asarray(w["du_max"], float)
    C = np.zeros((NU, NX)); C[:, NX12:NX] = -np.eye(NU)
    c.C, c.D, c.lg, c.ug = C, np.eye(NU), -du, du

    # soft path constraints (normalized), slack penalties L1 1e3, L2 1e2
    xs, us, init, mid, term = constraint_sets(variant)
    sub = lambda e: ca.substitute(e, ca.vertcat(xs, us), ca.vertcat(x, u))   # noqa: E731
    sub_e = lambda e: ca.substitute(e, xs, x)                                # noqa: E731

    def soften(n, suffix):
        setattr(c, f"idxsh{suffix}", np.arange(n))
        for k, v in (("zl", SLACK_L1), ("zu", SLACK_L1), ("Zl", SLACK_L2), ("Zu", SLACK_L2)):
            setattr(ocp.cost, f"{k}{suffix}", v * np.ones(n))

    if init is not None:
        model.con_h_expr_0 = sub(init[0])
        c.lh_0, c.uh_0 = init[1], init[2]
        soften(init[0].shape[0], "_0")
    model.con_h_expr = sub(mid[0])
    c.lh, c.uh = mid[1], mid[2]
    soften(mid[0].shape[0], "")
    model.con_h_expr_e = sub_e(term[0])
    c.lh_e, c.uh_e = term[1], term[2]
    soften(term[0].shape[0], "_e")

    so.integrator_type = "DISCRETE"
    so.hessian_approx = hessian
    if hessian == "EXACT":
        so.regularize_method = "PROJECT"
    so.qp_solver = "PARTIAL_CONDENSING_HPIPM"
    so.qp_solver_cond_N = COND_N
    so.hpipm_mode = "BALANCE"
    so.levenberg_marquardt = lm
    so.print_level = 0
    if mode == "rti":
        so.nlp_solver_type = "SQP_RTI"
    else:
        so.nlp_solver_type = "SQP"
        so.globalization = "MERIT_BACKTRACKING"
        so.nlp_solver_max_iter = CONV_MAX_ITER
        so.nlp_solver_tol_stat = so.nlp_solver_tol_eq = so.nlp_solver_tol_ineq = so.nlp_solver_tol_comp = CONV_TOL
    ocp.code_export_directory = str(GEN_DIR / name)
    return ocp


def make_solver(variant: str = "B", mode: str = "rti", weights: str = "W8m", build: bool = True,
                hessian: str = "GAUSS_NEWTON", name: str | None = None, lm: float | None = None):
    from acados_template import AcadosOcpSolver

    ocp = build_ocp(variant, mode, weights, hessian, name, lm)
    GEN_DIR.mkdir(exist_ok=True)
    # the json is written into the code export directory (acados ignores a json path)
    return AcadosOcpSolver(ocp, json_file=f"{ocp.model.name}.json", build=build, generate=build, verbose=False)


# ---------------------------------------------------------------- the node's solvers (plan Task 4)
# The C++ node links three generated solvers, named without the weight set: the weights are set at runtime (cost "W"
# per node) from nmpc27_gen.hpp, which export_node() writes from weights.json, so one build serves every set.
NODE_SOLVERS = (("A", "rti"), ("B", "rti"), ("B", "conv"))
NODE_CODEGEN_WEIGHTS = "W8m-rhalf"             # only the generated default; the node always sets its weights


def node_name(variant: str, mode: str) -> str:
    return f"px4cl_{variant}_{mode}"


def weight_diagonals(name: str) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(W_0, W, W_e) diagonals of a weight set, exactly as build_ocp forms them."""
    w = load_weights(name)
    r = np.asarray(w["R"], float) + w["R_reg"]
    return np.r_[0.0, 0.0, 0.0, r], np.r_[np.asarray(w["Q"], float), r], np.asarray(w["Qf"], float)


def slack_layout(variant: str) -> dict:
    """Index of each soft constraint in the stage's slack vector (-1: absent), per node class."""
    if variant == "B":
        return dict(ns0=2, ns=3, nse=1, acc0=0, az0=1, acc=0, az=1, v=2, ve=0)
    return dict(ns0=0, ns=1, nse=1, acc0=-1, az0=-1, acc=-1, az=-1, v=0, ve=0)


def make_node_solver(variant: str, mode: str, build: bool = False):
    return make_solver(variant, mode, NODE_CODEGEN_WEIGHTS, build=build, name=node_name(variant, mode))


def _c(x) -> str:
    return repr(float(x))


def export_node() -> Path:
    """Generate and build the node's three solvers and write c_generated/nmpc27_gen.hpp."""
    d = json.loads(WEIGHTS_FILE.read_text())
    du = {tuple(v["du_max"]) for v in d["sets"].values()}
    if len(du) != 1:
        raise ValueError("du_max differs between weight sets: it is generated into the solver, not set at runtime")
    for variant, mode in NODE_SOLVERS:
        make_node_solver(variant, mode, build=True)
    lines = ["// Generated by app/x500/nmpc27/ocp_px4cl.py export_node() from weights.json and the frozen constants.",
             "// Do not edit: regenerate (and rebuild the node) instead.", "#pragma once", "", "namespace nmpc27 {",
             f"constexpr int NX = {NX}, NU = {NU}, N = {N}, NY = 6, NY_E = 3;",
             f"constexpr double A_SAT = {_c(A_SAT)};",
             f"constexpr double U_MAX = {_c(U_MAX)};",
             f"constexpr double U_SCALE[3] = {{{', '.join(_c(v) for v in U_SCALE)}}};",
             f"constexpr double DU_MAX[3] = {{{', '.join(_c(v) for v in next(iter(du)))}}};",
             f"constexpr double KP_XY = {_c(GAINS['Kp_xy'])}, KV_XY = {_c(GAINS['Kv_xy'])}, KD_XY = {_c(GAINS['Kd_xy'])};",
             "struct WeightSet {", "  const char* name;", "  double W0[6], W[6], WE[3];", "};",
             "constexpr WeightSet WEIGHTS[] = {"]
    for name in d["sets"]:
        w0, w, we = weight_diagonals(name)
        lines.append(f'    {{"{name}", {{{", ".join(map(_c, w0))}}}, {{{", ".join(map(_c, w))}}}, '
                     f'{{{", ".join(map(_c, we))}}}}},')
    lines += ["};", f"constexpr int N_WEIGHTS = {len(d['sets'])};",
              "// slack vector layout per node class (-1: absent): ns at node 0, 1..N-1, N; index of each soft constraint",
              "struct SlackLayout {", "  int ns0, ns, nse, acc0, az0, acc, az, v, ve;", "};"]
    for v in VARIANTS:
        sl = slack_layout(v)
        lines.append(f"constexpr SlackLayout SLACKS_{v} = {{{', '.join(str(sl[k]) for k in ('ns0', 'ns', 'nse', 'acc0', 'az0', 'acc', 'az', 'v', 've'))}}};")
    lines += ["}  // namespace nmpc27", ""]
    out = GEN_DIR / "nmpc27_gen.hpp"
    out.write_text("\n".join(lines))
    return out


# ---------------------------------------------------------------- references (frozen)
R1 = dict(radius=2.0, height=1.5, period=20.0)
R3 = dict(radius=0.43, height=1.5, speed=0.75)


def circle_ref(t, radius, height, omega, centre=(0.0, 0.0)):
    """Position on a circle starting at (centre + (radius, 0)) at t = 0, counter-clockwise."""
    t = np.asarray(t, float)
    return np.stack([centre[0] + radius * np.cos(omega * t), centre[1] + radius * np.sin(omega * t),
                     np.full_like(t, height)], axis=-1)


def set_reference(solver, p_ref):
    """p_ref: (N+1, 3) positions for the nodes 0..N (node 0's position weight is 0)."""
    for k in range(N):
        solver.set(k, "yref", np.r_[p_ref[k], 0.0, 0.0, 0.0])
    solver.set(N, "yref", p_ref[N])


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--variant", choices=VARIANTS, default="B")
    ap.add_argument("--mode", choices=MODES, default="rti")
    ap.add_argument("--weights", default="W8m")
    ap.add_argument("--export-node", action="store_true", help="the node's three solvers + c_generated/nmpc27_gen.hpp")
    a = ap.parse_args()
    if a.export_node:
        print(f"wrote {export_node()}")
        return
    make_solver(a.variant, a.mode, a.weights)
    print(f"generated and built {GEN_DIR / solver_name(a.variant, a.mode, a.weights)}")


if __name__ == "__main__":
    main()
