"""H0 (2026-12-04): PX4CL model points, the header patch, the excite_hi profile and the speed check (offline)."""

from __future__ import annotations

import json
import re
import subprocess
from pathlib import Path
import sys

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "sitl"))
import build_px4cl as BP  # noqa: E402
import ident_px4cl as ID  # noqa: E402
import planner_cl as PC  # noqa: E402
import px4cl_model as M  # noqa: E402


@pytest.fixture(autouse=True)
def restore_point():
    yield
    PC.use_point("mockup_s5a")


def header_text() -> str:
    return (BP.SRC / "include/models/hls_px4cl.hpp").read_bytes().decode()


def test_mockup_point_reproduces_the_header_byte_for_byte():
    t = header_text()
    assert BP.patch_header(t, M.load_point("mockup_s5a")) == t


def test_mockup_point_reproduces_the_s5b_solver_form():
    u0, s0 = M.U_SCALE.copy(), M.SOLVER
    d = M.use_point("mockup_s5a")
    assert np.array_equal(M.U_SCALE, u0) and M.SOLVER == s0 and M.POINT == "mockup_s5a"
    assert (PC.V_VALID_XY, PC.V_VALID_Z) == (0.63, 0.2) and d["tau_xy"] == 0.530


def test_use_point_switches_scale_gains_and_binary(tmp_path, monkeypatch):
    d = dict(M.load_point("mockup_s5a"), name="t_h0", tau_xy=0.2, v_xy_box=0.85, v_valid_xy=1.2,
             gains={"Kp_xy": 0.95, "Kv_xy": 1.8, "Kd_xy": 0.2, "Kp_z": 1.0, "Kv_z": 4.0, "Kd_z": 0.0})
    (tmp_path / "t_h0.json").write_text(json.dumps(d))
    monkeypatch.setattr(M, "POINTS_DIR", tmp_path)
    PC.use_point("t_h0")
    assert np.allclose(M.U_SCALE, [0.0085, 0.0085, 0.003]) and M.SOLVER.Kp_xy == 0.95 and M.SOLVER.tau_xy == 0.2
    assert PC.V_VALID_XY == 1.2 and PC.solver_binary(3).name.endswith("_t_h0")
    x = np.r_[0, 0, 1.5, 0, 0, 0, 0, 0, 0, 1.0, 0, 1.5]          # p_sp 1 m ahead in x, at rest
    xd = M.derivative_solver(x, np.zeros(3))
    assert xd[6] == pytest.approx((1.8 * 0.95 * 1.0) / 0.2)        # a_x' = (Kv Kp dp - a) / tau


def test_patch_changes_only_the_constants_and_the_note():
    t = header_text()
    d = dict(M.load_point("mockup_s5a"), name="t2", tau_xy=0.25, v_xy_box=0.85,
             gains={"Kp_xy": 0.95, "Kv_xy": 1.8, "Kd_xy": 0.2, "Kp_z": 1.0, "Kv_z": 4.0, "Kd_z": 0.0})
    p = BP.patch_header(t, d)
    changed = [b for a, b in zip(t.splitlines(), p.splitlines()[1:]) if a != b]      # after the inserted note
    assert p.splitlines()[2].startswith("// MODEL POINT t2")
    assert "\r\n" in p and p.count("\r\n") == t.count("\r\n") + 1
    for frag in ("vxy_per_unit = 0.0085;", "kp_xy = 0.95;", "kv_xy = 1.8;", "kd_xy = 0.2;", "inv_tau_xy = 4.0;"):
        assert frag in p
    with pytest.raises(ValueError):
        BP.patch_header(t, dict(d, gains=dict(d["gains"], Kd_z=0.1)))


def test_excite_hi_profile():
    import arena_node as A
    dur = A.EXCH_STEP_S + A.EXC_SINE_S
    tt, vv, pp = A.excite_table(201, dur, [0.0, 0.0, 1.5], dt=0.01, fn=A.excite_hi_v)
    sp = np.hypot(vv[:, 0], vv[:, 1])
    assert sp.max() == pytest.approx(1.2, abs=1e-6)
    steps = tt <= A.EXCH_STEP_S
    assert np.allclose(pp[steps][-1], [0, 0, 1.5], atol=0.02)    # through-centre pulses end where they started
    assert np.allclose(vv[0], 0) and np.allclose(vv[-1], 0)
    acc = np.abs(np.diff(vv[steps], axis=0)) / 0.01
    assert acc.max() <= A.EXCH_RAMP + 1e-6                          # ramps, no steps
    assert np.array_equal(A.excite_hi_v(10.0, 201), A.excite_hi_v(10.0, 202))      # pulses do not depend on the seed


def test_speed_check_bins_and_unbroken_rule(monkeypatch):
    rows = ([(0.3, 0.02)] * 20 + [(0.6, 0.03)] * 20 + [(0.8, 0.08)] * 20 + [(1.0, 0.03)] * 20)
    d = {"x": 1}
    monkeypatch.setattr(ID, "windows", lambda d: list(range(len(rows))))
    monkeypatch.setattr(ID, "window_speed", lambda d, w: rows[w][0])
    monkeypatch.setattr(ID, "horizon_error", lambda d, w, P: rows[w][1])
    r = ID.speed_check([d], None)
    assert [b["pass"] for b in r["bins"]] == [True, True, False, True, False]
    assert r["v_valid_xy"] == 0.7                                   # the 0.9-1.1 bin passes but the run is broken


def test_x500_est_point_c_model_matches_python(tmp_path, monkeypatch):
    if not (BP.XILINX / "Vitis/include").exists():
        pytest.skip("no Vitis headers")
    d = dict(M.load_point("mockup_s5a"), name="selftest_h0", tau_xy=0.22, v_xy_box=0.85, v_valid_xy=1.2,
             gains={"Kp_xy": 0.95, "Kv_xy": 1.8, "Kd_xy": 0.2, "Kp_z": 1.0, "Kv_z": 4.0, "Kd_z": 0.0})
    (tmp_path / "selftest_h0.json").write_text(json.dumps(d))
    monkeypatch.setattr(M, "POINTS_DIR", tmp_path)
    exe = BP.build(3, point="selftest_h0")
    PC.use_point("selftest_h0")
    rng = np.random.default_rng(5)
    x0 = np.r_[rng.uniform(-1, 1, 3) + [0, 0, 1.5], rng.uniform(-0.5, 0.5, 3), rng.uniform(-0.5, 0.5, 2), 0,
               rng.uniform(-1, 1, 3) + [0, 0, 1.5]]
    u = rng.uniform(-100, 100, (25, 3))
    r = subprocess.run([str(exe), "trajectory"], capture_output=True, text=True, check=True,
                       input=" ".join(f"{v:.12g}" for v in [*x0, *np.zeros(300), *u.ravel()]))
    S = np.array([[float(v) for v in ln.split()[2:14]] for ln in r.stdout.splitlines() if ln.startswith("S ")])
    assert S.shape == (25, 12) and np.abs(S - M.solver_rollout(x0, u)[1:]).max() < 1e-6


# ---- H1 (2026-12-04): the hardware clamp and the engine header sets ----

def test_axis_clamp_removes_sqrt_and_division_and_keeps_crlf():
    src = (BP.SRC / "include/models/hls_px4cl.hpp").read_bytes().decode()
    out = BP.axis_clamp(BP.patch_header(src, M.load_point("x500_est_h0")), 9.81)
    code = re.sub(r"//[^\n]*", "", out)
    assert "sqrt" not in code and "/ " not in code.replace("// ", "") and "scale" not in code
    assert "const _model_real a_axis_max = 6.9367175;" in out and "const _model_real a_axis_min = -6.9367175;" in out
    assert out.count("\r\n") == out.count("\n")                    # CRLF kept on every line
    for t in ("if (cx > a_axis_max)", "cx = a_axis_min;", "if (cy < a_axis_min)", "cy = a_axis_max;"):
        assert t in out
    with pytest.raises(ValueError, match="disc clamp"):
        BP.axis_clamp(out, 9.81)                                    # applied twice: the block is gone


def test_engine_headers_differ_from_source_only_where_intended(tmp_path):
    cfg, ev = BP.engine_headers(tmp_path / "gen", "x500_est_h0", "axis", 10, 40)
    src = BP.SRC / "include"
    changed = sorted(str(f.relative_to(cfg)) for f in cfg.rglob("*") if f.is_file()
                     and f.read_bytes() != (src / f.relative_to(cfg)).read_bytes())
    assert changed == ["config.hpp", "models/hls_px4cl.hpp"]
    a, b = ((src / "config.hpp").read_bytes().splitlines(), (cfg / "config.hpp").read_bytes().splitlines())
    diff = [(x, y) for x, y in zip(a, b) if x != y]
    assert len(a) == len(b) and [y.split()[:3] for _, y in diff] == [[b"#define", b"_n_S", b"10"],
                                                                         [b"#define", b"_maxiter", b"40"]]
    pipe = (ev / "models/model_pipe.hpp").read_bytes()
    assert not re.search(rb"(?m)^[ \t]*#pragma HLS", pipe) and b"volatile" not in pipe and pipe.count(b">void __model_pipe(") == 1
    assert b"HLS_PX4CL_PIPE_HPP" in pipe and b"a_axis_max" in pipe
    assert not any(b"volatile " in f.read_bytes() for f in ev.rglob("*.hpp"))


# ---- option 2 weight sets (PX4CL_W 7-12, 2026-12-05) ----

def _preprocess(cfg_text: bytes, w: int, tmp_path) -> str:
    import subprocess
    d = tmp_path / f"w{w}"
    d.mkdir(exist_ok=True)
    (d / "config.hpp").write_bytes(cfg_text)
    src = d / "t.cpp"
    src.write_text("#define PSO_CONFIG\n#define PX4CL_CONFIG\ntypedef float _hw_top_real;\n"
                   "#include \"config.hpp\"\n")
    out = subprocess.run(["g++", "-E", "-P", f"-DPX4CL_W={w}", f"-I{d}", str(src)], capture_output=True, text=True)
    assert out.returncode == 0, out.stderr[-2000:]
    return out.stdout


def _cfg_block(pp: str) -> str:
    i = pp.index("_u_max[] =")
    return pp[i:i + 4000]


def test_o2_sets_leave_w1_to_w6_identical_after_preprocessing(tmp_path):
    import build_px4cl as BP
    src = (BP.SRC / "include/config.hpp").read_bytes()
    patched = BP.o2_config(src)
    assert patched != src and patched.count(b"\r\n") > src.count(b"\r\n")          # CRLF kept
    for w in range(1, 7):
        a, b = _preprocess(src, w, tmp_path), _preprocess(patched, w, tmp_path)
        assert a.replace("1.2233", "X") == b.replace("1.2233", "X")                 # only the box token's spelling
        assert a == b.replace("PX4CL_AXY_BOX", "1.2233")


def test_o2_sets_carry_the_preregistered_weights_and_box(tmp_path):
    import re
    import build_px4cl as BP
    patched = BP.o2_config((BP.SRC / "include/config.hpp").read_bytes())
    for w, (name, q, qf, r, box, *du) in BP.O2_SETS.items():
        pp = _cfg_block(_preprocess(patched, w, tmp_path))
        dux = du[0] if du else BP.DU_XY_DEFAULT
        dm = [float(v) for v in re.search(r"_du_max\[\] =\s*\{([^}]*)\}", pp).group(1).split(",")]
        assert dm == [dux, dux, 16.6666667], name
        nums = lambda key: [float(v) for v in re.search(key + r"\[\] =\s*\{([^}]*)\}", pp).group(1).split(",")]  # noqa: E731
        assert nums("_Q")[:3] == list(q) and nums("_Qf")[:3] == list(qf) and nums("_R") == [r] * 3, name
        up = re.search(r"_state_upper_limits\[[^\]]*\] =\s*\{([^}]*)\}", pp).group(1).replace(" ", "").split(",")
        lo = re.search(r"_state_lower_limits\[[^\]]*\] =\s*\{([^}]*)\}", pp).group(1).replace(" ", "").split(",")
        assert [float(v) for v in up[6:8]] == [box, box] and [float(v) for v in lo[6:8]] == [-box, -box], name
    assert BP.O2_SETS[11][0] == "T4'" and BP.O2_SETS[11][1] == (3, 3, 3) and BP.O2_SETS[11][3] == 0.0


def test_c_sets_widen_only_the_xy_rate_window():
    import build_px4cl as BP
    assert BP.O2_SETS[13][5] == 25.714 and BP.O2_SETS[14][5] == 51.429            # 0.2 / 0.4 m/s per stage at 0.778 = 100
    for w in (13, 14):
        assert BP.O2_SETS[w][1:5] == BP.O2_SETS[8][1:5]                            # T1's weights and 8 deg box
    assert abs(BP.O2_SETS[13][5] * 0.7778 / 100 - 0.2) < 1e-3 and abs(BP.O2_SETS[14][5] * 0.7778 / 100 - 0.4) < 1e-3


def test_ref_start_flag_defaults_off_and_centres_the_first_window_on_the_reference(tmp_path):
    import sys
    from pathlib import Path
    import numpy as np
    sys.path.insert(0, str(Path(__file__).resolve().parent / "sitl"))
    import arena_node as A
    import planner_cl as PC
    import references as REF
    PC.use_point("x500_est_h0")
    for ref in REF.NAMES:
        u = A.ref_start_u(ref)
        v = REF.ref_at(ref, 0.0, "tangent").v
        assert np.allclose(u * PC.M.U_SCALE, np.clip(v, -0.7778, 0.7778), atol=1e-6) and np.all(np.abs(u) <= 100)
    seen = {}
    real_run = A.run
    A.run = lambda a: seen.setdefault("a", a) and 0
    try:
        A.main(["--mode", "px4cl", "--out", str(tmp_path / "o")])
        assert seen["a"].ref_start is False
        A.main(["--mode", "px4cl", "--ref-start", "--out", str(tmp_path / "o")])
    finally:
        A.run = real_run


def test_state_est_flag_defaults_to_the_node_estimate(tmp_path):
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parent / "sitl"))
    import arena_node as A
    seen = {}
    real_run = A.run
    A.run = lambda a: seen.setdefault("a", a) and 0
    try:
        A.main(["--mode", "px4cl", "--out", str(tmp_path / "o")])
        assert seen["a"].state_est == "node"
    finally:
        A.run = real_run


def test_remote_model_flag_needs_remote_and_is_passed_through(tmp_path):
    import sys
    from pathlib import Path
    import pytest
    sys.path.insert(0, str(Path(__file__).resolve().parent / "sitl"))
    import arena_node as A
    seen = {}
    real_run = A.run
    A.run = lambda a: seen.setdefault("a", a) and 0
    try:
        with pytest.raises(SystemExit):
            A.main(["--mode", "px4cl", "--remote-model", "px4cl_x500_est_h0_W8_axis", "--out", str(tmp_path / "o")])
        A.main(["--mode", "px4cl", "--remote", "127.0.0.1:5760", "--remote-model", "px4cl_x500_est_h0_W8_axis",
                "--out", str(tmp_path / "o")])
        assert seen["a"].remote_model == "px4cl_x500_est_h0_W8_axis"
    finally:
        A.run = real_run


def test_n2b_state_reproduces_the_offline_n2_estimate_on_a_logged_run():
    import pytest
    import numpy as np
    import analyze_s5b as A5
    import d_model_error as D
    import n2_latency as N2
    import planner_cl as PC
    import state_est as SE
    rd = A5.A3.latest("o2_eval_T1_R1_seed1_*")
    if rd is None or not (A5.LOGS / "s_vlp" / rd.name).exists():
        pytest.skip("needs the option 2 T1 logs and their s_vlp extraction")
    PC.use_point("x500_est_h0")
    d = D.load(rd)
    cases = N2.collect([(d, rd)])[100:120]
    for c in cases:
        cost = {v: [] for v in ("N2a", "N2b", "N2c")}
        xs, _, _ = N2.starts(c, 0.095, SE.L_PX4, cost)
        tsp, psp, vsp = D.setpoints(d, c["t_a"], back=0.4)
        to, po, vo = c["odom"]
        x = SE.n2b_state(c["t_m"], c["t_a"], to, po, vo, c["pa"][0], c["pa"][1], SE.sp_from_log(tsp, psp, vsp))
        np.testing.assert_allclose(x, xs["N2b"], rtol=0, atol=1e-12)
