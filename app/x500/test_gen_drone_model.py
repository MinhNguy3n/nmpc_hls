"""Tests for gen_drone_model.py and rigid_body.py (S1, offline). The generated-file tests need the PX4 clone
(read-only) and are skipped without it."""

from __future__ import annotations

import itertools
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "kria-pynq"))
import gen_drone_model as G  # noqa: E402
import quadrotor as Q  # noqa: E402
import rigid_body as R  # noqa: E402

PARAMS = HERE / "params/sniff_mockup.yaml"
PX4 = G.DEFAULT_PX4
need_px4 = pytest.mark.skipif(not (PX4 / "Tools/simulation/gz/models/x500_base/model.sdf").exists(),
                              reason="PX4 clone not present")


@pytest.fixture(scope="module")
def cfg():
    return G.load_params(PARAMS)


@pytest.fixture(scope="module")
def gen(tmp_path_factory):
    out = tmp_path_factory.mktemp("gen")
    return out, G.generate(PARAMS, PX4, out)


# ------------------------------------------------------------- solver model and layout

def test_layout_from_mma_is_plus_front_right_rear_left(cfg):
    pos, dirs = G.layout_from_mma(cfg["solver_model"])
    assert np.allclose(pos, [[0.25, 0, 0], [0, 0.25, 0], [-0.25, 0, 0], [0, -0.25, 0]])   # FRD
    assert dirs.tolist() == [1, -1, 1, -1]                                              # CCW, CW, CCW, CW


def test_input_box_corners_and_f_max(cfg):
    c = G.input_box_corners(cfg["solver_model"])
    # w_i = 4.905 + 0.25*15 + 0.5*3/0.25 + 0.25*3/0.2 = 18.405 at the worst corner; symmetric minimum
    assert c["w_max"] == pytest.approx(18.405) and c["w_min"] == pytest.approx(4.905 - 13.5)
    d = G.derive(cfg)
    assert d["f_max"] == pytest.approx(18.405 * 1.1)
    assert d["kf_gz"] == pytest.approx(18.405 * 1.1 / 1000.0 ** 2)
    assert d["hover_thrust_per_rotor"] == pytest.approx(4.905)
    assert all(d["layout_check"].values())


def test_solver_w_hover_and_mixer_torques(cfg):
    sm = cfg["solver_model"]
    assert np.allclose(G.solver_w(sm, [0, 0, 0, 0]), 4.905)
    rng = np.random.default_rng(1)
    for _ in range(50):
        phys = rng.uniform([-15, -3, -3, -3], [15, 3, 3, 3])
        w = G.solver_w(sm, phys)
        assert w.sum() == pytest.approx(4 * 4.905 + phys[0])
        assert np.allclose(R.body_torque(w), phys[1:])           # r x F + yaw reaction = the commanded torques


def test_derive_rejects_inconsistent_layout(cfg):
    import copy
    bad = copy.deepcopy(cfg)
    bad["airframe"]["rotor_directions"]["value"] = [-1, 1, -1, 1]
    with pytest.raises(ValueError):
        G.derive(bad)


# ------------------------------------------------------------- the solver's conventions (stated in the reply)

def test_solver_translation_is_zyx_z_up_thrust_along_body_z():
    rng = np.random.default_rng(2)
    for _ in range(200):
        x = np.concatenate([rng.uniform(-5, 5, 3), rng.uniform(-0.7, 0.7, 2), rng.uniform(-3, 3, 1),
                            rng.uniform(-2, 2, 3), rng.uniform(-1.5, 1.5, 3)])
        w = rng.uniform(0, 15, 4)
        assert np.allclose(R.solver_derivative_w(x, w)[:9], R.rigid_derivative_w(x, w)[:9], atol=1e-12)


def test_solver_rotation_uses_body_torque_as_euler_torque_at_zero_rates():
    # at zero rates: J(eta) eta_dd = tau_B with J = W^T I W (not W^-1 I^-1 tau_B, the rigid-body result)
    rng = np.random.default_rng(3)
    for _ in range(200):
        x = np.zeros(12)
        x[3:5] = rng.uniform(-0.7, 0.7, 2)
        x[5] = rng.uniform(-3, 3)
        w = rng.uniform(0, 15, 4)
        W = R.euler_W(x[3], x[4])
        J = W.T @ R.INERTIA @ W
        assert np.allclose(R.solver_derivative_w(x, w)[9:12], np.linalg.solve(J, R.body_torque(w)), atol=1e-12)
    x = np.zeros(12)
    x[3:5] = [0.3, -0.2]
    w = np.array([6.0, 4.0, 5.0, 3.0])
    assert not np.allclose(R.solver_derivative_w(x, w)[9:12], R.rigid_derivative_w(x, w)[9:12], atol=1e-3)


def test_models_agree_at_level_attitude_and_zero_rates():
    rng = np.random.default_rng(4)
    for _ in range(100):
        x = np.zeros(12)
        x[5] = rng.uniform(-3, 3)
        x[6:9] = rng.uniform(-1, 1, 3)
        w = rng.uniform(0, 15, 4)
        assert np.allclose(R.solver_derivative_w(x, w), R.rigid_derivative_w(x, w), atol=1e-12)


def test_solver_derivative_w_equals_quadrotor_inside_the_box():
    rng = np.random.default_rng(5)
    for _ in range(100):
        u = rng.uniform(-100, 100, 4)
        w = 4.905 + np.array([[0.25, 0, -0.5, -0.25], [0.25, -0.5, 0, 0.25], [0.25, 0, 0.5, -0.25],
                              [0.25, 0.5, 0, 0.25]]) @ (u * R.U_SCALE / R.PARAM)
        x = np.concatenate([rng.uniform(-1, 1, 3), rng.uniform(-0.5, 0.5, 3), rng.uniform(-1, 1, 6)])
        assert R.in_box(w)
        assert np.allclose(R.u_of_w(w), u)
        assert np.allclose(R.solver_derivative_w(x, w), Q.quadrotor_derivative(x, u), atol=1e-10)


# ------------------------------------------------------------- generated files

@need_px4
def test_sdf_mass_inertia_com(gen):
    out, s = gen
    model = ET.parse(out / "models/x500_sniff/model.sdf").getroot().find("model")
    M, c, I = G.composite_from_sdf(model)
    assert M == pytest.approx(2.0, abs=1e-12)
    assert np.allclose(c, 0.0, atol=1e-12)
    assert np.allclose(I, np.diag([1.2, 1.2, 2.3]), atol=1e-12)


@need_px4
def test_sdf_rotors_plugins_and_torques(gen):
    out, s = gen
    model = ET.parse(out / "models/x500_sniff/model.sdf").getroot().find("model")
    flu = {l.get("name"): [float(t) for t in l.findtext("pose").split()[:3]] for l in model.findall("link")
           if l.get("name").startswith("rotor_")}
    assert np.allclose([flu[f"rotor_{i}"][:2] for i in range(4)], [[0.25, 0], [0, -0.25], [-0.25, 0], [0, 0.25]])
    plugins = sorted((p for p in model.findall("plugin") if p.get("name").endswith("MulticopterMotorModel")),
                     key=lambda p: int(p.findtext("motorNumber")))
    others = sorted(p.get("name") for p in model.findall("plugin") if not p.get("name").endswith("MulticopterMotorModel"))
    assert others == ["gz::sim::systems::JointStatePublisher", "gz::sim::systems::OdometryPublisher"]  # publishers only
    assert [p.findtext("linkName") for p in plugins] == [f"rotor_{i}" for i in range(4)]
    assert [p.findtext("turningDirection") for p in plugins] == ["ccw", "cw", "ccw", "cw"]
    for p in plugins:
        assert float(p.findtext("motorConstant")) == pytest.approx(20.2455 / 1e6)
        assert float(p.findtext("momentConstant")) == pytest.approx(0.2)
        assert float(p.findtext("maxRotVelocity")) == pytest.approx(1000.0)
        assert float(p.findtext("rotorDragCoefficient")) == 0.0
        assert float(p.findtext("rollingMomentCoefficient")) == 0.0
        assert float(p.findtext("timeConstantUp")) == float(p.findtext("timeConstantDown")) == pytest.approx(0.01)
        k = float(p.findtext("motorConstant"))
        assert k * 1000.0 ** 2 == pytest.approx(20.2455)                       # f_max at omega_max
        assert k * s["derived"]["hover_omega"] ** 2 == pytest.approx(4.905)     # hover needs w = 4.905 N
    # Gazebo's motor model: thrust k w^2 along +z at the rotor, reaction -dir * momentConstant * thrust about +z
    rng = np.random.default_rng(6)
    for _ in range(50):
        w = rng.uniform(0, 20, 4)
        tau = sum(np.cross(flu[f"rotor_{i}"], [0, 0, w[i]]) for i in range(4))
        tau = tau + np.array([0, 0, sum((-1 if p.findtext("turningDirection") == "ccw" else 1) * 0.2 * w[i]
                                        for i, p in enumerate(plugins))])
        assert np.allclose(tau, R.body_torque(w))


@need_px4
def test_px4_allocation_geometry_matches_solver(gen):
    out, s = gen
    p = {r["name"]: r["value"] for r in s["params"]}
    rng = np.random.default_rng(7)
    for _ in range(50):
        w = rng.uniform(0, 20, 4)
        tau_frd = np.zeros(3)
        for i in range(4):
            r = np.array([p[f"CA_ROTOR{i}_PX"], p[f"CA_ROTOR{i}_PY"], p[f"CA_ROTOR{i}_PZ"]])
            a = np.array([0, 0, -1.0])
            tau_frd += w[i] * (np.cross(r, a) - p[f"CA_ROTOR{i}_KM"] * a)      # PX4 effectiveness, per N
        assert np.allclose(tau_frd * np.array([1, -1, -1]), R.body_torque(w))  # FRD -> FLU


@need_px4
def test_airframe_and_table(gen):
    out, s = gen
    text = (out / "airframes/4099_gz_x500_sniff").read_text()
    for r in s["params"]:
        assert re.search(rf"^param set-default {r['name']} ", text, re.M), r["name"]
    assert "PX4_SIM_MODEL=${PX4_SIM_MODEL:=x500_sniff}" in text
    p = {r["name"]: r["value"] for r in s["params"]}
    assert p["NAV_DLL_ACT"] == 0 and p["NAV_RCL_ACT"] == 3 and p["COM_LOW_BAT_ACT"] == 2
    assert p["COM_POS_LOW_ACT"] == 5 and p["RTL_RETURN_ALT"] < 5.0
    assert p["MPC_THR_HOVER"] == pytest.approx(4.905 / 20.2455, abs=1e-4)
    assert p["THR_MDL_FAC"] == 1.0 and p["SIM_GZ_EC_MIN1"] == 1 and p["SIM_GZ_EC_MAX1"] == 1000.0
    for ax in ("ROLL", "PITCH", "YAW"):          # within PX4's documented limits
        st = G.Px4Stock(PX4)
        for n in (f"MC_{ax}RATE_P", f"MC_{ax}RATE_K"):
            lo, hi = st.limits(n)
            assert hi is None or p[n] <= hi + 1e-12
    assert p["MC_ROLLRATE_K"] == p["MC_PITCHRATE_K"] and p["MC_ROLLRATE_P"] == p["MC_PITCHRATE_P"]
    table = (out / "params_table.md").read_text()
    assert "`NAV_DLL_ACT` | 2 | 0" in table and "SIM_GZ_EC_MAX1" not in table        # equal-to-stock rows omitted
    world = (out / "worlds/x500_sniff_test.sdf").read_text()
    assert '<world name="x500_sniff_test">' in world and "<gravity>0 0 -9.81</gravity>" in world


@need_px4
def test_px4_stock_values():
    st = G.Px4Stock(PX4)
    assert st.value("NAV_DLL_ACT") == 2            # 4001_gz_x500
    assert st.value("COM_LOW_BAT_ACT") == 3        # posix rcS
    assert st.value("RTL_RETURN_ALT") == 30        # rc.mc_defaults
    assert st.value("MC_ROLLRATE_P") == pytest.approx(0.15)
    assert st.value("CA_ROTOR0_CT") == pytest.approx(6.5)
    assert st.limits("MC_ROLLRATE_K") == (0.01, 5.0)


def test_px4_authority_plus_layout_formula():
    # "+" layout: per unit roll command = sqrt(2) l CT / Ixx; yaw = 4 KM CT / Izz
    pos = [[0.25, 0, 0], [0, 0.25, 0], [-0.25, 0, 0], [0, -0.25, 0]]
    a = G.px4_authority(pos, [1, -1, 1, -1], 0.2, 20.0, [1.2, 1.2, 2.3])
    assert a["roll"] == pytest.approx(np.sqrt(2) * 0.25 * 20.0 / 1.2)
    assert a["pitch"] == pytest.approx(a["roll"])
    assert a["yaw"] == pytest.approx(4 * 0.2 * 20.0 / 2.3)
