"""Generate the Gazebo model, the PX4 SITL airframe and a test world from one vehicle YAML (S1).
SITL ONLY. Reads PX4's stock x500 files and parameter definitions READ-ONLY from the PX4 clone.

    /usr/bin/python3 app/x500/gen_drone_model.py --params app/x500/params/sniff_mockup.yaml \
        [--px4 ~/nmpc_sim/px4/PX4-Autopilot] [--out app/x500/gen]

Writes into --out (the worktree; copied into the PX4 tree only by install_drone_model.sh):
  models/<model>/model.sdf, model.config   (a) x500_base merged with the motor plugins, constants changed
  airframes/<id>_gz_<model>                 (b) PX4 SITL airframe: geometry, outputs, failsafes, gains
  worlds/<world>.sdf                        test world: PX4's default world, gravity from the YAML
  summary.json, params_table.md             (c) derived constants, mixer mapping, non-stock parameters

Conventions (from hls_sniffbot.hpp, checked numerically in test_gen_drone_model.py):
  solver: world z up, body x forward / y left / z up (FLU), R = Rz(psi) Ry(theta) Rx(phi); rotor i (1..4) is
  w_i; tau_x = l (w4 - w2), tau_y = l (w3 - w1), tau_z = kM (-w1 + w2 - w3 + w4).
  PX4: body FRD, CA_ROTOR positions in FRD, KM > 0 = CCW from above. Gazebo: base_link FLU.
  Mapping: solver rotor i = PX4 motor i = CA_ROTOR(i-1) = SIM_GZ_EC output i = Gazebo motorNumber i-1.
"""

from __future__ import annotations

import argparse
import copy
import hashlib
import itertools
import json
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
DEFAULT_PX4 = Path.home() / "nmpc_sim/px4/PX4-Autopilot"
AIRFRAME_ID = 4099
ROTOR_Z_FLU = 0.06            # stock x500 rotor link height above base_link (kept)
SLOWDOWN = 10                 # stock rotorVelocitySlowdownSim (visual only)


# ------------------------------------------------------------------ YAML

def v(entry):
    """The value of a YAML entry ({value: ...} or a bare value)."""
    return entry.get("value") if isinstance(entry, dict) else entry


def load_params(path: Path) -> dict:
    return yaml.safe_load(Path(path).read_text())


# ------------------------------------------------------------------ solver model (mockup only)

def solver_w(sm: dict, phys: np.ndarray) -> np.ndarray:
    """Per-rotor w (N) for physical [T, tau_x, tau_y, tau_z] (hls_sniffbot.hpp: w = b + M_mma_inv u_param)."""
    l, kf, km, b = v(sm["l"]), v(sm["kf"]), v(sm["kM"]), v(sm["b"])
    u_param = np.asarray(phys, float) / np.array([kf, l * kf, l * kf, km])
    return b + np.asarray(v(sm["M_mma_inv"]), float) @ u_param


def input_box_corners(sm: dict) -> dict:
    lo, hi = np.asarray(v(sm["phys_u_min"]), float), np.asarray(v(sm["phys_u_max"]), float)
    best = {"w_max": -np.inf, "w_min": np.inf}
    for c in itertools.product(*zip(lo, hi)):
        w = solver_w(sm, np.array(c))
        if w.max() > best["w_max"]:
            best.update(w_max=float(w.max()), corner_max=[float(x) for x in c], rotor_max=int(w.argmax()) + 1)
        if w.min() < best["w_min"]:
            best.update(w_min=float(w.min()), corner_min=[float(x) for x in c], rotor_min=int(w.argmin()) + 1)
    return best


def layout_from_mma(sm: dict) -> tuple[np.ndarray, np.ndarray]:
    """Rotor positions (FRD, from the CoM) and directions (+1 CCW from above) implied by the M_mma rows.

    Thrust w_i along body +z_up at r_i = (x_i, y_i) (FLU): tau = r x F = (y_i w_i, -x_i w_i, 0), so the roll row
    is y_i / l and the pitch row is -x_i / l. A CCW rotor (spin +z_up) has its reaction torque about -z_up, so the
    yaw row is -1 for CCW and +1 for CW. FRD = FLU with y and z negated.
    """
    M = np.asarray(v(sm["M_mma"]), float)
    l = v(sm["l"])
    x_flu, y_flu = -l * M[2], l * M[1]
    pos_frd = np.stack([x_flu, -y_flu, np.zeros(4)], axis=1)
    dirs = np.where(M[3] < 0, 1, -1)
    return pos_frd, dirs


# ------------------------------------------------------------------ derived constants

def derive(cfg: dict) -> dict:
    af, pr = cfg["airframe"], cfg["propulsion"]
    g = v(cfg.get("environment", {}).get("gravity", {"value": 9.81}))
    mass = float(v(af["mass_takeoff"]))
    inertia = [float(x) for x in v(af["inertia_diag"])]
    pos = np.asarray(v(af["rotor_positions"]), float)
    dirs = np.asarray(v(af["rotor_directions"]), int)
    km = float(v(pr["km_over_kf"]))
    omega_max = float(v(pr["omega_max"]))
    d: dict = {"vehicle": cfg["meta"]["vehicle"], "mass": mass, "inertia_diag": inertia, "gravity": g,
               "rotor_positions_frd": pos.tolist(), "rotor_directions": dirs.tolist(), "km": km,
               "omega_max": omega_max, "tau_up": float(v(pr["motor_tau_up"])),
               "tau_down": float(v(pr["motor_tau_down"])),
               # gz MulticopterMotorModel drag terms (2026-12-02): 0 unless the YAML gives them (the mockup has none)
               "rotor_drag": float(v(pr.get("rotor_drag_coefficient")) or 0.0),
               "rolling_moment": float(v(pr.get("rolling_moment_coefficient")) or 0.0)}
    sm = cfg.get("solver_model")
    if sm is not None:                                   # mockup: f_max from the solver's input box
        corners = input_box_corners(sm)
        margin = float(v(sm["f_max_margin"]))
        d["solver_corners"] = corners
        d["f_max"] = corners["w_max"] * (1.0 + margin)
        mma_pos, mma_dirs = layout_from_mma(sm)
        d["layout_check"] = {"positions_match_M_mma": bool(np.allclose(mma_pos, pos)),
                             "directions_match_M_mma": bool(np.array_equal(mma_dirs, dirs)),
                             "km_matches_solver": bool(abs(km - v(sm["kM"]) / v(sm["kf"])) < 1e-12),
                             "hover_matches_b": bool(abs(4 * v(sm["b"]) * v(sm["kf"]) - mass * g) < 1e-9)}
        if not all(d["layout_check"].values()):
            raise ValueError(f"YAML rotor layout disagrees with the solver model: {d['layout_check']}")
    else:                                                # measured vehicle: the 14.8 V thrust (conservative)
        d["f_max"] = float(pr["thrust_max_per_motor"]["value_14v8"])
    kf_meas = v(pr.get("kf"))
    d["kf_gz"] = float(kf_meas) if (sm is None and kf_meas is not None) else d["f_max"] / omega_max ** 2
    d["hover_thrust_per_rotor"] = mass * g / 4.0
    d["hover_thrust_normalized"] = d["hover_thrust_per_rotor"] / d["f_max"]
    d["hover_omega"] = math.sqrt(d["hover_thrust_per_rotor"] / d["kf_gz"])
    d["thrust_to_weight"] = 4.0 * d["f_max"] / (mass * g)
    return d


# ------------------------------------------------------------------ PX4 allocation authority

def px4_authority(pos_frd, dirs, km, ct, inertia, phys_slope=None) -> dict:
    """Body angular acceleration (rad/s^2) per unit normalized roll/pitch/yaw torque command, replicating
    PX4's effectiveness (moment = CT (r x a) - CT KM a, a = (0,0,-1)) and pseudo-inverse normalization
    (ControlAllocationPseudoInverse::updateControlAllocationMatrixScale). phys_slope: physical N per unit
    normalized thrust of each rotor (default CT, i.e. an exact thrust model)."""
    pos = np.asarray(pos_frd, float)
    axis = np.array([0.0, 0.0, -1.0])
    B = np.zeros((6, len(pos)))
    for i, r in enumerate(pos):
        kmi = km * dirs[i]
        B[0:3, i] = ct * np.cross(r, axis) - ct * kmi * axis
        B[3:6, i] = ct * axis
    mix = np.linalg.pinv(B)
    nz_r = int(np.sum(np.abs(mix[:, 0]) > 1e-3))
    nz_p = int(np.sum(np.abs(mix[:, 1]) > 1e-3))
    s_rp = max(math.sqrt(mix[:, 0] @ mix[:, 0] / (nz_r / 2.0)), math.sqrt(mix[:, 1] @ mix[:, 1] / (nz_p / 2.0)))
    s_y = mix[:, 2].max()
    mixn = mix[:, 0:3] / np.array([s_rp, s_rp, s_y])
    slope = ct if phys_slope is None else phys_slope
    torque = (B[0:3, :] / ct * slope) @ mixn                    # physical torque per unit command
    acc = torque / np.asarray(inertia, float)[:, None]
    return {"roll": float(acc[0, 0]), "pitch": float(acc[1, 1]), "yaw": float(acc[2, 2])}


# ------------------------------------------------------------------ PX4 stock values (read-only)

def _param_defaults_c(src: Path) -> dict:
    out = {}
    for f in src.rglob("*params*.c"):
        t = f.read_text(errors="ignore")
        for m in re.finditer(r"/\*\*(.*?)\*/\s*PARAM_DEFINE_(?:INT32|FLOAT)\((\w+),\s*([-\d.eE+]+)f?\)", t, re.S):
            doc, name, d = m.groups()
            lo = re.search(r"@min\s+([-\d.eE+]+)", doc)
            hi = re.search(r"@max\s+([-\d.eE+]+)", doc)
            out[name] = {"default": float(d), "min": float(lo.group(1)) if lo else None,
                         "max": float(hi.group(1)) if hi else None}
    return out


def _param_defaults_yaml(src: Path) -> dict:
    out = {}
    for f in src.rglob("*.yaml"):                  # module.yaml and e.g. ekf2's params_*.yaml
        try:
            y = yaml.safe_load(f.read_text())
        except Exception:
            continue
        if not isinstance(y, dict) or not isinstance(y.get("parameters"), list):
            continue
        for grp in (y or {}).get("parameters", []) or []:
            for name, p in (grp.get("definitions") or {}).items():
                d = p.get("default")
                d = d[0] if isinstance(d, list) else d
                if isinstance(d, (int, float)):
                    out[name] = {"default": float(d), "min": p.get("min"), "max": p.get("max")}
    return out


def _set_defaults(path: Path) -> dict:
    out = {}
    if path.exists():
        for m in re.finditer(r"^\s*param set-default\s+(\w+)\s+(\S+)", path.read_text(), re.M):
            try:
                out[m.group(1)] = float(m.group(2))
            except ValueError:
                pass
    return out


class Px4Stock:
    """Stock parameter values for the gz x500 in SITL: definitions < rcS set-default < rc.mc_defaults <
    airframe 4001 set-default (the order PX4 applies them)."""

    def __init__(self, px4: Path):
        self.px4 = Path(px4)
        src = self.px4 / "src"
        self.defs = {**_param_defaults_yaml(src), **_param_defaults_c(src)}
        romfs = self.px4 / "ROMFS/px4fmu_common"
        self.layers = [_set_defaults(romfs / "init.d-posix/rcS"), _set_defaults(romfs / "init.d/rc.mc_defaults"),
                       _set_defaults(romfs / "init.d-posix/airframes/4001_gz_x500")]

    def _def(self, name: str):
        if name in self.defs:
            return self.defs[name]
        for k, d in self.defs.items():                   # instance templates, e.g. CA_ROTOR${i}_CT
            if "${i}" in k and re.fullmatch(re.escape(k).replace(re.escape("${i}"), r"\d+"), name):
                return d
        return None

    def value(self, name: str):
        val = None
        d = self._def(name)
        if d is not None:
            val = d["default"]
        for layer in self.layers:
            if name in layer:
                val = layer[name]
        return val

    def limits(self, name: str):
        d = self._def(name)
        return (None, None) if d is None else (d["min"], d["max"])


def stock_x500_authority(px4: Path, stock: Px4Stock) -> dict:
    """Authority of PX4's stock gz x500 at hover, from its own SDF and airframe (for gain scaling)."""
    m = Path(px4) / "Tools/simulation/gz/models"
    sdf = (m / "x500/model.sdf").read_text()
    kf = float(re.search(r"<motorConstant>([\d.eE+-]+)<", sdf).group(1))
    km_gz = float(re.search(r"<momentConstant>([\d.eE+-]+)<", sdf).group(1))
    base = ET.parse(m / "x500_base/model.sdf").getroot().find("model")
    mass = sum(float(l.find("inertial/mass").text) for l in base.findall("link"))
    bl = base.find("link[@name='base_link']/inertial/inertia")
    inertia = [float(bl.find(k).text) for k in ("ixx", "iyy", "izz")]
    rotors = sorted((l for l in base.findall("link") if l.get("name").startswith("rotor_")), key=lambda l: l.get("name"))
    pos_frd = []
    for l in rotors:
        x, y, z = (float(t) for t in l.find("pose").text.split()[:3])
        pos_frd.append([x, -y, 0.0])
    dirs = [1 if t == "ccw" else -1 for t in re.findall(r"<turningDirection>(\w+)<", sdf)]
    wmin, wmax = stock.value("SIM_GZ_EC_MIN1"), stock.value("SIM_GZ_EC_MAX1")
    g = 9.8                                                      # PX4's default world
    w_h = math.sqrt(mass * g / 4 / kf)
    u_h = (w_h - wmin) / (wmax - wmin)                           # THR_MDL_FAC 0: output = normalized thrust
    slope = 2 * kf * w_h * (wmax - wmin)                         # dThrust/du per rotor at hover, N
    ct = stock.value("CA_ROTOR0_CT")
    auth = px4_authority(pos_frd, dirs, km_gz, ct, inertia, phys_slope=slope)
    return {"authority": auth, "mass": mass, "inertia": inertia, "pos_frd": pos_frd, "km_gz": km_gz,
            "hover_output": u_h, "slope_N_per_unit": slope, "ct_param": ct}


# ------------------------------------------------------------------ PX4 parameters for the airframe

RATE_GAINS = ["MC_ROLLRATE_P", "MC_ROLLRATE_I", "MC_ROLLRATE_D", "MC_ROLLRATE_K",
              "MC_PITCHRATE_P", "MC_PITCHRATE_I", "MC_PITCHRATE_D", "MC_PITCHRATE_K",
              "MC_YAWRATE_P", "MC_YAWRATE_I", "MC_YAWRATE_K", "MC_ROLL_P", "MC_PITCH_P", "MC_YAW_P"]
# Further parameters a vehicle YAML may set in its px4_tuning block (S1 SITL tuning)
TUNING_EXTRA = ["MC_ROLLRATE_MAX", "MC_PITCHRATE_MAX", "MPC_XY_P", "MPC_XY_VEL_P_ACC", "MPC_XY_VEL_I_ACC",
                "MPC_XY_VEL_D_ACC"]


def initial_rate_gains(ratio: dict, stock: Px4Stock) -> tuple[dict, dict]:
    """Stock gains scaled by the authority ratio (stock / ours), with P/I/D kept in stock proportion. The scale
    goes into _K up to its @max; whatever K cannot carry goes into P (up to its @max); the achieved fraction
    of the full scaling is applied to I and D as well, and to the attitude P (rate-loop bandwidth).
    Returns (gains, notes)."""
    gains, notes = {}, {}

    def cap(ax):
        return (stock.limits(f"MC_{ax}RATE_K")[1] or 5.0) * (stock.limits(f"MC_{ax}RATE_P")[1] or 1e9) / \
            stock.value(f"MC_{ax}RATE_P")

    rp_cap = min(cap("ROLL"), cap("PITCH"))          # roll and pitch scaled alike (symmetric vehicles)
    for ax, a in (("ROLL", "roll"), ("PITCH", "pitch"), ("YAW", "yaw")):
        want = min(ratio[a], rp_cap) if ax != "YAW" else ratio[a]
        k_max = stock.limits(f"MC_{ax}RATE_K")[1] or 5.0
        p0 = stock.value(f"MC_{ax}RATE_P")
        p_max = stock.limits(f"MC_{ax}RATE_P")[1] or 1e9
        k = min(want, k_max)
        p = min(p0 * want / k, p_max)
        achieved = k * p / p0                        # effective scaling actually reached
        frac = achieved / ratio[a]
        gains[f"MC_{ax}RATE_K"] = k
        gains[f"MC_{ax}RATE_P"] = p
        gains[f"MC_{ax}RATE_I"] = stock.value(f"MC_{ax}RATE_I") * achieved / k
        if ax != "YAW":
            d0 = stock.value(f"MC_{ax}RATE_D")
            d_max = stock.limits(f"MC_{ax}RATE_D")[1] or 1e9
            gains[f"MC_{ax}RATE_D"] = min(d0 * achieved / k, d_max)
        gains[f"MC_{ax}_P"] = stock.value(f"MC_{ax}_P") * min(1.0, frac)
        notes[ax] = {"wanted_scale": ratio[a], "achieved_scale": achieved, "fraction": frac,
                     "limits_hit": [n for n, val, lim in ((f"MC_{ax}RATE_K", k, k_max), (f"MC_{ax}RATE_P", p, p_max))
                                    if val >= lim - 1e-12] + (["roll/pitch common cap"] if want < ratio[a] else [])}
    return gains, notes


def airframe_params(d: dict, gains: dict) -> list[tuple[str, float, str]]:
    """(name, value, reason) for every parameter the airframe sets."""
    rows = [("SIM_GZ_EN", 1, "Gazebo bridge (as stock)"), ("CA_AIRFRAME", 0, "multicopter (as stock)"),
            ("CA_ROTOR_COUNT", 4, "4 rotors (as stock)")]
    for i, (p, s) in enumerate(zip(d["rotor_positions_frd"], d["rotor_directions"])):
        rows += [(f"CA_ROTOR{i}_PX", p[0], f"rotor {i+1}: position FRD"), (f"CA_ROTOR{i}_PY", p[1], f"rotor {i+1}: position FRD"),
                 (f"CA_ROTOR{i}_PZ", p[2], f"rotor {i+1}: position FRD"),
                 (f"CA_ROTOR{i}_KM", d["km"] * s, f"rotor {i+1}: kM, sign = {'CCW' if s > 0 else 'CW'}"),
                 (f"CA_ROTOR{i}_CT", d["f_max"], f"rotor {i+1}: thrust at full output (f_max)")]
    for i in range(4):
        rows += [(f"SIM_GZ_EC_FUNC{i+1}", 101 + i, f"output {i+1} = Motor {i+1} (as stock)"),
                 (f"SIM_GZ_EC_MIN{i+1}", 1, "1 rad/s, not 0: the gz bridge reports an ESC as armed only when its "
                  "speed > 0, and PX4 disarms after 300 ms otherwise (fd_esc_arming_failure; 2 of 7 S1 runs with 0). "
                  "Thrust = k (1 + 999 u)^2: +0.1 % at hover against PX4's model f_max u^2"),
                 (f"SIM_GZ_EC_MAX{i+1}", d["omega_max"], "omega_max (rad/s)")]
    rows += [("THR_MDL_FAC", 1.0, "thrust ~ output^2 (EC_MIN 1 rad/s: within 0.1 % at hover)"),
             ("MPC_THR_HOVER", round(d["hover_thrust_normalized"], 4), "m g / (4 f_max)")]
    rows += [(n, round(gains[n], 6), "rate/attitude gain for the inertia (initial: stock scaled by authority)")
             for n in RATE_GAINS if n in gains]
    rows += [(n, round(gains[n], 6), "position/velocity loop or rate limit, from the S1 SITL tuning")
             for n in TUNING_EXTRA if n in gains]
    rows += [("NAV_DLL_ACT", 0, "SITL: no GCS in the loop (a value > 0 blocks arming). Lab: 3 (Land), to confirm"),
             ("NAV_RCL_ACT", 3, "RC loss: Land, not Return. Lab: to confirm"),
             ("COM_LOW_BAT_ACT", 2, "low battery: Land, not Return. Lab: to confirm"),
             ("COM_POS_LOW_ACT", 5, "low position accuracy: Land, not Return. Lab: to confirm"),
             ("COM_QC_ACT", 1, "quad-chute (VTOL only): Land, not Return. Lab: to confirm"),
             ("RTL_RETURN_ALT", 3.0, "if Return is ever entered: stay below the 5 m net. Lab: to confirm"),
             ("RTL_DESCEND_ALT", 2.0, "as RTL_RETURN_ALT. Lab: to confirm")]
    return rows


def write_airframe(path: Path, d: dict, rows, model: str, world: str, src_sha: str):
    lines = ["#!/bin/sh", "#", f"# @name Gazebo {model} (GENERATED by app/x500/gen_drone_model.py; do not edit)",
             "#", "# @type Quadrotor", "#",
             f"# Vehicle: {d['vehicle']}  (params sha256 {src_sha[:16]}). SITL ONLY.",
             "# Rotor i (solver w_i) = motor i = CA_ROTOR(i-1) = SIM_GZ_EC output i = Gazebo motorNumber i-1.", "",
             ". ${R}etc/init.d/rc.mc_defaults", "",
             "PX4_SIMULATOR=${PX4_SIMULATOR:=gz}", f"PX4_GZ_WORLD=${{PX4_GZ_WORLD:={world}}}",
             f"PX4_SIM_MODEL=${{PX4_SIM_MODEL:={model}}}", ""]
    for n, val, why in rows:
        sval = f"{val:.6g}" if isinstance(val, float) else str(val)
        lines.append(f"param set-default {n} {sval}")
    path.write_text("\n".join(lines) + "\n")


# ------------------------------------------------------------------ SDF

def composite_base_inertial(d: dict, rotor_mass: float, rotor_I: np.ndarray):
    """Base-link mass, CoM z and inertia so that base + 4 rotor links have the YAML mass and the YAML inertia
    about the composite CoM, with the composite CoM at the base_link origin."""
    m_total = d["mass"]
    m_b = m_total - 4 * rotor_mass
    z_b = -4 * rotor_mass * ROTOR_Z_FLU / m_b
    target = np.diag(d["inertia_diag"])

    def shift(mass, r):
        r = np.asarray(r, float)
        return mass * (r @ r * np.eye(3) - np.outer(r, r))

    rest = shift(m_b, [0, 0, z_b])
    for p in d["rotor_positions_frd"]:
        rest = rest + rotor_I + shift(rotor_mass, [p[0], -p[1], ROTOR_Z_FLU])
    I_b = target - rest
    return m_b, z_b, I_b


def composite_from_sdf(model: ET.Element) -> tuple[float, np.ndarray, np.ndarray]:
    """Total mass, CoM and inertia about the CoM of all links (link poses without rotation, as here)."""
    parts = []
    for link in model.findall("link"):
        lp = np.array([float(t) for t in (link.findtext("pose") or "0 0 0 0 0 0").split()[:3]])
        ine = link.find("inertial")
        ip = np.array([float(t) for t in (ine.findtext("pose") or "0 0 0 0 0 0").split()[:3]])
        I = ine.find("inertia")
        Im = np.array([[float(I.findtext("ixx", "0")), float(I.findtext("ixy", "0")), float(I.findtext("ixz", "0"))],
                       [float(I.findtext("ixy", "0")), float(I.findtext("iyy", "0")), float(I.findtext("iyz", "0"))],
                       [float(I.findtext("ixz", "0")), float(I.findtext("iyz", "0")), float(I.findtext("izz", "0"))]])
        parts.append((float(ine.findtext("mass")), lp + ip, Im))
    M = sum(p[0] for p in parts)
    c = sum(p[0] * p[1] for p in parts) / M
    Itot = sum(p[2] + p[0] * ((p[1] - c) @ (p[1] - c) * np.eye(3) - np.outer(p[1] - c, p[1] - c)) for p in parts)
    return M, c, Itot


def _set(el: ET.Element, tag: str, text) -> ET.Element:
    sub = el.find(tag)
    if sub is None:
        sub = ET.SubElement(el, tag)
    sub.text = text if isinstance(text, str) else repr(float(text))      # full double precision
    return sub


def build_sdf(px4: Path, d: dict, model_name: str) -> ET.ElementTree:
    src = Path(px4) / "Tools/simulation/gz/models/x500_base/model.sdf"
    tree = ET.parse(src)
    root = tree.getroot()
    model = root.find("model")
    model.set("name", model_name)
    rotors = {l.get("name"): l for l in model.findall("link") if l.get("name").startswith("rotor_")}
    r0 = rotors["rotor_0"].find("inertial")
    rotor_mass = float(r0.findtext("mass"))
    rI = r0.find("inertia")
    rotor_I = np.diag([float(rI.findtext(k)) for k in ("ixx", "iyy", "izz")])
    m_b, z_b, I_b = composite_base_inertial(d, rotor_mass, rotor_I)
    ine = model.find("link[@name='base_link']/inertial")
    _set(ine, "mass", m_b)
    _set(ine, "pose", f"0 0 {z_b!r} 0 0 0")
    I = ine.find("inertia")
    for (a, b), k in zip(((0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2)), ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")):
        _set(I, k, float(I_b[a, b]))
    base = model.find("link[@name='base_link']")
    for i, (p, s) in enumerate(zip(d["rotor_positions_frd"], d["rotor_directions"])):
        x, y = p[0], -p[1]                                   # FRD -> FLU
        link = rotors[f"rotor_{i}"]
        _set(link, "pose", f"{float(x)!r} {float(y)!r} {ROTOR_Z_FLU} 0 0 0")
        for uri in link.iter("uri"):
            if "prop_c" in (uri.text or ""):
                uri.text = re.sub(r"prop_c+w", "prop_ccw" if s > 0 else "prop_cw", uri.text)
        mb = base.find(f"visual[@name='5010_motor_base_{i}']")
        if mb is not None:
            _set(mb, "pose", f"{x:.12g} {y:.12g} .032 0 0 0")
    for i, s in enumerate(d["rotor_directions"]):
        pl = ET.SubElement(model, "plugin", {"filename": "gz-sim-multicopter-motor-model-system",
                                             "name": "gz::sim::systems::MulticopterMotorModel"})
        for tag, text in (("jointName", f"rotor_{i}_joint"), ("linkName", f"rotor_{i}"),
                          ("turningDirection", "ccw" if s > 0 else "cw"),
                          ("timeConstantUp", d["tau_up"]), ("timeConstantDown", d["tau_down"]),
                          ("maxRotVelocity", d["omega_max"]), ("motorConstant", d["kf_gz"]),
                          ("momentConstant", d["km"]), ("commandSubTopic", "command/motor_speed"),
                          ("motorNumber", str(i)), ("rotorDragCoefficient", d.get("rotor_drag", 0.0)),
                          ("rollingMomentCoefficient", d.get("rolling_moment", 0.0)),
                          ("rotorVelocitySlowdownSim", str(SLOWDOWN)),
                          ("motorType", "velocity")):
            _set(pl, tag, text)
    # Ground truth for the open-loop plant check (publishers only; no effect on the physics):
    # the base_link pose at the physics rate, and the rotor joint speeds (thrust = k (10 |joint vel|)^2).
    op = ET.SubElement(model, "plugin", {"filename": "gz-sim-odometry-publisher-system",
                                         "name": "gz::sim::systems::OdometryPublisher"})
    for tag, text in (("odom_publish_frequency", "250"), ("dimensions", "3"),
                      ("odom_topic", f"/model/{model_name}_0/odometry_gt")):
        _set(op, tag, text)
    jp = ET.SubElement(model, "plugin", {"filename": "gz-sim-joint-state-publisher-system",
                                         "name": "gz::sim::systems::JointStatePublisher"})
    for i in range(4):
        ET.SubElement(jp, "joint_name").text = f"rotor_{i}_joint"
    ET.indent(tree, space="  ")
    return tree


def build_world(px4: Path, d: dict, world: str) -> str:
    t = (Path(px4) / "Tools/simulation/gz/worlds/default.sdf").read_text()
    t = re.sub(r'<world name="default">', f'<world name="{world}">', t, count=1)
    t, n = re.subn(r"<gravity>[^<]*</gravity>", f"<gravity>0 0 -{d['gravity']}</gravity>", t, count=1)
    if n != 1 or f'<world name="{world}">' not in t:
        raise ValueError("default.sdf layout changed: world name or gravity not found")
    return t.replace("<world ", f"<!-- GENERATED by app/x500/gen_drone_model.py from PX4's default.sdf: "
                               f"world name and gravity changed -->\n  <world ", 1)


# ------------------------------------------------------------------ main


MOCAP_AIRFRAME_ID = 4098


def mocap_rows(cfg: dict) -> list[tuple[str, float, str]]:
    """Airframe rows of the arena variant (S2): mocap as external vision, GPS and magnetometer off, PX4's raw
    lockstep time on the DDS link. Values from the YAML px4_mocap block (each with its source)."""
    m = cfg["px4_mocap"]
    out = []
    for name, e in m.items():
        if name == "note":
            continue
        out.append((name, float(v(e)), f"S2 arena ({e.get('source', '?')}): {e.get('note', '')}"))
    return out


NET_THICK = 0.02


def build_arena_world(px4: Path, d: dict, cfg: dict, world: str) -> str:
    """PX4's default world with the YAML gravity and real-time factor, plus the arena nets: four side nets on the
    floor edges (7 x 8 m, origin at the centre) up to the ceiling net at net_height. Nets are thin static boxes
    with collision (a drone that reaches them is stopped, as by a real net)."""
    t = (Path(px4) / "Tools/simulation/gz/worlds/default.sdf").read_text()
    sx, sy = v(cfg["arena"]["size"])
    h = v(cfg["arena"]["net_height"])
    rtf = float(v(cfg["sitl"]["arena_rtf"]))
    t = re.sub(r'<world name="default">', f'<world name="{world}">', t, count=1)
    t, n1 = re.subn(r"<gravity>[^<]*</gravity>", f"<gravity>0 0 -{d['gravity']}</gravity>", t, count=1)
    t, n2 = re.subn(r"<real_time_factor>[^<]*</real_time_factor>", f"<real_time_factor>{rtf}</real_time_factor>", t,
                    count=1)
    if n1 != 1 or n2 != 1:
        raise ValueError("default.sdf layout changed: gravity or real_time_factor not found")
    boxes = [("net_east", (sx / 2, 0, h / 2), (NET_THICK, sy, h)), ("net_west", (-sx / 2, 0, h / 2), (NET_THICK, sy, h)),
             ("net_north", (0, sy / 2, h / 2), (sx, NET_THICK, h)), ("net_south", (0, -sy / 2, h / 2), (sx, NET_THICK, h)),
             ("net_ceiling", (0, 0, h), (sx, sy, NET_THICK))]
    links = []
    for name, (x, y, z), (a, b, c) in boxes:
        geo = f"<geometry><box><size>{a} {b} {c}</size></box></geometry>"
        links.append(f'      <link name="{name}"><pose>{x} {y} {z} 0 0 0</pose>'
                     f'<collision name="c">{geo}</collision>'
                     f'<visual name="v">{geo}<transparency>0.7</transparency>'
                     f'<material><ambient>0.2 0.2 0.2 0.3</ambient><diffuse>0.2 0.2 0.2 0.3</diffuse></material></visual>'
                     f'</link>')
    nets = ('    <model name="arena_nets"><static>true</static>\n' + "\n".join(links) + '\n    </model>\n')
    t = t.replace("</world>", nets + "  </world>", 1)
    return t.replace("<world ", f"<!-- GENERATED by app/x500/gen_drone_model.py: PX4's default.sdf with gravity "
                                f"{d['gravity']}, real_time_factor {rtf}, and the {sx} x {sy} m arena nets "
                                f"(ceiling {h} m). SITL only. -->\n  <world ", 1)


def generate(params: Path, px4: Path, out: Path) -> dict:
    cfg = load_params(params)
    sha = hashlib.sha256(Path(params).read_bytes()).hexdigest()
    d = derive(cfg)
    model = "x500_sniff" if d["vehicle"] == "sniff_mockup" else f"x500_{d['vehicle']}"
    world = f"{model}_test"
    # Airframe IDs (2026-12-02): PX4 SITL finds the ID by model name, then sources the first airframes/<ID>_* file,
    # so every installed vehicle needs its own pair. Default = the mockup's 4099 / 4098.
    ids = (cfg.get("meta") or {}).get("airframe_ids") or {}
    af_id, mocap_af_id = int(v(ids.get("test", AIRFRAME_ID))), int(v(ids.get("mocap", MOCAP_AIRFRAME_ID)))
    stock = Px4Stock(px4)
    st = stock_x500_authority(px4, stock)
    ours = px4_authority(d["rotor_positions_frd"], d["rotor_directions"], d["km"], d["f_max"], d["inertia_diag"])
    ratio = {a: st["authority"][a] / ours[a] for a in ("roll", "pitch", "yaw")}
    gains, gain_notes = initial_rate_gains(ratio, stock)
    tuning = {k: e for k, e in (cfg.get("px4_tuning") or {}).items() if k in RATE_GAINS + TUNING_EXTRA}
    unknown = sorted(set(cfg.get("px4_tuning") or {}) - set(tuning) - {"note"})
    if unknown:
        raise ValueError(f"px4_tuning: parameters the generator does not handle: {unknown}")
    gains.update({k: float(v(e)) for k, e in tuning.items()})
    rows = airframe_params(d, gains)
    tuned = set(tuning)
    rows = [(n, val, "S1 SITL tuning: " + str(tuning[n].get("note", "")) if n in tuned and isinstance(tuning[n], dict)
             else why) for n, val, why in rows]
    out = Path(out)
    (out / f"models/{model}").mkdir(parents=True, exist_ok=True)
    (out / "airframes").mkdir(parents=True, exist_ok=True)
    (out / "worlds").mkdir(parents=True, exist_ok=True)
    tree = build_sdf(px4, d, model)
    tree.write(out / f"models/{model}/model.sdf", encoding="unicode", xml_declaration=True)
    (out / f"models/{model}/model.config").write_text(
        f'<?xml version="1.0"?>\n<model>\n  <name>{model}</name>\n  <version>1.0</version>\n'
        f'  <sdf version="1.9">model.sdf</sdf>\n  <description>GENERATED by app/x500/gen_drone_model.py from '
        f'{Path(params).name} (sha256 {sha[:16]}); x500_base geometry, {d["vehicle"]} constants. SITL only.'
        f'</description>\n</model>\n')
    af = out / f"airframes/{af_id}_gz_{model}"
    write_airframe(af, d, rows, model, world, sha)
    (out / f"worlds/{world}.sdf").write_text(build_world(px4, d, world))
    arena = None
    if "px4_mocap" in cfg and "sitl" in cfg:
        mmodel, arena = f"{model}_mocap", "arena_7x8"
        (out / f"models/{mmodel}").mkdir(parents=True, exist_ok=True)
        build_sdf(px4, d, mmodel).write(out / f"models/{mmodel}/model.sdf", encoding="unicode", xml_declaration=True)
        (out / f"models/{mmodel}/model.config").write_text(
            (out / f"models/{model}/model.config").read_text().replace(f"<name>{model}</name>", f"<name>{mmodel}</name>"))
        mrows = rows + mocap_rows(cfg)
        write_airframe(out / f"airframes/{mocap_af_id}_gz_{mmodel}", d, mrows, mmodel, arena, sha)
        (out / f"worlds/{arena}.sdf").write_text(build_arena_world(px4, d, cfg, arena))
        rows_all = mrows
    else:
        rows_all = rows
    M, c, Itot = composite_from_sdf(tree.getroot().find("model"))
    table = ["| Parameter | Stock (gz x500, SITL) | Ours | Reason |", "|---|---|---|---|"]
    for n, val, why in rows_all:
        s = stock.value(n)
        if s is None or abs(float(s) - float(val)) > 1e-9:
            table.append(f"| `{n}` | {'—' if s is None else f'{s:g}'} | {val:g} | {why} |")
    (out / "params_table.md").write_text("\n".join(table) + "\n")
    summary = {"label": "GENERATED; SITL only", "params_file": str(params), "params_sha256": sha,
               "model": model, "world": world, "airframe": af.name, "derived": d,
               "sdf_composite": {"mass": M, "com": c.tolist(), "inertia": Itot.tolist()},
               "authority_rad_s2_per_unit": {"ours": ours, "stock_x500": st["authority"]},
               "stock_x500": {k: st[k] for k in ("mass", "inertia", "hover_output", "slope_N_per_unit", "ct_param")},
               "gain_ratio_stock_over_ours": ratio, "gains": gains, "gain_notes": gain_notes,
               "params": [{"name": n, "value": val, "stock": stock.value(n), "reason": why} for n, val, why in rows],
               "arena": None if arena is None else {"model": f"{model}_mocap", "world": arena,
                                                    "airframe": f"{mocap_af_id}_gz_{model}_mocap",
                                                    "extra_params": [{"name": n, "value": val, "stock": stock.value(n),
                                                                      "reason": why} for n, val, why in mocap_rows(cfg)]}}
    (out / "summary.json").write_text(json.dumps(summary, indent=1, default=float))
    return summary


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--params", default=str(HERE / "params/sniff_mockup.yaml"))
    ap.add_argument("--px4", default=str(DEFAULT_PX4))
    ap.add_argument("--out", default=str(HERE / "gen"))
    a = ap.parse_args(argv)
    s = generate(Path(a.params), Path(a.px4), Path(a.out))
    d = s["derived"]
    print(f"model {s['model']}, airframe {s['airframe']}, world {s['world']}")
    print(f"f_max {d['f_max']:.4f} N, kf_gz {d['kf_gz']:.6e}, hover {d['hover_thrust_per_rotor']:.4f} N/rotor "
          f"({d['hover_thrust_normalized']:.4f} normalized, {d['hover_omega']:.1f} rad/s), T/W {d['thrust_to_weight']:.2f}")
    print("SDF composite mass", round(s["sdf_composite"]["mass"], 9), "inertia diag",
          np.round(np.diag(s["sdf_composite"]["inertia"]), 9).tolist())
    print("authority ours", {k: round(v_, 3) for k, v_ in s["authority_rad_s2_per_unit"]["ours"].items()},
          "stock", {k: round(v_, 3) for k, v_ in s["authority_rad_s2_per_unit"]["stock_x500"].items()})
    print("gain notes", json.dumps(s["gain_notes"], default=float))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
