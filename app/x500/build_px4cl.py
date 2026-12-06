"""Build the PSO validation tool for PX4CL_CONFIG (S5b), float arithmetic, 10 particles x 40 iterations, one binary
per weight set (PX4CL_W 1..6). --half: the bit-accurate half C model instead (S6 arithmetic check), built as
app/kria-pynq/validate_hw_run.build("half") builds the 12-state one: HW_ARITH_CSIM + HW_MODEL_HALF_CSIM, volatile
removed from a header copy (the C++ half emulation has no volatile operators), the Xilinx fpo bit-accurate library. Overrides of _n_S / _maxiter go into an isolated header copy, as
app/kria-pynq/validate_hw_run.build() does; the HLS sources are never edited. PX4CL_W comes from the command line
(config.hpp guards it with #ifndef).
--point NAME (H0, 2026-12-04): the model point's constants (params/px4cl_points/NAME.json) are patched into the
isolated copy of models/hls_px4cl.hpp (patch_header); the default point mockup_s5a leaves it byte-identical. The
binary name carries the point unless it is the default.
--clamp axis (H1, 2026-12-04): the horizontal acceleration clamp of the hardware model. The header's disc clamp
(|a_cmd,xy| <= a_xy_max, rescaled with a sqrt and a division) is replaced, in the isolated copy only, by a per-axis
clamp at +-a_xy_max / sqrt 2 (comparisons only; the box lies inside the disc; S5b reply, HLS note). Neither binds in
the validated range. Default `disc` keeps the S5b/S6/H0 binaries; `axis` binaries carry the suffix _axis.
--evaluator engine (H1): link the board engine's interleaved evaluator (hw/hls/px4cl_engine/eval_multi.cpp, frozen
from proto_arc) instead of the deployed one in hls_pso.cpp: hls_pso.o is compiled as usual and its
evaluateFitnessAndDetectLocalBest is made a weak symbol (objcopy), so the linker takes eval_multi.cpp's (checked in
the link map). Header set: engine_headers() (volatile removed, model_pipe.hpp). Suffix _engine.

    /usr/bin/python3 app/x500/build_px4cl.py [--w 1 2 ...] [--half] [--point mockup_s5a]
"""

from __future__ import annotations

import argparse
from pathlib import Path
import re
import shutil
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
import px4cl_model as M  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
SRC = REPO / "hw/hls/source"
BUILD = REPO / "hw/hls/nmpc_solver_validate_build"
ENGINE = REPO / "hw/hls/px4cl_engine"
EVALUATORS = ("deployed", "engine")
EVAL_SYMBOL = "evaluateFitnessAndDetectLocalBest"
XILINX = Path("/tools/Xilinx/2025.2")


DEFAULT_POINT = "mockup_s5a"
CLAMPS = ("disc", "axis")
_CLAMP_DISC = ("    n2 = cx * cx + cy * cy;", "    if (n2 > a_xy_max_sq) {", "        scale = a_xy_max / sqrt((float)n2);",
               "        cx = cx * scale;", "        cy = cy * scale;", "    }")


# Option 2 (X500 re-tuning, pre-registered in .copilot/chats/2026-12-05-claude-x500-reply-g-option2-prereg.md, T4 replaced
# by T4' at the user's request before any tuning run, .copilot/chats/2026-12-05-claude-to-claude-x500-go-option2-g3.md):
# PX4CL_W 7-12 = T0-T5, added to the isolated config.hpp copy only and only for those W (W1-W6 copies stay byte-identical).
# (Q x, y, z; Qf x, y, z; R; a_x/a_y box per axis): 10 deg box g tan 10 / sqrt 2 = 1.2233, 8 deg = 0.9749.
O2_SETS = {
    7: ("T0", (1, 1, 1), (30, 30, 30), 0.0, 1.2233),      # W3 itself (anchor, not selectable)
    8: ("T1", (1, 1, 1), (30, 30, 30), 0.0, 0.9749),
    9: ("T2", (1, 1, 1), (10, 10, 10), 0.0, 0.9749),
    10: ("T3", (1, 1, 1), (100, 100, 100), 0.0, 0.9749),
    11: ("T4'", (3, 3, 3), (30, 30, 30), 0.0, 0.9749),    # replaces T4 (R = 1 LSB), user's change 2026-12-05
    12: ("T5", (1, 1, 3), (30, 30, 90), 0.0, 0.9749),
    # (c), the rate-window study (handoff 2026-12-05-claude-to-claude-x500-go-s-and-c.md section 3): T1 with a wider x/y
    # du_max (normalized with the x500_est_h0 box 0.778 m/s = 100): 0.2 m/s per stage = 25.714, 0.4 = 51.429. C0 and C3
    # use W8 (T1, du_max 12.5 = 0.0972 m/s per stage, as now); C4 uses W13 with the node's reference start.
    13: ("C1/C4", (1, 1, 1), (30, 30, 30), 0.0, 0.9749, 25.714),
    14: ("C2", (1, 1, 1), (30, 30, 30), 0.0, 0.9749, 51.429),
}
DU_XY_DEFAULT = 12.5


def o2_config(text: bytes) -> bytes:
    """config.hpp with PX4CL_W 7-12 (O2_SETS) and the a_x/a_y box as PX4CL_AXY_BOX (1.2233 unless the set says so)."""
    nl = b"\r\n" if b"\r\n" in text else b"\n"
    anchor = b"    #ifndef PX4CL_W" + nl + b"    #define PX4CL_W 1" + nl + b"    #endif" + nl
    if text.count(anchor) != 1:
        raise ValueError("config.hpp: PX4CL_W default not found")
    box = [b"    #if PX4CL_W == %d" % w if i == 0 else b"    #elif PX4CL_W == %d" % w for i, w in enumerate(O2_SETS)]
    box = nl.join(f"{b.decode()}{nl.decode()}    #define PX4CL_AXY_BOX {v[4]}{nl.decode()}    #define PX4CL_DU_XY "
                  f"{v[5] if len(v) > 5 else DU_XY_DEFAULT}".encode() for b, v in zip(box, O2_SETS.values()))
    text = text.replace(anchor, anchor + box + nl + b"    #else" + nl + b"    #define PX4CL_AXY_BOX 1.2233" + nl
                        + f"    #define PX4CL_DU_XY {DU_XY_DEFAULT}".encode() + nl + b"    #endif" + nl)
    du = b"    const _hw_top_real  _du_max[] =  {12.5, 12.5, 16.6666667};"
    if text.count(du) != 1:
        raise ValueError("config.hpp: the PX4CL _du_max line was not found exactly once")
    text = text.replace(du, b"    const _hw_top_real  _du_max[] =  {PX4CL_DU_XY, PX4CL_DU_XY, 16.6666667};")
    for old, new in ((b" 1.2233, 1.2233,", b" PX4CL_AXY_BOX, PX4CL_AXY_BOX,"),
                     (b" -1.2233, -1.2233,", b" -PX4CL_AXY_BOX, -PX4CL_AXY_BOX,")):
        if text.count(old) != 1:
            raise ValueError(f"config.hpp: {old!r} found {text.count(old)} times")
        text = text.replace(old, new)
    last = b"#elif PX4CL_W == 6"
    i = text.index(last)
    j = text.index(b"#endif", i)
    blocks = b""
    for w, (name, q, qf, r, *_rest) in O2_SETS.items():
        blocks += (b"#elif PX4CL_W == %d" % w + nl
                   + f"    // option 2 {name}".encode() + nl
                   + f"    const _hw_top_real  _Q[] =  {{{q[0]}, {q[1]}, {q[2]}, 0, 0, 0, 0, 0, 0, 0, 0, 0}};".encode() + nl
                   + f"    const _hw_top_real  _Qf[] =  {{{qf[0]}, {qf[1]}, {qf[2]}, 0, 0, 0, 0, 0, 0, 0, 0, 0}};".encode() + nl
                   + f"    const _hw_top_real  _R[] =  {{{r}, {r}, {r}}};".encode() + nl)
    return text[:j] + blocks + text[j:]


RNGS = ("crand", "hw")
# G3b (2026-12-05): dump = each solve's per-iteration global best (local_bestfitness[k], as the PL writes bestfitness)
# on stderr as "F k value", from a patched copy of hls_pso.cpp in the build folder (hw/hls/source is never edited; the
# default build compiles the original). Only the print is added, behind PX4CL_DUMP_FITNESS.
_DETECT_CALL = "\t\tdetectGlobalMinimum(\n\t\t\tf_ind,\n\t\t\tlocal_bestfitness,\n\t\t\tglobal_min,\n\t\t\tk,\n\t\t\ty\n\t\t);\n"
_DUMP = ("#ifdef PX4CL_DUMP_FITNESS\n\t\tfprintf(stderr, \"F %u %.9g\\n\", k, (double)local_bestfitness[k]);\n"
         "\t\tif (k == _pso_maxiter - 1) fflush(stderr);\n#endif\n")


def dump_source(out_dir: Path) -> Path:
    text = (SRC / "src/hls_pso.cpp").read_text()
    if text.count(_DETECT_CALL) != 1:
        raise ValueError("hls_pso.cpp: the execute() detectGlobalMinimum call was not found exactly once")
    dst = out_dir / "hls_pso_dump.cpp"
    dst.write_text("#include <cstdio>\n" + text.replace(_DETECT_CALL, _DETECT_CALL + _DUMP))
    return dst
# G2 (2026-12-05): rng "hw" = the PL's generator in place of C rand(): -DSYNTH_RAND makes hls_pso.cpp's rand_real() draw
# from pseudoRand_gen<_pso_hw_real> (hls_pseudorand.hpp; _pso_hw_real is rand_wrapper's own output type
# ap_fixed<32,17,AP_RND_INF,AP_SAT_SYM}, so the values are bit-identical to the PL stream, app/x500/g_rng.py). In the
# isolated header copy only, the generator's constructor skips GRNG_SKIP draws (environment) = solves since programming
# x 60 750, so one binary serves any starting offset.
_RNG_CTOR = "pseudoRand_gen()\n{}"
_RNG_CTOR_SKIP = ("pseudoRand_gen()\n{\n    const char *skip = getenv(\"GRNG_SKIP\");  // G2 header copy only\n"
                  "    for (unsigned long n = skip ? strtoul(skip, 0, 10) : 0; n > 0; n--) {\n"
                  "        this->aux_rand_num();\n"
                  "        if (this->core_index < __pseudoRand_mem_size-1) this->core_index++;\n"
                  "        else { this->core_index = 0; flag = !flag; }\n    }\n}")


def _tag(point: str, clamp: str, evaluator: str = "deployed", rng: str = "crand", dump: bool = False,
         box_scale: float | None = None) -> str:
    return (("" if point == DEFAULT_POINT else f"_{point}") + ("" if clamp == "disc" else f"_{clamp}")
            + ("" if evaluator == "deployed" else f"_{evaluator}") + ("" if rng == "crand" else f"_{rng}rng")
            + ("_dump" if dump else "") + ("" if box_scale is None else f"_box{box_scale:g}"))


def shift_box(text: bytes, w: int, scale: float) -> bytes:
    """Consistency rule v2 (2026-12-06, go-rule-v2-real-link section 2.2): the o2_config'd config.hpp with W's a_x/a_y
    box multiplied by `scale` (the edge test re-evaluates a plan with the box at 1.001 x or 0.999 x). Isolated copy only."""
    nl = b"\r\n" if b"\r\n" in text else b"\n"
    box = O2_SETS[w][4]
    for head in (b"    #if PX4CL_W == %d" % w, b"    #elif PX4CL_W == %d" % w):
        old = head + nl + f"    #define PX4CL_AXY_BOX {box}".encode()
        if text.count(old) == 1:
            return text.replace(old, head + nl + f"    #define PX4CL_AXY_BOX {box * scale:.9g}".encode())
    raise ValueError(f"config.hpp: the PX4CL_AXY_BOX line of W{w} was not found exactly once")


def binary(w: int, half: bool = False, point: str = DEFAULT_POINT, clamp: str = "disc",
           evaluator: str = "deployed", rng: str = "crand", dump: bool = False, box_scale: float | None = None) -> Path:
    return BUILD / (f"validate_{'half' if half else 'float'}_px4cl_W{w}_maxiter40_n_S10"
                    f"{_tag(point, clamp, evaluator, rng, dump, box_scale)}")


def model_header(point: str, clamp: str) -> bytes:
    """models/hls_px4cl.hpp of the source with the point's constants and the clamp (bytes, line ends kept)."""
    d = M.load_point(point)
    text = patch_header((SRC / "include/models/hls_px4cl.hpp").read_bytes().decode(), d)
    return (axis_clamp(text, d["a_xy_max"]) if clamp == "axis" else text).encode()


def _set_sizes(cfg: Path, n_s: int, maxiter: int) -> None:
    text = cfg.read_bytes()
    for name, value in (("_n_S", n_s), ("_maxiter", maxiter)):
        text, count = re.subn(rb"(#define %s[ \t]+)\S+" % name.encode(), rb"\g<1>%d" % value, text)
        if count != 1:
            raise ValueError(f"config.hpp defines {name} {count} times")
    cfg.write_bytes(text)


def engine_headers(out: Path, point: str, clamp: str = "axis", n_s: int = 10, maxiter: int = 40,
                   w: int | None = None) -> tuple[Path, Path]:
    """The board engine's two header sets under `out` (as proto_arc/build_engine_overlay.sh + gen_headers.sh make them
    for the sniffbot): cfg/include = source/include with the model point, the clamp, _n_S and _maxiter (the four
    deployed IPs); eval/include = the same with `volatile` removed and models/model_pipe.hpp, the model renamed
    __model_pipe with every `#pragma HLS` line deleted (eval_multi.cpp). Only these differences are allowed."""
    cfg, ev = out / "cfg/include", out / "eval/include"
    shutil.rmtree(out, ignore_errors=True)
    shutil.copytree(SRC / "include", cfg)
    (cfg / "models/hls_px4cl.hpp").write_bytes(model_header(point, clamp))
    _set_sizes(cfg / "config.hpp", n_s, maxiter)
    if w in O2_SETS:                     # W8 board rebuild (2026-12-05): the option 2 / (c) sets, as in the C-model copy
        (cfg / "config.hpp").write_bytes(o2_config((cfg / "config.hpp").read_bytes()))
    shutil.copytree(cfg, ev)
    for f in ev.rglob("*.hpp"):
        f.write_bytes(re.sub(rb"\bvolatile ", b"", f.read_bytes()))
    src = (cfg / "models/hls_px4cl.hpp").read_bytes()
    pipe = re.sub(rb"(?m)^[ \t]*#pragma HLS[^\n]*\n", b"", src)
    pipe = re.sub(rb"\bvolatile ", b"", pipe).replace(b"HLS_PX4CL_HPP", b"HLS_PX4CL_PIPE_HPP")
    pipe, n = re.subn(rb">void __model\(", b">void __model_pipe(", pipe)
    if n != 1:
        raise ValueError("model_pipe: __model( found %d times" % n)
    (ev / "models/model_pipe.hpp").write_bytes(pipe)
    # Guard (as gen_headers.sh): model_pipe differs from the model only in pragma lines, volatile, guard, name.
    back = pipe.replace(b"HLS_PX4CL_PIPE_HPP", b"HLS_PX4CL_HPP").replace(b">void __model_pipe(", b">void __model(")
    if back != re.sub(rb"\bvolatile ", b"", re.sub(rb"(?m)^[ \t]*#pragma HLS[^\n]*\n", b"", src)):
        raise ValueError("model_pipe.hpp differs from hls_px4cl.hpp beyond pragmas")
    return cfg, ev


def axis_clamp(text: str, a_xy_max: float) -> str:
    """Replace the disc clamp (sqrt + division) by the per-axis clamp at +-a_xy_max / sqrt 2. Line ends are kept."""
    nl = "\r\n" if "\r\n" in text else "\n"
    old = nl.join(_CLAMP_DISC) + nl
    if text.count(old) != 1:
        raise ValueError("hls_px4cl.hpp: the disc clamp block not found exactly once")
    new = nl.join(("    // Per-axis clamp at +-a_xy_max / sqrt 2 (H1, app/x500/build_px4cl.py --clamp axis): comparisons only, no",
                   "    // sqrt or division; the box lies inside the a_xy_max disc. Never binding in the validated range.",
                   "    if (cx > a_axis_max)", "        cx = a_axis_max;", "    if (cx < a_axis_min)", "        cx = a_axis_min;",
                   "    if (cy > a_axis_max)", "        cy = a_axis_max;", "    if (cy < a_axis_min)", "        cy = a_axis_min;")) + nl
    text = text.replace(old, new)
    decl = "    _model_real ux, uy, uz, ex, ey, ez, cx, cy, cz, n2, scale;"
    if text.count(decl) != 1:
        raise ValueError("hls_px4cl.hpp: the local declarations not found exactly once")
    text = text.replace(decl, "    _model_real ux, uy, uz, ex, ey, ez, cx, cy, cz;")
    m = re.search(r"    const _model_real a_xy_max_sq = [^;]+;[^\r\n]*" + re.escape(nl), text)
    if not m:
        raise ValueError("hls_px4cl.hpp: a_xy_max_sq not found")
    b = a_xy_max / 2 ** 0.5
    ins = (f"    const _model_real a_axis_max = {_num(b)};   // m/s^2, a_xy_max / sqrt 2 (per-axis clamp){nl}"
           f"    const _model_real a_axis_min = {_num(-b)};{nl}")
    text = text[:m.end()] + ins + text[m.end():]
    if "sqrt" in re.sub(r"//[^\n]*", "", text):
        raise ValueError("hls_px4cl.hpp: a sqrt call remains after the per-axis clamp")
    return text


def _num(x: float) -> str:
    """A constant as the header writes it: up to 8 significant digits, always with a decimal point."""
    t = f"{float(x):.8g}"
    return t if ("." in t or "e" in t) else t + ".0"


def patch_header(text: str, d: dict) -> str:
    """Set the model point's constants in the text of models/hls_px4cl.hpp. Each constant must occur exactly once."""
    g = d["gains"]
    if float(g.get("Kd_z", 0.0)) != 0.0:
        raise ValueError("the header has no Kd_z term: a point with Kd_z != 0 needs a header change")
    vals = {"vxy_per_unit": d["v_xy_box"] / 100.0, "vz_per_unit": d["v_z_box"] / 100.0,
            "kp_xy": g["Kp_xy"], "kv_xy": g["Kv_xy"], "kd_xy": g["Kd_xy"], "kp_z": g["Kp_z"], "kv_z": g["Kv_z"],
            "inv_tau_xy": 1.0 / d["tau_xy"], "a_xy_max": d["a_xy_max"], "a_xy_max_sq": d["a_xy_max"] ** 2,
            "a_z_up": d["a_z_up"], "a_z_dn": -d["a_z_dn"]}
    for name, v in vals.items():
        text, n = re.subn(r"(const _model_real %s = )[-0-9.eE+]+;" % name, lambda m: m.group(1) + _num(v) + ";", text)
        if n != 1:
            raise ValueError(f"hls_px4cl.hpp: {name} found {n} times")
    for axis, key in (("vxy", "v_xy_box"), ("vz", "v_z_box")):
        text, n = re.subn(r"(const _model_real %s_per_unit = [^;]+;\s+// m/s per normalized unit \()[0-9.]+( / 100\))"
                          % axis, lambda m: f"{m.group(1)}{d[key]:g}{m.group(2)}", text)
        if n != 1:
            raise ValueError(f"hls_px4cl.hpp: the {axis} comment found {n} times")
    text, n = re.subn(r"(// 1 / )[0-9.]+( s)", lambda m: f"{m.group(1)}{d['tau_xy']:.3f}{m.group(2)}", text)
    if n != 1:
        raise ValueError("hls_px4cl.hpp: the 1 / tau comment found %d times" % n)
    if d["name"] != DEFAULT_POINT:
        note = (f"// MODEL POINT {d['name']} (constants patched by app/x500/build_px4cl.py from "
                "params/px4cl_points; the comments below describe the mockup point)")
        text, n = re.subn(r"(#define HLS_PX4CL_HPP)(\r?\n)", lambda m: m.group(1) + m.group(2) + note + m.group(2),
                          text, count=1)
        if n != 1:
            raise ValueError("hls_px4cl.hpp: include guard not found")
    return text


def build(w: int, n_s: int = 10, maxiter: int = 40, half: bool = False, point: str = DEFAULT_POINT,
          clamp: str = "disc", evaluator: str = "deployed", rng: str = "crand", dump: bool = False,
          box_scale: float | None = None) -> Path:
    if clamp not in CLAMPS or evaluator not in EVALUATORS or rng not in RNGS:
        raise ValueError(f"clamp {clamp!r} / evaluator {evaluator!r} / rng {rng!r}")
    if box_scale is not None and (w not in O2_SETS or evaluator != "deployed" or rng != "crand" or dump):
        raise ValueError("box_scale: deployed evaluator, crand, no dump, W in O2_SETS only")
    if (rng == "hw" or dump) and evaluator != "deployed":
        raise ValueError("rng hw / dump are built with the deployed evaluator only")
    BUILD.mkdir(parents=True, exist_ok=True)
    tag = _tag(point, clamp, evaluator, rng, dump, box_scale)
    if evaluator == "engine":
        _, inc = engine_headers(BUILD / f"engine_px4cl{'_half' if half else ''}_W{w}_n_S{n_s}_maxiter{maxiter}{tag}",
                                point, clamp, n_s, maxiter, w)
    else:
        inc = BUILD / f"include_px4cl{'_half' if half else ''}_n_S{n_s}_maxiter{maxiter}{tag}"
        shutil.rmtree(inc, ignore_errors=True)
        shutil.copytree(SRC / "include", inc)
        (inc / "models/hls_px4cl.hpp").write_bytes(model_header(point, clamp))
        _set_sizes(inc / "config.hpp", n_s, maxiter)
        if w in O2_SETS:
            (inc / "config.hpp").write_bytes(o2_config((inc / "config.hpp").read_bytes()))
        if box_scale is not None:
            (inc / "config.hpp").write_bytes(shift_box((inc / "config.hpp").read_bytes(), w, box_scale))
        if rng == "hw":
            hp = inc / "hls_pseudorand.hpp"
            text = hp.read_bytes().decode().replace("\r\n", "\n")
            if text.count(_RNG_CTOR) != 1:
                raise ValueError("hls_pseudorand.hpp: constructor not found")
            hp.write_text(text.replace(_RNG_CTOR, _RNG_CTOR_SKIP).replace("#include <iomanip>", "#include <iomanip>\n#include <cstdlib>", 1))
    flags, libs = [], []
    if half:
        for name in ("hls_system.hpp", "models/hls_px4cl.hpp"):
            path = inc / name
            path.write_bytes(re.sub(rb"\bvolatile ", b"", path.read_bytes()))
        flags = ["-DHW_ARITH_CSIM", "-DUSE_FAST_SIN_COS", "-DHW_MODEL_HALF_CSIM"]
        fpo = XILINX / "lnx64/tools/fpo_v7_1"
        libs = [f"-L{fpo}", "-lIp_floating_point_v7_1_bitacc_cmodel", "-Wl,--disable-new-dtags", f"-Wl,-rpath,{fpo}"]
    out = binary(w, half, point, clamp, evaluator, rng, dump, box_scale)
    sources = [SRC / "src" / f for f in ("main_hls_validate.cpp", "hls_pso.cpp", "aux_functions.cpp",
                                          "hls_nonlinear_solver.cpp")]
    base = ["g++", "-std=c++11", "-O0", "-w", "-D__VITIS__", "-DPSO_CONFIG", "-DPX4CL_CONFIG", f"-DPX4CL_W={w}",
            "-DPROTO_II=8", f"-I{inc}", f"-I{inc / 'models'}", f"-I{XILINX / 'Vitis/include'}", *flags,
            *(["-DSYNTH_RAND"] if rng == "hw" else [])]
    if dump:
        sources[1] = dump_source(inc)
        base.append("-DPX4CL_DUMP_FITNESS")
    if evaluator == "deployed":
        subprocess.run([*base, "-o", str(out), *map(str, sources), *libs], check=True)
        return out
    objs = []
    for src in [*sources, ENGINE / "eval_multi.cpp"]:
        o = out.parent / f"{out.name}.{src.stem}.o"
        subprocess.run([*base, "-c", "-o", str(o), str(src)], check=True)
        objs.append(o)
    sym = [ln.split()[-1] for ln in subprocess.run(["nm", str(objs[1])], capture_output=True, text=True,
                                                    check=True).stdout.splitlines()
           if ln.split()[-1:] and EVAL_SYMBOL in ln.split()[-1] and " T " in ln]
    if len(sym) != 1:
        raise RuntimeError(f"hls_pso.o: {EVAL_SYMBOL} defined {len(sym)} times")
    subprocess.run(["objcopy", f"--weaken-symbol={sym[0]}", str(objs[1])], check=True)
    mp = out.with_suffix(".map")
    subprocess.run(["g++", "-o", str(out), *map(str, objs), f"-Wl,-Map,{mp}", *libs], check=True)
    # The single definition left in the binary must lie in eval_multi.o's .text (from the link map).
    defs = [ln.split() for ln in subprocess.run(["nm", str(out)], capture_output=True, text=True,
                                                check=True).stdout.splitlines() if ln.endswith(" " + sym[0])]
    rng = [(int(f[1], 16), int(f[1], 16) + int(f[2], 16)) for f in (ln.split() for ln in mp.read_text().splitlines())
           if len(f) == 4 and f[0] == ".text" and f[3].endswith(".eval_multi.o")]
    if len(defs) != 1 or len(rng) != 1 or not rng[0][0] <= int(defs[0][0], 16) < rng[0][1]:
        raise RuntimeError(f"the evaluator was not taken from eval_multi.cpp: {defs}, eval_multi .text {rng}")
    for o in objs:
        o.unlink()
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--w", type=int, nargs="+", default=[1, 2, 3, 4, 5, 6])
    ap.add_argument("--half", action="store_true")
    ap.add_argument("--point", default=DEFAULT_POINT)
    ap.add_argument("--clamp", default="disc", choices=CLAMPS)
    ap.add_argument("--evaluator", default="deployed", choices=EVALUATORS)
    ap.add_argument("--rng", default="crand", choices=RNGS, help="G2: hw = the PL generator (SYNTH_RAND, GRNG_SKIP)")
    ap.add_argument("--dump", action="store_true", help="G3b: per-iteration global best on stderr (patched copy)")
    ap.add_argument("--box-scale", type=float, default=None,
                    help="rule v2: the a_x/a_y box x this factor (1.001 / 0.999; W in O2_SETS, deployed evaluator)")
    ap.add_argument("--engine-headers", metavar="OUT", default=None,
                    help="only write the board engine's header sets (cfg/, eval/) under OUT (clamp axis, 10 x 40)")
    a = ap.parse_args(argv)
    if a.engine_headers:
        w = a.w[0] if len(a.w) == 1 else None          # a single --w selects that set's config patch (W >= 7)
        for d in engine_headers(Path(a.engine_headers).resolve(), a.point, "axis", w=w):
            print(d)
        return 0
    for w in a.w:
        print(build(w, half=a.half, point=a.point, clamp=a.clamp, evaluator=a.evaluator, rng=a.rng, dump=a.dump,
                    box_scale=a.box_scale))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
