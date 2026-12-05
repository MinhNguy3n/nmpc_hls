"""G3a (X500 HIL, handoff 2026-12-05-claude-to-claude-x500-go-option2-g3.md section 4): inputs and the source copy for
the C/RTL cosim of the three particle IPs (hw/hls/px4cl_engine/g3a/). Bench, offline.

  data     g3a/data.txt: the four H1 cosim records (h1_cosim_records.py: sample indices 0, 50, 99 and the box-edge
           record). Per record, all as raw ap_fixed<32,17> words: u_curr, last_best (= the warm start), x (= call 0's
           particles: useq, warm start, noisy warm starts), y (= call 1's particles), v (uniform +-_max_v, seed 11 + r),
           global_min (= particle 0 of x), find (the half C model cost of each x particle is not needed: uniform 0..1,
           seed 21 + r, with one tie), and 1 500 words of the PL stream (g_rng, draws 60 750 r + 1 000 onwards).
  copy     g3a/src/hls_pso.cpp and g3a/include/: copies of source/src/hls_pso.cpp and px4cl_engine/gen/cfg/include in
           which every `#ifdef __SYNTHESIS__` reads `#if defined(__SYNTHESIS__) || defined(G3A_PORTS)` and every
           `#ifndef __SYNTHESIS__` reads `#if !defined(__SYNTHESIS__) && !defined(G3A_PORTS)`. Only the C-simulation side
           sets G3A_PORTS (initializeParticles_set then has the synthesized signature, stream port included). Under
           synthesis the copy preprocesses to exactly the original (checked: g3a/preprocessed_diff.txt).

    /usr/bin/python3 -s app/x500/g3a_data.py data copy
"""

from __future__ import annotations

import argparse
from pathlib import Path
import re
import shutil
import subprocess
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_s5b as A5  # noqa: E402
import arith_check_px4cl as AP  # noqa: E402
import g_rng as G  # noqa: E402
import h1_cosim_records as H1R  # noqa: E402

ENG = HERE.parents[1] / "hw/hls/px4cl_engine"
G3A = ENG / "g3a"
SRC = HERE.parents[1] / "hw/hls/source"
XILINX = Path("/tools/Xilinx/2025.2")
S, NH, NU = 10, 25, 3


def word(v) -> str:
    """ap_fixed<32,17,AP_RND_INF,AP_SAT_SYM> raw word of v (round half away from zero, saturate symmetric)."""
    q = np.sign(v) * np.floor(np.abs(np.asarray(v, float)) * 32768 + 0.5)
    q = np.clip(q, -(2 ** 31 - 1), 2 ** 31 - 1).astype(np.int64)
    return " ".join(f"{int(x) & 0xFFFFFFFF:08x}" for x in np.ravel(q))


def u_curr_of(run: str, k: int) -> np.ndarray:
    so = A5.unpack_solves(np.load(AP.LOGS / run / "solves.npz")["a"], NU)
    i = int(np.where(so["k"][:, 0] == k)[0][0])
    return so["u_curr"][i]


def data() -> Path:
    recs = H1R.records()
    lines = [str(len(recs))]
    for r, rec in enumerate(recs):
        rng_v, rng_f = np.random.default_rng(11 + r), np.random.default_rng(21 + r)
        x, y = np.asarray(rec["c0"]), np.asarray(rec["c1"])
        find = rng_f.uniform(0, 1, S)
        find[3] = find[7]                                        # one tie: detect must keep the first
        stream = G.to_word(G.raw(2 * S * NH * NU, 60750 * r + 1000))
        lines += [word(u_curr_of(rec["run"], rec["k"])), word(x[1]), word(x), word(y),
                  word(rng_v.uniform(-30, 30, x.shape)), word(x[0]), word(find),
                  " ".join(f"{int(w) & 0xFFFFFFFF:08x}" for w in stream)]
    G3A.mkdir(parents=True, exist_ok=True)
    out = G3A / "data.txt"
    out.write_text("\n".join(lines) + "\n")
    return out


def _guards(text: str) -> str:
    text, n1 = re.subn(r"^([ \t]*)#ifdef __SYNTHESIS__\b", r"\1#if defined(__SYNTHESIS__) || defined(G3A_PORTS)", text,
                       flags=re.M)
    text, n2 = re.subn(r"^([ \t]*)#ifndef __SYNTHESIS__\b", r"\1#if !defined(__SYNTHESIS__) && !defined(G3A_PORTS)", text,
                       flags=re.M)
    return text, n1 + n2


def copy() -> dict:
    shutil.rmtree(G3A / "include", ignore_errors=True)
    shutil.copytree(ENG / "gen/cfg/include", G3A / "include")
    (G3A / "src").mkdir(parents=True, exist_ok=True)
    counts = {}
    # only inside the two initialization functions (definitions, and their declarations): execute() and the other IPs
    # keep their guards (execute() would otherwise pass the port to the C-simulation update wrapper)
    spans = {"hls_pso.cpp": (("void initializeParticles_set(", "void rand_real("),
                             ("void initializeParticlesWithDuConstrains(", "void  initializeParticles(")),
             "hls_pso.hpp": (("void initializeParticles_set(", ");"), ("void initializeParticlesWithDuConstrains(", ");"))}
    for src, dst in ((SRC / "src/hls_pso.cpp", G3A / "src/hls_pso.cpp"),
                     (ENG / "gen/cfg/include/hls_pso.hpp", G3A / "include/hls_pso.hpp")):
        text, n = src.read_bytes().decode(), 0
        for a, b in spans[dst.name]:
            if text.count(a) != 1:
                raise SystemExit(f"{src.name}: {a!r} found {text.count(a)} times")
            i = text.index(a)
            j = text.index(b, i + len(a))
            part, k = _guards(text[i:j])
            text, n = text[:i] + part + text[j:], n + k
        if dst.name == "hls_pso.cpp":                 # execute() (the software PSO) is not needed by the testbench
            i = text.index("int execute(")
            j = text.index("\treturn k;\n}\n", i) + len("\treturn k;\n}\n")
            text = text[:i] + "#ifndef G3A_PORTS\n" + text[i:j] + "#endif // G3A_PORTS\n" + text[j:]
        dst.write_bytes(text.encode())
        counts[dst.name] = n
    # Under synthesis the copy must preprocess to exactly the original (what the board's IPs were built from).
    flags = ["-D__SYNTHESIS__", "-D__VITIS__", "-DPSO_CONFIG", "-DUSE_FAST_SIN_COS", "-DPX4CL_CONFIG", "-DPX4CL_W=3",
             "-std=c++11", "-E", "-P", "-w", f"-I{XILINX / 'Vitis/include'}"]
    pp = {}
    for name, inc, src in (("original", ENG / "gen/cfg/include", SRC / "src/hls_pso.cpp"),
                           ("copy", G3A / "include", G3A / "src/hls_pso.cpp")):
        r = subprocess.run(["g++", *flags, f"-I{inc}", f"-I{inc / 'models'}", str(src)], capture_output=True, text=True)
        if r.returncode:
            raise SystemExit(r.stderr[-3000:])
        pp[name] = r.stdout
    same = pp["original"] == pp["copy"]
    (G3A / "preprocessed_diff.txt").write_text(
        f"G3a copy vs original under -D__SYNTHESIS__ (PX4CL W3, gen/cfg/include): "
        f"{'IDENTICAL' if same else 'DIFFERENT'}; guards rewritten {counts}; {len(pp['copy'])} chars\n")
    if not same:
        raise SystemExit("the G3a copy does not preprocess to the original under synthesis")
    return {"identical_under_synthesis": same, "guards": counts}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", nargs="+", choices=("data", "copy"))
    a = ap.parse_args(argv)
    if "data" in a.what:
        print(data())
    if "copy" in a.what:
        print(copy())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
