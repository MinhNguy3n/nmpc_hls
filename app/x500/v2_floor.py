"""Consistency rule v2, section 2.1 of .copilot/chats/2026-12-06-claude-to-claude-x500-go-rule-v2-real-link.md: the LSB
floor k from the evaluator cosims (RTL against C on the same inputs), before any re-scoring. Bench label (offline).

Cosim data (hw/hls/px4cl_engine/cosim; tb_px4cl_eval.cpp dumps local_find per particle after each call, raw Q17.15):
  w3      run_new_20261204_1856 (H1, W3 headers, records.txt: 4 H0 SIL inputs x 2 calls)
  w8      run_new_w8            (W8 rebuild, the same records, W8 headers)
  hil     run_new_w8_hil        (the extra cosim of this section: 4 HIL tick inputs with J < 0.01, records_hil.txt)
Valid same-input words: Vitis feeds each RTL call the C run's captured inputs, so per call the RTL and the C side see
the same controls and the same stored bests. Call 0 stores the largest value first, so every particle's find is its
J (both saturated words, J >= 2^16, are skipped). Call 1: find = min(stored, J); a particle counts if both the RTL
and the C side updated (find differs from the stored C call-0 word), so find = J on both sides.
Two comparisons per valid word, in LSB of Q17.15 (2^-15):
  RTL vs cosim C    the engine evaluator under -DHW_ARITH_CSIM -DHW_MODEL_HALF_CSIM (ap_fixed<32,17> PSO, half
                    model): the RTL's own C model
  RTL vs bench half the bench's half C model (build_px4cl.binary(w, half=True, point x500_est_h0, clamp axis), the
                    deployed evaluator; its `cost` of the particle's controls), i.e. the J_half of the bench rule
k (decided 2026-12-06 after the cosims, before any re-scoring; the handoff's literal "maximum over all calls" would be
the penalty-level words' 149 433 LSB, a 4.6 absolute floor that voids the check for every J < 456): the floor matters
only where 1 % of J is below a few LSB, so k = the maximum |RTL - C| in LSB over the valid words with J < 0.01 (where
1 % < 3.3 LSB), taken from the RTL's own C model (integer LSB, exact), provided the bench half C model equals that C
model on those words to within its print precision (0.05 LSB); minimum 1. Every word with J >= 0.01 must be covered by
the 1 % branch (checked). The overall maximum, the words not covered by 1 %, and the J dependence are reported. Words where the bench
half J sits at H_MAX = 60000 are excluded from k and reported apart: in the hardware-arithmetic build the validation
tool's `cost` mode starts the local best at H_MAX (config.hpp, main_hls_validate.cpp), so it reports min(J, 60000)
there (a tool cap at penalty-level costs, not an arithmetic difference).

Extra-cosim records (rule fixed before any of these ticks' J was looked at; handoff example): ticks k = 400, 500, 600,
700 of the R2 seed-6 HIL run (hilw8_c3n_R2_seed6_*); a tick whose PL J >= 0.01 is replaced by the next tick with
J < 0.01. Per record, S = 10 particles: call 0: particle 0 = the applied board plan, 1 = the warm start, 2..9 = the
applied plan + Gaussian noise (sigma 1 normalized unit, RNG seed 7 + record), clipped to +-100; call 1: as H1
(particle 0 keeps its controls, 1..9 take the next one's call-0 controls in the cycle 1 -> ... -> 9 -> 1).

    /usr/bin/python3 -s app/x500/v2_floor.py records      (writes cosim/records_hil.txt, records_hil.json)
    /usr/bin/python3 -s app/x500/v2_floor.py evaluate     (writes ~/nmpc_sim/logs/x500_sitl/v2_floor.json)
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_s5b as A5  # noqa: E402
import arith_check as AC  # noqa: E402
import build_px4cl as BP  # noqa: E402

LOGS = A5.LOGS
COSIM = HERE.parents[1] / "hw/hls/px4cl_engine/cosim"
S, NH, NU, NX = 10, 25, 3, 12
LSB = 2.0 ** -15
H_MAX = 60000.0
SAT = 0x7FFFFFFF
TICKS = (400, 500, 600, 700)
RUNS = {"w3": ("run_new_20261204_1856", "records.txt", 3), "w8": ("run_new_w8", "records.txt", 8),
        "hil": ("run_new_w8_hil", "records_hil.txt", 8)}
FLAG_RUN = ("run_new_w8_flags", "records_flags.txt", 8)


def hil_records() -> list[dict]:
    run = A5.A3.latest("hilw8_c3n_R2_seed6_*")
    so = A5.unpack_solves(np.load(run / "solves.npz")["a"], NU)
    ks = so["k"][:, 0].astype(int)
    out = []
    for r, k0 in enumerate(TICKS):
        i = int(np.where(ks == k0)[0][0])
        while so["J"][i, 0] >= 0.01:                       # the fixed replacement rule
            i += 1
        useq = so["useq"][i]
        warm = so["warm"][i].reshape(NH, NU)
        rng = np.random.default_rng(7 + r)
        c0 = [useq, warm] + [np.clip(useq + rng.normal(0, 1.0, useq.shape), -100, 100) for _ in range(S - 2)]
        c1 = [c0[0]] + [c0[1 + (p % (S - 1))] for p in range(1, S)]
        out.append({"run": run.name, "k": int(ks[i]), "k_rule": k0, "J_pl": float(so["J"][i, 0]),
                    "x": so["x_pred"][i], "xref": so["xref"][i].reshape(NH, NX), "c0": np.array(c0), "c1": np.array(c1)})
    return out


FLAG_TICKS = (("R1", 786), ("R1", 237), ("R2", 400), ("R2", 567), ("R2", 600), ("R2", 700))


def board_grid(v) -> np.ndarray:
    """What the board's PL holds for values the HIL client sent: hil_link formats each value with %.9g, the driver
    (nmpc_overlay.encode_fixed) stores ceil(v * 2^15) as Q17.15. Returned as exact multiples of 2^-15."""
    return np.ceil(np.array([float(f"{x:.9g}") for x in np.ravel(v)]) * 2 ** 15) / 2 ** 15


def flag_records() -> list[dict]:
    """go-k2-hilk-delay-stress section 2: board against RTL. Particle 0 = the applied board plan (snapped to Q17.15:
    the server returned it as %.9g of the PL's words); x_curr and xref = the board's own Q17.15 inputs (board_grid),
    so the testbench's ap_fixed conversion is exact and the RTL sees what the PL saw. Particles 1..9 = the plan + N(0, 1)
    noise (RNG seed 7 + record), on the grid; call 1 as H1."""
    out = []
    for r, (ref, k0) in enumerate(FLAG_TICKS):
        run = A5.A3.latest(f"hilw8_c3n_{ref}_seed6_*")
        so = A5.unpack_solves(np.load(run / "solves.npz")["a"], NU)
        i = int(np.where(so["k"][:, 0].astype(int) == k0)[0][0])
        plan = np.round(so["useq"][i] * 2 ** 15) / 2 ** 15
        rng = np.random.default_rng(7 + r)
        c0 = [plan] + [np.round(np.clip(plan + rng.normal(0, 1.0, plan.shape), -100, 100) * 2 ** 15) / 2 ** 15
                       for _ in range(S - 1)]
        c1 = [c0[0]] + [c0[1 + (p % (S - 1))] for p in range(1, S)]
        out.append({"run": run.name, "ref": ref, "k": k0, "J_pl": float(so["J"][i, 0]),
                    "x": board_grid(so["x_pred"][i]), "xref": board_grid(so["xref"][i]).reshape(NH, NX),
                    "c0": np.array(c0), "c1": np.array(c1)})
    return out


def read_records(path: Path) -> list[dict]:
    out = []
    for line in path.read_text().split("\n"):
        if not line.strip():
            continue
        v = np.array([float(t) for t in line.split()])
        x, xref = v[:NX], v[NX:NX + NX * NH].reshape(NH, NX)
        c = v[NX + NX * NH:].reshape(2, S, NH, NU)
        out.append({"x": x, "xref": xref, "c0": c[0], "c1": c[1]})
    return out


def dump(path: Path) -> dict:
    d = {}
    for ln in path.read_text().split("\n"):
        p = ln.split()
        if len(p) == 5 and p[2] == "find":
            d[(int(p[0][1:]), int(p[1][1:]), int(p[3]))] = int(p[4], 16)
    return d


def signed(w: int) -> float:
    return (w - (1 << 32) if w >= 1 << 31 else w) * LSB


def compare(name: str) -> dict:
    rdir, rec, w = RUNS[name]
    rd = COSIM / rdir
    if not (rd / "rtl_out.txt").exists():
        return {"run": rdir, "missing": True}
    C, R = dump(rd / "csim_out.txt"), dump(rd / "rtl_out.txt")
    recs = read_records(COSIM / rec)
    half = BP.binary(w, half=True, point="x500_est_h0", clamp="axis")
    words = []
    for (r, c, p), rw in sorted(R.items()):
        cw = C[(r, c, p)]
        if c == 0:
            if rw == SAT and cw == SAT:
                continue
        else:
            st = C[(r, 0, p)]
            if rw == st or cw == st:                          # not updated on one side: find is not J there
                continue
        u = recs[r][f"c{c}"][p]
        jb = AC.run_tool(half, ["cost"], [*recs[r]["x"], *recs[r]["xref"].ravel(), *u.ravel()])["J"][0]
        words.append({"rec": r, "call": c, "p": p, "J_rtl": signed(rw), "J_cosim_c": signed(cw), "J_bench_half": jb,
                      "d_rtl_c_lsb": rw - cw, "d_rtl_bench_lsb": (signed(rw) - jb) / LSB})
    return {"run": rdir, "records": rec, "w": w, "binary": str(half), "n_words": len(words), "words": words}


def stats(words: list[dict], key: str) -> dict:
    if not words:
        return {"n": 0}
    d = np.abs([x[key] for x in words])
    J = np.array([abs(x["J_rtl"]) for x in words])
    unc = [float(a) for a, j in zip(d, J) if a * LSB > 0.01 * j]
    bins = {}
    for lo, hi in ((0, 0.01), (0.01, 0.1), (0.1, 1), (1, 10), (10, 1e9)):
        m = (J >= lo) & (J < hi)
        if m.any():
            bins[f"J in [{lo:g}, {hi:g})"] = {"n": int(m.sum()), "max_lsb": float(d[m].max()),
                                              "median_lsb": float(np.median(d[m])),
                                              "max_rel": float((d[m] * LSB / J[m]).max())}
    return {"n": len(words), "max_lsb": float(d.max()), "median_lsb": float(np.median(d)),
            "uncovered_by_1pct": {"n": len(unc), "max_lsb": max(unc) if unc else 0.0}, "by_J": bins,
            "corr_absd_J": float(np.corrcoef(d, J)[0, 1]) if len(words) > 2 and d.std() > 0 else None}


def evaluate() -> dict:
    res = {"label": "bench (offline): evaluator RTL vs C on the same inputs (cosim dumps); rule v2's floor k",
           "lsb": LSB, "runs": {}}
    allw, capped = [], []
    for name in RUNS:
        c = compare(name)
        res["runs"][name] = {k: v for k, v in c.items() if k != "words"}
        if not c.get("missing"):
            res["runs"][name]["rtl_vs_cosim_c"] = stats(c["words"], "d_rtl_c_lsb")
            res["runs"][name]["rtl_vs_bench_half"] = stats(c["words"], "d_rtl_bench_lsb")
            res["runs"][name]["cosim_c_vs_bench_half_max_lsb"] = float(max(
                (abs(x["J_cosim_c"] - x["J_bench_half"]) / LSB for x in c["words"]), default=0.0))
            res["runs"][name]["words"] = c["words"]
            capped += [{"run": name, **x} for x in c["words"] if x["J_bench_half"] >= H_MAX]
            allw += [x for x in c["words"] if x["J_bench_half"] < H_MAX]
    res["all"] = {"rtl_vs_cosim_c": stats(allw, "d_rtl_c_lsb"), "rtl_vs_bench_half": stats(allw, "d_rtl_bench_lsb"),
                  "words_with_J_below_0p01": int(sum(abs(x["J_rtl"]) < 0.01 for x in allw)),
                  "excluded_at_bench_cap_H_MAX": capped}
    small = [x for x in allw if abs(x["J_rtl"]) < 0.01]
    big_uncovered = [x for x in allw if abs(x["J_rtl"]) >= 0.01 and abs(x["d_rtl_bench_lsb"]) * LSB > 0.01 * abs(x["J_rtl"])]
    same_c = all(abs(x["J_cosim_c"] - x["J_bench_half"]) / LSB <= 0.05 for x in small)
    k_small = max((abs(x["d_rtl_c_lsb"]) for x in small), default=0)
    res["k_inputs"] = {"words_J_below_0p01": len(small), "max_rtl_vs_cosim_c_lsb": k_small,
                       "max_rtl_vs_bench_half_lsb": float(max((abs(x["d_rtl_bench_lsb"]) for x in small), default=0.0)),
                       "bench_half_equals_cosim_c_within_0p05_lsb": same_c,
                       "words_J_ge_0p01_not_covered_by_1pct": len(big_uncovered),
                       "literal_max_over_all_calls_lsb": res["all"]["rtl_vs_bench_half"]["max_lsb"]}
    if not small or not same_c or big_uncovered:
        raise SystemExit(f"k cannot be fixed by the rule: {res['k_inputs']}")
    res["k"] = max(1, int(math.ceil(k_small - 1e-9)))
    res["k_rule"] = ("k = max |RTL - C| (integer LSB) over the valid words with J < 0.01, the bench half C model equal to "
                     "that C within 0.05 LSB there; every word with J >= 0.01 covered by 1 %; minimum 1")
    (LOGS / "v2_floor.json").write_text(json.dumps(res, indent=1, default=float))
    return res


def flag_evaluate() -> dict:
    """RTL J of particle 0 (call 0) vs the board's J_pl and vs the bench half C cost on the same (board-grid) inputs, in
    exact LSB. Reading (fixed in the handoff): RTL == J_pl on all ticks -> "board = its RTL"; any tick RTL != J_pl ->
    a board-side mismatch: stop and report."""
    rd = COSIM / FLAG_RUN[0]
    R, C = dump(rd / "rtl_out.txt"), dump(rd / "csim_out.txt")
    recs = read_records(COSIM / FLAG_RUN[1])
    prov = json.loads((COSIM / "records_flags.json").read_text())["ticks"]
    half = BP.binary(8, half=True, point="x500_est_h0", clamp="axis")
    rows = []
    for r, (rc, pv) in enumerate(zip(recs, prov)):
        jb = AC.run_tool(half, ["cost"], [*rc["x"], *rc["xref"].ravel(), *rc["c0"][0].ravel()])["J"][0]
        rtl, csim = R[(r, 0, 0)], C[(r, 0, 0)]
        pl = int(round(pv["J_pl"] / LSB))
        rows.append({"ref": pv["ref"], "k": pv["k"], "J_pl_lsb": pl, "J_rtl_lsb": rtl, "J_cosim_c_lsb": csim,
                     "J_half_lsb": int(round(jb / LSB)), "rtl_eq_pl": rtl == pl,
                     "rtl_minus_pl": rtl - pl, "rtl_minus_half": rtl - int(round(jb / LSB))})
    eq = all(x["rtl_eq_pl"] for x in rows)
    res = {"label": "bench: board J_pl vs the evaluator RTL (cosim) on the board's own inputs", "rows": rows,
           "reading": "board = its RTL" if eq else "board-side mismatch: RTL != J_pl on some tick (stop and report)"}
    (LOGS / "v2_flag_rtl.json").write_text(json.dumps(res, indent=1))
    return res


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("records", "evaluate", "flag-records", "flag-evaluate"))
    a = ap.parse_args(argv)
    if a.what == "flag-records":
        recs = flag_records()
        with open(COSIM / FLAG_RUN[1], "w") as f:
            for r in recs:
                f.write(" ".join(repr(float(v)) for v in [*r["x"], *r["xref"].ravel(), *r["c0"].ravel(),
                                                           *r["c1"].ravel()]) + "\n")
        (COSIM / "records_flags.json").write_text(json.dumps(
            {"label": "bench inputs: HIL W8 + C3N seed-6 ticks, the board's own Q17.15 inputs (board_grid) and plans",
             "ticks": [{"run": r["run"], "ref": r["ref"], "k": r["k"], "J_pl": r["J_pl"]} for r in recs]}, indent=1))
        print(json.dumps([{"ref": r["ref"], "k": r["k"], "J_pl": r["J_pl"]} for r in recs]))
        return 0
    if a.what == "flag-evaluate":
        res = flag_evaluate()
        print(json.dumps(res, indent=1, default=float))
        return 0
    if a.what == "records":
        recs = hil_records()
        with open(COSIM / "records_hil.txt", "w") as f:
            for r in recs:
                f.write(" ".join(repr(float(v)) for v in [*r["x"], *r["xref"].ravel(), *r["c0"].ravel(),
                                                           *r["c1"].ravel()]) + "\n")
        (COSIM / "records_hil.json").write_text(json.dumps(
            {"label": "bench inputs from the HIL W8 + C3N R2 seed-6 run (Gazebo SITL plant, board plans)",
             "rule": "ticks 400, 500, 600, 700; a tick with PL J >= 0.01 -> the next with J < 0.01",
             "records": [{"run": r["run"], "k": r["k"], "k_rule": r["k_rule"], "J_pl": r["J_pl"]} for r in recs]},
            indent=1))
        print(json.dumps([{"k": r["k"], "k_rule": r["k_rule"], "J_pl": r["J_pl"]} for r in recs]))
        return 0
    res = evaluate()
    print(json.dumps({k: v for k, v in res.items() if k != "runs"}, indent=1, default=float))
    for n, r in res["runs"].items():
        print(n, json.dumps({k: v for k, v in r.items() if k != "words"}, default=float)[:1500])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
