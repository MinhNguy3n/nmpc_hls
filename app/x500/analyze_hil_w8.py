"""HIL with W8 + C3N (X500; fixed in .copilot/chats/2026-12-05-claude-to-claude-x500-go-hil-w8-c3n.md section 2).
OFFLINE for `evaluate` (never during a Gazebo run). Label: HIL in Gazebo SITL (board solver over the wired link),
n = 10 per reference. Not a flight claim.

Configuration: the KV260 serves overlay-px4cl-w8 (model px4cl_x500_est_h0_W8_axis; the node refuses another model:
arena_node --remote-model); node arena_node --mode px4cl --weights 8 --ref-start --state-est n2b (L_PX4 10 ms), as
N1's C3N arm, with --remote 10.42.0.29:5760 (hold the previous plan on a miss; 3 consecutive misses stop the run).
  spec      writes sitl/specs/hil_w8_plumb.txt (the plumbing run: HIL C3N R1 seed 6) and sitl/specs/hil_w8.txt (the
            other 19 HIL C3N runs, R1 seeds 7-15 and R2 seeds 6-15, plus B1 anchors on seed 6, R1 and R2: local B1,
            batch.sh passes REMOTE to px4cl runs only)
  plumb     the plumbing check: complete, 0 missed ticks, the W8 model reported, N2b on every tick with 0 fallbacks
  evaluate  stop checks (all 22 runs present and complete; the B1 anchors within 1 cm of N1's B1 seed 6; per HIL run
            missed ticks <= 1 %, no link failure, the W8 model reported), then (paired by seed, delta 1 cm, 3-D RMSE):
              1 primary    HIL C3N vs N1's B1: "better on the board" (H0 rule, both refs) / "acceptable on the board"
                           (median <= +1 cm both) / "fail"; either of the first two needs zero tilt stops and no other
                           supervisor stop or net contact
              2 secondary  HIL C3N vs N1's SIL C3N: "matches" (|median| <= 1 cm both) / "worse on the board" (median
                           > +1 cm on either) / "better on the board" (median < -1 cm on either); both: "mixed"
            Per arm as N1 (+ min fence margin); HIL only: the link (RTT, PL time: median / p99 / max pooled over all
            ticks; missed = held ticks; timeouts), the live starting-state errors, and the same-input check on 200
            ticks (RNG seed 2026) of each seed-6 HIL run: half C solve (PSO seed 1 + i), float solves (1 + i, 1001 + i);
            cost (float evaluator) and v_sp,0 of board vs float, board vs half and float vs float (median, p90); the
            consistency check PL J vs half C cost of the applied plan, edge flips apart (bench_flags.py; rule v2 since
            2026-12-06, v1 in the HIL STOP).

    /usr/bin/python3 -s app/x500/analyze_hil_w8.py spec|plumb|evaluate
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_c as AC  # noqa: E402
import analyze_h0 as AH0  # noqa: E402
import analyze_n1 as N1  # noqa: E402
import analyze_o2 as AO2  # noqa: E402
import analyze_s5b as A5  # noqa: E402
import arith_check as ACK  # noqa: E402
import bench_flags as BF  # noqa: E402
import build_px4cl as BP  # noqa: E402
import d_model_error as D  # noqa: E402
import planner_cl as PC  # noqa: E402
import px4cl_model as M  # noqa: E402
import references as REF  # noqa: E402

LOGS = A5.LOGS
SPECS = HERE / "sitl/specs"
SEEDS = tuple(range(6, 16))
MODEL = "px4cl_x500_est_h0_W8_axis"
C3N = "px4cl {ref} {s} 0.0 8 1 n2b"
DELTA_M = 0.01
NH, NU = 25, 3
BOX = BP.O2_SETS[8][4]
LABEL = ("HIL in Gazebo SITL: x500_est plant, KV260 board solver (overlay-px4cl-w8, W8, x500_est_h0, per-axis clamp) "
         "over the wired link, node C3N (--ref-start, --state-est n2b); n = 10 per reference; not a flight claim")
HEADER = ["# Run with MODEL=x500_est_mocap PX4CL_POINT=x500_est_h0 REMOTE=10.42.0.29:5760 "
          f"REMOTE_MODEL={MODEL}, with the board",
          "# serving overlay-px4cl-w8, the 6C unpowered or TELEM2 unplugged, no uXRCE-DDS agent on the board.",
          "# STAGE TAG MODE REF SEED LEAD_S [WEIGHTS REFSTART STATEEST]"]


def spec() -> tuple[str, str]:
    plumb = ["# HIL W8 + C3N plumbing run (go-hil-w8-c3n section 2): HIL C3N, R1, seed 6. Must be complete, 0 missed",
             "# ticks, the W8 model reported, N2b on every tick with 0 fallbacks (analyze_hil_w8.py plumb).", *HEADER,
             "hilw8 c3n_R1_seed6 " + C3N.format(ref="R1", s=6)]
    block = ["# HIL W8 + C3N block (go-hil-w8-c3n section 2): HIL C3N on R1 seeds 7-15 and R2 seeds 6-15 (R1 seed 6 is",
             "# the plumbing run), plus local B1 anchors on seed 6 (R1, R2) against N1's B1. Comparators from N1.", *HEADER,
             "hilw8 b1anchor_R1_seed6 b1 R1 6 0.0", "hilw8 b1anchor_R2_seed6 b1 R2 6 0.0"]
    for s in SEEDS:
        for ref in REF.NAMES:
            if (ref, s) != ("R1", 6):
                block.append(f"hilw8 c3n_{ref}_seed{s} " + C3N.format(ref=ref, s=s))
    return "\n".join(plumb) + "\n", "\n".join(block) + "\n"


def info(p: Path) -> dict:
    return json.loads((p / "arena.json").read_text())


def hil_ok(p: Path) -> dict:
    a = info(p)
    h = a.get("hil") or {}
    return {"run": p.name, "outcome": (a.get("result") or {}).get("outcome"), "model": h.get("model"),
            "miss_frac": h.get("miss_frac"), "missed_ticks": h.get("missed_ticks"), "link_fail": h.get("link_fail"),
            "state_est": a.get("state_est"), "state_est_ticks": a.get("state_est_ticks"), "ref_start": a.get("ref_start"),
            "ok": bool((a.get("result") or {}).get("outcome") == "complete" and h.get("model") == MODEL
                       and h.get("miss_frac") is not None and h["miss_frac"] <= 0.01 and not h.get("link_fail"))}


def plumb() -> dict:
    p = A5.A3.latest("hilw8_c3n_R1_seed6_*")
    if p is None:
        return {"pass": False, "reason": "no plumbing run"}
    h = hil_ok(p)
    t = h["state_est_ticks"] or {}
    h["pass"] = bool(h["outcome"] == "complete" and h["missed_ticks"] == 0 and h["model"] == MODEL
                     and h["state_est"] == "n2b" and t.get("fallback") == 0 and t.get("n2b", 0) > 0
                     and h["ref_start"] and not h["link_fail"])
    return h


def same_inputs(run: Path, n: int, half: Path, flt: Path) -> dict:
    S = A5.unpack_solves(np.load(run / "solves.npz")["a"], NU)
    rng = np.random.default_rng(2026)
    idx = sorted(rng.choice(len(S["k"]), size=min(n, len(S["k"])), replace=False))
    d = {k: [] for k in ("cost_bf", "cost_bh", "cost_ff", "sp_bf", "sp_bh", "sp_ff")}
    checks = []
    for i, j in enumerate(idx):
        x, xref = S["x_pred"][j], S["xref"][j]
        base = [*x, *xref, *S["u_curr"][j], *S["warm"][j]]
        ub = S["useq"][j]
        cost = lambda b, u: ACK.run_tool(b, ["cost"], [*x, *xref, *np.ravel(u)])["J"][0]  # noqa: E731
        jb, jbh = cost(flt, ub), cost(half, ub)
        sol = {}
        for tag, b, sd in (("half", half, 1 + i), ("float", flt, 1 + i), ("float2", flt, 1001 + i)):
            u = np.asarray(ACK.run_tool(b, ["solve", str(sd)], base)["u"]).reshape(NH, NU)
            sol[tag] = (cost(flt, u), u[0] * M.U_SCALE)
        v0 = ub[0] * M.U_SCALE
        d["cost_bf"].append(abs(jb - sol["float"][0]))
        d["cost_bh"].append(abs(jb - sol["half"][0]))
        d["cost_ff"].append(abs(sol["float"][0] - sol["float2"][0]))
        d["sp_bf"].append(float(np.linalg.norm(v0 - sol["float"][1])))
        d["sp_bh"].append(float(np.linalg.norm(v0 - sol["half"][1])))
        d["sp_ff"].append(float(np.linalg.norm(sol["float"][1] - sol["float2"][1])))
        c = BF.check_plan(BF.binaries(8), x, xref, ub, float(S["J"][j, 0]), BOX, J_half=jbh)
        checks.append({**c, "k": int(S["k"][j, 0])})
    q = lambda v: {"median": float(np.median(v)), "p90": float(np.percentile(v, 90)), "max": float(np.max(v))}  # noqa: E731
    return {"run": run.name, "n": len(idx), **{k: q(v) for k, v in d.items()},
            "consistency_edge_rule": {**BF.summary(checks), "non_ok": [c for c in checks if c["cls"] != "ok"]}}


def link(paths: list[Path]) -> dict:
    rows = [np.load(p / "hil.npz")["a"] for p in paths if (p / "hil.npz").exists()]
    out = {"runs": len(paths), "ticks": 0, "missed_ticks": 0, "timeouts": 0, "late_after_t_apply": 0,
           "max_consecutive_missed": 0}
    for p in paths:
        h = info(p).get("hil") or {}
        out["ticks"] += h.get("ticks", 0)
        out["missed_ticks"] += h.get("missed_ticks", 0)
        out["timeouts"] += h.get("timeouts", 0)
        out["late_after_t_apply"] += h.get("late_after_t_apply", 0)
        out["max_consecutive_missed"] = max(out["max_consecutive_missed"], h.get("max_consecutive_missed", 0))
    out["held_ticks"] = out["missed_ticks"]                  # a missed tick holds the previous plan
    if rows:
        r = np.vstack(rows)
        for name, col in (("rtt", 5), ("server_compute", 6), ("pl_run", 7)):
            v = r[:, col]
            v = v[np.isfinite(v)]
            out[name] = {"n": int(v.size), "median_ms": 1e3 * float(np.median(v)),
                         "p99_ms": 1e3 * float(np.percentile(v, 99)), "max_ms": 1e3 * float(v.max())}
    return out


def evaluate(n_same: int) -> dict:
    PC.use_point(AH0.POINT)
    A5.validated_params = AH0.h0_params
    M.use_point(AH0.POINT)
    hil = {(ref, s): A5.A3.latest(f"hilw8_c3n_{ref}_seed{s}_*") for ref in REF.NAMES for s in SEEDS}
    sil = {(ref, s): A5.A3.latest(f"n1_c3n_{ref}_seed{s}_*") for ref in REF.NAMES for s in SEEDS}
    b1 = {(ref, s): A5.A3.latest(f"n1_b1_{ref}_seed{s}_*") for ref in REF.NAMES for s in SEEDS}
    anchors = {ref: A5.A3.latest(f"hilw8_b1anchor_{ref}_seed6_*") for ref in REF.NAMES}
    R = {}
    for arm, dct in (("hil_c3n", hil), ("sil_c3n", sil), ("b1", b1)):
        for key, p in dct.items():
            R[(arm, *key)] = AC.safe_analyze(p) if p else None
    out = {"label": LABEL, "stops": {}}
    anc = []
    for ref, p in anchors.items():
        if p and b1[(ref, 6)]:
            anc.append({"ref": ref, "diff_m": AO2.A2.analyze_b0(AO2.A2.load(p))["rmse_3d_m"]
                        - AO2.A2.analyze_b0(AO2.A2.load(b1[(ref, 6)]))["rmse_3d_m"],
                        "complete": info(p)["result"]["outcome"] == "complete"})
    per_run = [hil_ok(p) for p in hil.values() if p]
    present = sum(p is not None for p in hil.values()) + sum(p is not None for p in anchors.values())
    out["stops"] = {"runs_present": present, "runs_expected": 22,
                    "hil_complete": all(r["outcome"] == "complete" for r in per_run),
                    "anchors": anc, "anchor_over_1cm": [x for x in anc if abs(x["diff_m"]) > DELTA_M or not x["complete"]],
                    "per_run_failing": [r for r in per_run if not r["ok"]]}
    stop = bool(present < 22 or out["stops"]["anchor_over_1cm"] or out["stops"]["per_run_failing"]
                or len(anc) < 2 or any(R[("hil_c3n", *k)] is None for k in hil))
    out["stopped_before_pairing"] = stop
    if not stop:
        def diffs(a, b):
            return {ref: [R[(a, ref, s)]["rmse_3d_m"] - R[(b, ref, s)]["rmse_3d_m"] for s in SEEDS] for ref in REF.NAMES}
        tilt = [f"{r}_seed{s}" for (a, r, s), v in R.items() if a == "hil_c3n" and v
                and v["supervisor"]["counts"].get("tilt", 0) > 0]
        other = [f"{r}_seed{s}" for (a, r, s), v in R.items() if a == "hil_c3n" and v and not AO2.run_ok(v)
                 and v["supervisor"]["counts"].get("tilt", 0) == 0]
        nets = [f"{r}_seed{s}" for (a, r, s), v in R.items() if a == "hil_c3n" and v and v.get("net_contacts")]
        d = diffs("hil_c3n", "b1")
        meds = {r: float(np.median(x)) for r, x in d.items()}
        fails = {ref: [s for s in SEEDS if not AO2.run_ok(R[("hil_c3n", ref, s)])] for ref in REF.NAMES}
        verdicts = {r: A5.decide(x, fails[r], DELTA_M) for r, x in d.items()}
        clean = not tilt and not other and not nets
        if all(v == "better" for v in verdicts.values()) and clean:
            cat = "better on the board"
        elif all(m <= DELTA_M for m in meds.values()) and clean:
            cat = "acceptable on the board"
        else:
            cat = "fail"
        out["outcome1_HIL_C3N_vs_B1"] = {"category": cat, "median_diff_m": meds, "h0_rule": verdicts, "diffs_m": d,
                                         "negative_pairs": {r: int(np.sum(np.array(x) < 0)) for r, x in d.items()},
                                         "tilt_stops": tilt, "other_stops": other, "net_contacts": nets,
                                         "range_m": {r: [min(x), max(x)] for r, x in d.items()}}
        d = diffs("hil_c3n", "sil_c3n")
        meds = {r: float(np.median(x)) for r, x in d.items()}
        worse = [r for r, m in meds.items() if m > DELTA_M]
        better = [r for r, m in meds.items() if m < -DELTA_M]
        cat = ("matches" if not worse and not better else "mixed" if worse and better
               else "worse on the board" if worse else "better on the board")
        out["outcome2_HIL_C3N_vs_SIL_C3N"] = {"category": cat, "median_diff_m": meds, "diffs_m": d,
                                              "positive_pairs": {r: int(np.sum(np.array(x) > 0)) for r, x in d.items()},
                                              "context": "H2's two W3 HIL runs were 4.5 and 11.7 mm worse than SIL "
                                                         "(unpaired, W3): context only"}
    rep = {}
    for arm, dct in (("hil_c3n", hil), ("sil_c3n", sil), ("b1", b1)):
        for ref in REF.NAMES:
            rows = []
            for s in SEEDS:
                r, p = R[(arm, ref, s)], dct[(ref, s)]
                if not r:
                    continue
                lo, hi = AC.split_rmse(D.load(p))
                row = {k: r.get(k) for k in ("rmse_3d_m", "cross_rms_m", "along_rms_m", "peak_m", "peak_t_s",
                                              "max_tilt_deg", "missed_deadlines")}
                row.update({"seed": s, "rmse_t_lt5_m": lo, "rmse_t_ge5_m": hi, "tilt_margin_deg": 10.0 - r["max_tilt_deg"],
                            "min_fence_margin_m": info(p)["supervisor"]["min_fence_margin"],
                            "beyond_v_valid_frac": (r.get("extrapolation") or {}).get("frac")})
                if arm != "b1":
                    row["state_est_ticks"] = info(p).get("state_est_ticks")
                rows.append(row)
            rep[f"{arm}_{ref}"] = rows
    out["report"] = rep
    hp = [p for p in hil.values() if p]
    out["hil_link"] = link(hp)
    out["live_start_errors_steady"] = {"hil_c3n": N1.start_errors(hp)}
    half = BP.binary(8, half=True, point=AH0.POINT, clamp="axis")
    flt = BP.binary(8, point=AH0.POINT, clamp="axis")
    out["same_inputs"] = [same_inputs(hil[(ref, 6)], n_same, half, flt) for ref in REF.NAMES if hil[(ref, 6)]]
    (LOGS / "hil_w8_eval.json").write_text(json.dumps(out, indent=1, default=float))
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("spec", "plumb", "evaluate"))
    ap.add_argument("--n", type=int, default=200, help="same-input ticks per seed-6 HIL run")
    a = ap.parse_args(argv)
    if a.what == "spec":
        p, b = spec()
        (SPECS / "hil_w8_plumb.txt").write_text(p)
        (SPECS / "hil_w8.txt").write_text(b)
        print(SPECS / "hil_w8_plumb.txt", SPECS / "hil_w8.txt")
        return 0
    if a.what == "plumb":
        r = plumb()
        print(json.dumps(r, indent=1, default=float))
        return 0 if r["pass"] else 1
    res = evaluate(a.n)
    print(json.dumps({k: v for k, v in res.items() if k != "report"}, indent=1, default=float)[:12000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
