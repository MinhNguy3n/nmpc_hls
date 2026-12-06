"""Delay-stress SIL block (X500; fixed in .copilot/chats/2026-12-06-claude-to-claude-x500-go-k2-hilk-delay-stress.md
section 4). Label: SIL with emulated link delays (partly guessed), n = 10 per reference. Not a flight claim.

The question: does C3N's advantage over B1 survive the real link's chain (p99 about 48-56 ms by the plan), when SITL
charged 30.4 ms?
Distributions (written into the spec and the args files before any run):
  d_down  per-message, empirical: the 2026-11-27 link test's bag (stamp -> KV260 receive), per topic:
          params/link_down_odom_20261127.csv (odometry, n 30 403) and params/link_down_lpos_20261127.csv
          (vehicle_local_position, n 15 266)
  d_node  12 ms fixed (the plan's upper estimate; HIL-K measures the real value)
  solve   params/hil_w8_rtt_20261206.csv (the HIL W8 block's 16 000 RTTs)
  d_up    an independent draw from the odometry d_down samples: a GUESS (the uplink is unmeasured)
  lead    both arms send their setpoints ahead by the median of d_up (B1: the reference; C3N: the plan in force), so a
          setpoint reaches PX4 near the time it is meant for
Arms (R1, R2 x seeds 6-15, interleaved by seed, order rotating):
  C3N-S   px4cl, W8, --ref-start, --state-est n2b, the full emulation      (args file c3n_s)
  B1-S    b1 with the uplink queue d_up and the lead                        (args file b1_s)
Plus the 2 stress-off anchors (sitl/specs/dstress_anchors.txt). Comparators from N1 (same seeds): C3N, B1 nominal.
  spec      writes sitl/specs/args/{c3n_s,b1_s}.args and sitl/specs/dstress.txt
  predict   the realized chain t_apply - t_meas predicted offline from N1's C3N logs (odometry arrivals and tick times
            replayed through the downlink queue, plus d_node, solve and d_up draws): reported before the block
  anchors   the anchors against N1's C3N seed 6 (stop criterion: within 1 cm)
  evaluate  stop checks (42 runs present and complete; anchors within 1 cm; zero missed deadlines), outcome 1 (C3N-S vs
            B1-S: "better under stress" / "acceptable under stress" / "fail"; either of the first two needs zero tilt
            stops and no other supervisor stop or net contact), outcome 2 descriptive (C3N-S - N1 C3N, B1-S - N1 B1),
            the per-arm table, the realized chain, the live starting-state errors

    /usr/bin/python3 -s app/x500/analyze_dstress.py spec|predict|anchors|evaluate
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
import charged_delay as CD  # noqa: E402
import d_model_error as D  # noqa: E402
import link_stress as LS  # noqa: E402
import planner_cl as PC  # noqa: E402
import references as REF  # noqa: E402

LOGS = A5.LOGS
SPECS = HERE / "sitl/specs"
SEEDS = tuple(range(6, 16))
DOWN_ODOM = "samples:params/link_down_odom_20261127.csv"
DOWN_LPOS = "samples:params/link_down_lpos_20261127.csv"
UP = DOWN_ODOM                                    # a guess: the uplink is unmeasured
SOLVE = "params/hil_w8_rtt_20261206.csv"
NODE_S = 0.012
DELTA_M = 0.01


def lead() -> float:
    return round(LS.Dist.parse(UP).median(), 6)


def spec() -> None:
    L = lead()
    hdr = ["# Delay-stress SIL (2026-12-06, go-k2-hilk-delay-stress section 4); distributions fixed before any run:",
           f"#   d_down odometry {DOWN_ODOM}; vehicle_local_position {DOWN_LPOS} (2026-11-27 link test bag, empirical)",
           f"#   d_node {NODE_S} s fixed; solve {SOLVE} (HIL W8 RTTs); d_up {UP} (independent draws; a GUESS)",
           f"#   both arms send ahead by the median of d_up, {L} s"]
    (SPECS / "args").mkdir(exist_ok=True)
    (SPECS / "args/c3n_s.args").write_text("\n".join(hdr + [
        f"--stress-down-odom {DOWN_ODOM}", f"--stress-down-lpos {DOWN_LPOS}", f"--stress-node {NODE_S}",
        f"--stress-solve {SOLVE}", f"--stress-up {UP}", f"--stream-lead {L}"]) + "\n")
    (SPECS / "args/b1_s.args").write_text("\n".join(hdr + [f"--stress-up {UP}", f"--stream-lead {L}"]) + "\n")
    pj = LOGS / "dstress_predict.json"
    if pj.exists():
        pr = json.loads(pj.read_text())
        pt, c = pr["parts"], pr["chain_t_apply_minus_t_meas"]
        f = lambda d: f"{d['median_ms']:.1f} / {d['p99_ms']:.1f}"  # noqa: E731
        hdr = hdr + [
            "# Chain t_apply - t_meas, predicted before the block (analyze_dstress.py predict: N1 C3N logs replayed through",
            f"#   the emulation), median / p99 ms: total {f(c)} (max {c['max_ms']:.1f}); parts: odometry sample age at the tick",
            f"#   {f(pt['odom_age_stressed'])} (nominal {f(pr['odom_age_at_tick_nominal'])}), d_node {NODE_S * 1e3:.1f}, "
            f"solve {f(pt['solve_hil_w8_rtt'])}, d_up {f(pt['d_up'])}; the lead",
            f"#   ({pt['stream_lead_ms']:.3f} ms) shifts when a setpoint is sent, not the chain.",
            "# The plan's 48-56 ms p99 (real_link_plan.md section 2) summed p99s of: down 11.3 (stamp -> receive) + agent 1 +",
            "#   node 12 + solve 20.8 (server compute) + up 11.3 = 56.4. It left out the sample age at the tick: the newest",
            f"#   odometry sample is already up to one period (10 ms) old before it is sent, plus the tick's phase, so the age",
            f"#   at the tick is {f(pt['odom_age_stressed'])} ms where the plan counted 11.3 + 1 = 12.3 at p99 (+~12 ms at p99);",
            f"#   and it took the server's compute (20.8 p99) where the block uses the HIL round trip ({pt['solve_hil_w8_rtt']['p99_ms']:.1f} p99,",
            "#   +2.4). The distributions are not rescaled; the plan's budget is corrected in real_link_plan.md instead."]
    lines = hdr + ["# Arms: C3N-S (px4cl W8 --ref-start --state-est n2b + c3n_s.args), B1-S (b1 + b1_s.args); R1/R2 x seeds",
                   "# 6-15, interleaved by seed, arm order rotating. Anchors: dstress_anchors.txt (stress off).",
                   "# Run with MODEL=x500_est_mocap PX4CL_POINT=x500_est_h0.",
                   "# STAGE TAG MODE REF SEED LEAD_S WEIGHTS REFSTART STATEEST EXTRA"]
    arms = {"c3ns": "px4cl {ref} {s} 0.0 8 1 n2b c3n_s", "b1s": "b1 {ref} {s} 0.0 1 0 node b1_s"}
    names, k = list(arms), 0
    for s in SEEDS:
        for ref in REF.NAMES:
            for arm in names[k % 2:] + names[:k % 2]:
                lines.append(f"dstress {arm}_{ref}_seed{s} " + arms[arm].format(ref=ref, s=s))
            k += 1
    (SPECS / "dstress.txt").write_text("\n".join(lines) + "\n")
    print(SPECS / "dstress.txt", SPECS / "args/c3n_s.args", SPECS / "args/b1_s.args", "lead", L)


def predict() -> dict:
    """Replay N1's C3N odometry arrivals and tick times through the downlink queue; chain = age of the newest
    released odometry sample at the tick + d_node + solve + d_up (independent draws, seed 2026)."""
    rng = np.random.default_rng(2026)
    d_odom, d_up = LS.Dist.parse(DOWN_ODOM), LS.Dist.parse(UP)
    solve = CD.load_times(HERE / SOLVE)
    chain, age_nom, age_s, sol, up = [], [], [], [], []
    for ref in REF.NAMES:
        for s in SEEDS:
            rd = A5.A3.latest(f"n1_c3n_{ref}_seed{s}_*")
            od = np.load(rd / "odom.npz")["a"]
            tk = np.load(rd / "ticks.npz")["a"]
            arr, samp = od[:, 0], od[:, 3]
            rel, last = np.empty(len(arr)), -np.inf
            for i, t in enumerate(arr):
                last = max(t + d_odom.draw(rng), last)
                rel[i] = last
            for t_tick, t_meas in tk[:, 1:3]:
                j = int(np.searchsorted(rel, t_tick, side="right") - 1)
                if j < 0:
                    continue
                a = t_tick - samp[j]
                age_s.append(a)
                age_nom.append(t_tick - t_meas)
                sol.append(float(solve[rng.integers(len(solve))]))
                up.append(d_up.draw(rng))
                chain.append(a + NODE_S + sol[-1] + up[-1])
    res = {"label": "predicted chain (offline, N1 C3N logs replayed through the emulation)",
           "chain_t_apply_minus_t_meas": LS.chain_summary(chain),
           "odom_age_at_tick_nominal": LS.chain_summary(age_nom), "odom_age_at_tick_stressed": LS.chain_summary(age_s),
           "sitl_nominal_charge_ms": "board distribution median 26.35 + 4 = ~30.4 (plus the nominal odometry age)",
           "plan_expectation_p99_ms": "48-56",
           "parts": {"odom_age_stressed": LS.chain_summary(age_s), "d_node": LS.chain_summary([NODE_S] * len(chain)),
                     "solve_hil_w8_rtt": LS.chain_summary(sol), "d_up": LS.chain_summary(up),
                     "stream_lead_ms": 1e3 * lead(),
                     "sum_of_part_p99s_ms": sum(LS.chain_summary(x)["p99_ms"] for x in (age_s, sol, up)) + 1e3 * NODE_S},
           "plan_parts_p99_ms": {"down (stamp -> receive)": 11.3, "agent -> node": 1.0, "node": 12.0,
                                 "solve (server compute)": 20.8, "up (guess = down)": 11.3, "sum": 56.4}}
    (LOGS / "dstress_predict.json").write_text(json.dumps(res, indent=1))
    return res


def rmse(p: Path) -> float:
    return AC.safe_analyze(p)["rmse_3d_m"]


def anchors() -> dict:
    PC.use_point(AH0.POINT)
    A5.validated_params = AH0.h0_params
    out = []
    for ref in REF.NAMES:
        a, b = A5.A3.latest(f"dstress_anchor_c3n_{ref}_seed6_*"), A5.A3.latest(f"n1_c3n_{ref}_seed6_*")
        if a is None:
            out.append({"ref": ref, "missing": True})
            continue
        info = json.loads((a / "arena.json").read_text())
        out.append({"ref": ref, "run": a.name, "outcome": info["result"]["outcome"], "diff_m": rmse(a) - rmse(b),
                    "stale": info.get("staleness"), "state_est_ticks": info.get("state_est_ticks"),
                    "missed": info["nmpc"]["missed_deadlines"]})
    ok = all(not x.get("missing") and x["outcome"] == "complete" and abs(x["diff_m"]) <= DELTA_M for x in out)
    return {"anchors": out, "within_1cm": ok}


def evaluate() -> dict:
    PC.use_point(AH0.POINT)
    A5.validated_params = AH0.h0_params
    pat = {"c3ns": "dstress_c3ns_{r}_seed{s}_*", "b1s": "dstress_b1s_{r}_seed{s}_*",
           "n1_c3n": "n1_c3n_{r}_seed{s}_*", "n1_b1": "n1_b1_{r}_seed{s}_*"}
    paths = {(arm, r, s): A5.A3.latest(p.format(r=r, s=s)) for arm, p in pat.items() for r in REF.NAMES for s in SEEDS}
    R = {k: (AC.safe_analyze(v) if v else None) for k, v in paths.items()}
    anc = anchors()
    stress_runs = [k for k in paths if k[0] in ("c3ns", "b1s")]
    info = {k: json.loads((paths[k] / "arena.json").read_text()) for k in stress_runs if paths[k]}
    present = sum(paths[k] is not None for k in stress_runs) + sum(not x.get("missing") for x in anc["anchors"])
    complete = all(info[k]["result"]["outcome"] == "complete" for k in info)
    missed = {f"{k[0]}_{k[1]}_seed{k[2]}": info[k]["nmpc"]["missed_deadlines"] for k in info
              if k[0] == "c3ns" and info[k].get("nmpc") and info[k]["nmpc"]["missed_deadlines"]}
    out = {"label": "SIL with emulated link delays (partly guessed): x500_est, W8 C3N vs B1, n = 10 per reference",
           "stops": {"runs_present": present, "runs_expected": 42, "complete": complete, "anchors": anc,
                     "missed_deadlines": missed}}
    stop = present < 42 or not complete or not anc["within_1cm"] or bool(missed)
    out["stopped_before_pairing"] = stop

    def diffs(a, b):
        return {r: [R[(a, r, s)]["rmse_3d_m"] - R[(b, r, s)]["rmse_3d_m"] for s in SEEDS] for r in REF.NAMES}
    if not stop:
        d = diffs("c3ns", "b1s")
        meds = {r: float(np.median(x)) for r, x in d.items()}
        fails = {r: [s for s in SEEDS if not AO2.run_ok(R[("c3ns", r, s)])] for r in REF.NAMES}
        verdicts = {r: A5.decide(x, fails[r], DELTA_M) for r, x in d.items()}
        tilt = [f"{a}_{r}_seed{s}" for (a, r, s), v in R.items() if a in ("c3ns", "b1s") and v
                and v["supervisor"]["counts"].get("tilt", 0) > 0]
        other = [f"{a}_{r}_seed{s}" for (a, r, s), v in R.items() if a in ("c3ns", "b1s") and v and not AO2.run_ok(v)
                 and v["supervisor"]["counts"].get("tilt", 0) == 0]
        clean = not tilt and not other
        cat = ("better under stress" if all(v == "better" for v in verdicts.values()) and clean else
               "acceptable under stress" if all(m <= DELTA_M for m in meds.values()) and clean else "fail")
        out["outcome1_C3NS_vs_B1S"] = {"category": cat, "median_diff_m": meds, "h0_rule": verdicts, "diffs_m": d,
                                       "negative_pairs": {r: int(np.sum(np.array(x) < 0)) for r, x in d.items()},
                                       "tilt_stops": tilt, "other_stops": other,
                                       "range_m": {r: [min(x), max(x)] for r, x in d.items()}}
        out["outcome2_stress_effect"] = {
            name: {r: float(np.median(x)) for r, x in diffs(a, b).items()}
            for name, (a, b) in (("C3NS_minus_N1_C3N", ("c3ns", "n1_c3n")), ("B1S_minus_N1_B1", ("b1s", "n1_b1")))}
    rep = {}
    for arm in pat:
        for r in REF.NAMES:
            rows = []
            for s in SEEDS:
                v, p = R[(arm, r, s)], paths[(arm, r, s)]
                if not v:
                    continue
                lo, hi = AC.split_rmse(D.load(p))
                row = {k: v.get(k) for k in ("rmse_3d_m", "cross_rms_m", "along_rms_m", "peak_m", "peak_t_s",
                                              "max_tilt_deg", "missed_deadlines")}
                row.update({"seed": s, "rmse_t_lt5_m": lo, "rmse_t_ge5_m": hi, "tilt_margin_deg": 10 - v["max_tilt_deg"],
                            "beyond_v_valid_frac": (v.get("extrapolation") or {}).get("frac")})
                rows.append(row)
            rep[f"{arm}_{r}"] = rows
    out["report"] = rep
    chains = []
    for k in info:
        if k[0] == "c3ns":
            tx = np.load(paths[k] / "tickx.npz")["a"]
            chains += list(tx[np.isfinite(tx[:, 12]), 12])
    out["realized_chain_c3ns"] = LS.chain_summary(chains)
    for arm in ("c3ns", "b1s"):                   # the uplink queue's realized delays: per-run summaries only
        ru = [info[k]["stress"]["realized_up"] for k in info if k[0] == arm]   # (arena.json keeps no per-setpoint rows;
        out[f"realized_up_{arm}"] = {                                        # uplink.npz's stamp is the PX4 time)
            "runs": len(ru), "n_total": sum(x["n"] for x in ru),
            "median_ms_range": [min(x["median_ms"] for x in ru), max(x["median_ms"] for x in ru)],
            "p99_ms_range": [min(x["p99_ms"] for x in ru), max(x["p99_ms"] for x in ru)],
            "max_ms": max(x["max_ms"] for x in ru)}
        rd = [info[k]["stress"]["realized_down_odom"] for k in info if k[0] == arm
              and info[k]["stress"].get("realized_down_odom")]          # (B1-S has no downlink queue)
        if rd:
            out[f"realized_down_odom_{arm}"] = {
                "median_ms_range": [min(x["median_ms"] for x in rd), max(x["median_ms"] for x in rd)],
                "p99_ms_range": [min(x["p99_ms"] for x in rd), max(x["p99_ms"] for x in rd)],
                "max_ms": max(x["max_ms"] for x in rd)}
    out["stream_lead_s"] = lead()
    out["live_start_errors_steady"] = {"c3ns": N1.start_errors([paths[k] for k in stress_runs
                                                                if k[0] == "c3ns" and paths[k]])}
    (LOGS / "dstress_eval.json").write_text(json.dumps(out, indent=1, default=float))
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("spec", "predict", "anchors", "evaluate"))
    a = ap.parse_args(argv)
    if a.what == "spec":
        spec()
        return 0
    res = {"predict": predict, "anchors": anchors, "evaluate": evaluate}[a.what]()
    print(json.dumps({k: v for k, v in res.items() if k != "report"}, indent=1, default=float)[:10000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
