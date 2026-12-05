"""N1 (X500, SIL; fixed in .copilot/chats/2026-12-05-claude-to-claude-x500-go-n2-n1-w8.md section 3). OFFLINE (not during
Gazebo runs). Arms, all C3's controller (W8: T1 weights, 8 deg box, du_max 12.5; --ref-start; H0 timing):
  C3    the node's state (80 ms difference, held)            C3N   --state-est n2b (N2's choice: N2b, L_PX4 = 10 ms,
  B1    fresh                                                      fixed in state_est.py before any N1 run)
Seeds 6-15 x R1/R2 (n = 10 per reference), plus B1 on seed 1 R1/R2 (anchors against E2's B1, not paired): 62 runs.
  spec      writes sitl/specs/n1.txt (interleaved by seed, arm order rotating)
  evaluate  stop checks: the anchors within 1 cm of E2's B1 (seed 1); B1 range <= 1 cm per reference over seeds 6-15;
            all 62 runs present. Outcomes (fixed in the handoff):
              1 C3 vs B1     "better" (H0 rule, both refs) / "acceptable, confirmed" (median <= +1 cm both, zero tilt
                             stops, no other supervisor stop or net contact) / "not confirmed"
              2 C3N vs C3    "improves" (median < -1 cm both refs and >= 8 of 10 pairs negative on each) / "no effect"
                             (|median| <= 1 cm both) / otherwise "worse" (median > +1 cm both) or "mixed"
              3 C3N vs B1    as 1 (a C3N tilt stop fails and excludes "acceptable")
            Per arm: 3-D RMSE, RMSE t < 5 s and t >= 5 s, cross/along RMS, peak and its time, max tilt and its margin to
            10 deg, setpoints beyond v_valid, missed deadlines, and the live starting-state error (x_pred vs truth at
            t_apply: p, v, a; the a lag by cross-correlation), plus C3N's n2b/fallback tick counts.

    /usr/bin/python3 -s app/x500/analyze_n1.py spec|evaluate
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
import analyze_o2 as AO2  # noqa: E402
import analyze_s5b as A5  # noqa: E402
import d_model_error as D  # noqa: E402
import planner_cl as PC  # noqa: E402
import references as REF  # noqa: E402
import s_start_state as SS  # noqa: E402
import state_est as SE  # noqa: E402

LOGS = A5.LOGS
SPECS = HERE / "sitl/specs"
SEEDS = tuple(range(6, 16))
ARMS = {"c3": "px4cl {ref} {s} 0.0 8 1 node", "c3n": "px4cl {ref} {s} 0.0 8 1 n2b", "b1": "b1 {ref} {s} 0.0"}
DELTA_M = 0.01


def spec() -> str:
    lines = ["# N1 (2026-12-05): C3 (W8 + --ref-start, node state) / C3N (the same + --state-est n2b) / fresh B1,",
             "# seeds 6-15 x R1/R2, interleaved by seed with the arm order rotating; plus B1 anchors on seed 1 (R1, R2).",
             "# State estimator for C3N, chosen by N2's fixed rule before any N1 run (n2_latency.json): N2b, constant",
             f"# L_PX4 = {SE.L_PX4} s (state_est.py); never refitted on N1's runs.",
             "# Run with MODEL=x500_est_mocap PX4CL_POINT=x500_est_h0 (binary W8: build_px4cl.py --w 8 --point x500_est_h0).",
             "# STAGE TAG MODE REF SEED LEAD_S [WEIGHTS REFSTART STATEEST]",
             "n1 b1anchor_R1_seed1 b1 R1 1 0.0", "n1 b1anchor_R2_seed1 b1 R2 1 0.0"]
    names = list(ARMS)
    k = 0
    for s in SEEDS:
        for ref in REF.NAMES:
            order = names[k % 3:] + names[:k % 3]
            for arm in order:
                lines.append(f"n1 {arm}_{ref}_seed{s} " + ARMS[arm].format(ref=ref, s=s))
            k += 1
    return "\n".join(lines) + "\n"


def start_errors(paths: list[Path]) -> dict:
    rows, lagx = [], []
    for p in paths:
        d = D.load(p)
        if d["S"] is None:
            continue
        at = SS.truth_acc(d)
        for j in D.ticks(d, 2):
            t_a = float(d["S"]["t_apply"][j, 0])
            if t_a - d["t0"] < D.T_TRANSIENT:
                continue
            x = d["S"]["x_pred"][j]
            tr = D.truth_at(d, t_a)
            a_tr = np.array([np.interp(t_a, d["tg"], at[:, i]) for i in range(2)])
            r, tang, norm = D.frame(d["ref"], t_a - d["t0"], d["yaw"])
            rows.append({"p": D.project(x[0:3] - tr[0:3], tang, norm), "v": D.project(x[3:6] - tr[6:9], tang, norm),
                         "a": D.project(np.r_[x[6:8] - a_tr, 0.0], tang, norm)})
            lagx.append((x[6:8], t_a, d["tg"], at))
    out = {}
    for q in ("p", "v", "a"):
        arr = np.array([r[q] for r in rows])
        out[q] = {c: {"bias": float(arr[:, i].mean()), "rms": float(np.sqrt(np.mean(arr[:, i] ** 2)))}
                  for i, c in enumerate(("along", "cross"))}
    best, bc = None, -2
    for sh in np.round(np.arange(-0.05, 0.2001, 0.005), 3):
        xs = [v for a, t, tg, at in lagx for v in a]
        ys = [v for a, t, tg, at in lagx for v in (np.interp(t - sh, tg, at[:, 0]), np.interp(t - sh, tg, at[:, 1]))]
        c = float(np.corrcoef(xs, ys)[0, 1])
        if c > bc:
            best, bc = float(sh), c
    out["a_lag"] = {"best_shift_s": best, "corr": bc}
    return out


def category(diffs_by_ref, fails_by_ref, tilt_any, other_any):
    meds = {r: float(np.median(d)) for r, d in diffs_by_ref.items()}
    v = {r: A5.decide(d, fails_by_ref[r], DELTA_M) for r, d in diffs_by_ref.items()}
    if all(x == "better" for x in v.values()):
        return "better", meds
    if all(m <= DELTA_M for m in meds.values()) and not tilt_any and not other_any:
        return "acceptable, confirmed", meds
    return "not confirmed", meds


def evaluate() -> dict:
    PC.use_point(AH0.POINT)
    A5.validated_params = AH0.h0_params
    runs, paths = {}, {}
    for arm in ARMS:
        for ref in REF.NAMES:
            for s in SEEDS:
                r = A5.A3.latest(f"n1_{arm}_{ref}_seed{s}_*")
                paths[(arm, ref, s)] = r
                runs[(arm, ref, s)] = AC.safe_analyze(r) if r else None
    anchors = {ref: A5.A3.latest(f"n1_b1anchor_{ref}_seed1_*") for ref in REF.NAMES}
    out = {"label": "SIL: x500_est, x500_est_h0, W8 (C3), H0 timing; N1, n = 10 per reference", "stops": {}}
    anc = []
    for ref, r in anchors.items():
        old = A5.A3.latest(f"e2_est_b1_{ref}_seed1_2*")
        if r and old:
            anc.append({"ref": ref, "diff_m": AO2.A2.analyze_b0(AO2.A2.load(r))["rmse_3d_m"]
                        - AO2.A2.analyze_b0(AO2.A2.load(old))["rmse_3d_m"]})
    rng = {ref: [runs[("b1", ref, s)]["rmse_3d_m"] for s in SEEDS if runs[("b1", ref, s)]] for ref in REF.NAMES}
    complete = all(v is not None for v in runs.values()) and all(anchors.values())
    out["stops"] = {"anchors": anc, "anchor_over_1cm": [x for x in anc if abs(x["diff_m"]) > 0.01],
                    "anchors_missing": [r for r, v in anchors.items() if not v],
                    "b1_range_m": {k: (max(v) - min(v)) if v else None for k, v in rng.items()},
                    "b1_range_over_1cm": [k for k, v in rng.items() if v and max(v) - min(v) > 0.01], "complete": complete}
    stop = bool(out["stops"]["anchor_over_1cm"] or out["stops"]["anchors_missing"] or out["stops"]["b1_range_over_1cm"]
                or not complete)
    out["stopped_before_pairing"] = stop
    if not stop:
        def diffs(a, b):
            return {ref: [runs[(a, ref, s)]["rmse_3d_m"] - runs[(b, ref, s)]["rmse_3d_m"] for s in SEEDS] for ref in REF.NAMES}

        def fails(a):
            return {ref: [s for s in SEEDS if not AO2.run_ok(runs[(a, ref, s)])] for ref in REF.NAMES}

        def tilt(a):
            return [f"{a}_{r}_seed{s}" for (aa, r, s), v in runs.items() if aa == a and v
                    and v["supervisor"]["counts"].get("tilt", 0) > 0]

        def other(a):
            return [f"{a}_{r}_seed{s}" for (aa, r, s), v in runs.items() if aa == a and v and not AO2.run_ok(v)
                    and v["supervisor"]["counts"].get("tilt", 0) == 0]
        b1_tilt = tilt("b1")
        for name, arm in (("outcome1_C3_vs_B1", "c3"), ("outcome3_C3N_vs_B1", "c3n")):
            d = diffs(arm, "b1")
            cat, meds = category(d, fails(arm), bool(tilt(arm) or b1_tilt), bool(other(arm)))
            out[name] = {"category": cat, "median_diff_m": meds, "diffs_m": d, "tilt_stops": tilt(arm) + b1_tilt,
                         "other_failures": other(arm), "range_m": {r: [min(x), max(x)] for r, x in d.items()}}
        d = diffs("c3n", "c3")
        meds = {r: float(np.median(x)) for r, x in d.items()}
        neg = {r: int(np.sum(np.array(x) < 0)) for r, x in d.items()}
        if all(meds[r] < -DELTA_M and neg[r] >= 8 for r in d):
            cat = "improves"
        elif all(abs(m) <= DELTA_M for m in meds.values()):
            cat = "no effect"
        elif all(m > DELTA_M for m in meds.values()):
            cat = "worse"
        else:
            cat = "mixed"
        out["outcome2_C3N_vs_C3"] = {"category": cat, "median_diff_m": meds, "negative_pairs": neg, "diffs_m": d}
    rep = {}
    for arm in ARMS:
        for ref in REF.NAMES:
            rows = []
            for s in SEEDS:
                r, p = runs[(arm, ref, s)], paths[(arm, ref, s)]
                if not r:
                    continue
                lo, hi = AC.split_rmse(D.load(p))
                row = {k: r.get(k) for k in ("rmse_3d_m", "cross_rms_m", "along_rms_m", "peak_m", "peak_t_s",
                                              "max_tilt_deg", "missed_deadlines")}
                row.update({"rmse_t_lt5_m": lo, "rmse_t_ge5_m": hi, "tilt_margin_deg": 10.0 - r["max_tilt_deg"],
                            "beyond_v_valid_frac": (r.get("extrapolation") or {}).get("frac")})
                if arm == "c3n":
                    row["state_est_ticks"] = json.loads((p / "arena.json").read_text()).get("state_est_ticks")
                rows.append(row)
            rep[f"{arm}_{ref}"] = rows
    out["report"] = rep
    out["live_start_errors_steady"] = {arm: start_errors([paths[(arm, r, s)] for r in REF.NAMES for s in SEEDS
                                                          if paths[(arm, r, s)]]) for arm in ("c3", "c3n")}
    (LOGS / "n1_eval.json").write_text(json.dumps(out, indent=1, default=float))
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("spec", "evaluate"))
    a = ap.parse_args(argv)
    if a.what == "spec":
        (SPECS / "n1.txt").write_text(spec())
        print(SPECS / "n1.txt")
        return 0
    res = evaluate()
    print(json.dumps({k: v for k, v in res.items() if k != "report"}, indent=1, default=float)[:9000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
