"""(c), the rate-window study (X500, SIL; pre-registered in .copilot/chats/2026-12-05-claude-to-claude-x500-go-s-and-c.md
section 3). OFFLINE (not during Gazebo runs).

Sets (base T1: W3 weights, 8 deg box, 10 x 40, x500_est_h0, H0 timing; z window unchanged):
  C0  du_max_xy 12.5 (0.0972 m/s per stage, as now), start as now                       PX4CL_W 8   (anchor, not selectable)
  C1  du_max_xy 25.714 (0.2 m/s per stage), start as now                                PX4CL_W 13
  C2  du_max_xy 51.429 (0.4 m/s per stage), start as now                                PX4CL_W 14
  C3  du_max_xy 12.5, reference start (arena_node --ref-start)                          PX4CL_W 8,  REFSTART 1
  C4  du_max_xy 25.714, reference start                                                 PX4CL_W 13, REFSTART 1
  spec   writes sitl/specs/c_tune.txt: R1, seeds 121-123, 15 runs
  tune   selection: among C1-C4 with all three runs valid (complete, no supervisor stop - tilt > 10 deg fails -, no
         Offboard loss, no net contact, no missed deadline), the lowest median 3-D RMSE; within 1 cm of it tied, broken in
         the order C3, C1, C4, C2. None -> "fail at tuning". Writes sitl/specs/c_eval.txt (selected vs fresh B1, R1/R2 x
         seeds 1-5, interleaved, first arm alternating).
  evaluate  stop checks (fresh B1 within 1 cm of E2 B1; B1 range <= 1 cm; 20 runs), pairing by seed, delta 1 cm.
         PRIMARY: "better" (H0 rule, both references) / "acceptable" (median <= +1 cm both, zero tilt stops, no other
         supervisor stop or net contact of the selected set) / "fail".
         SECONDARY: the selected set's median peak error (truth) <= B1's median peak + 20 mm on both references.
         Also: the transient share of the squared-error gap to B1 (d_model_error.gap_shares), against C0's - C0 on the
         evaluation seeds is option 2's T1 block (o2_eval_T1_*: the same configuration and seeds); RMSE t < 5 s and t >= 5 s;
         cross/along RMS, max tilt, setpoints beyond v_valid, missed deadlines; the first-second share of ticks with the
         first stage at the set's rate bound; the share of ticks whose predicted plan reaches the 8 deg a-box.

    /usr/bin/python3 -s app/x500/analyze_c.py spec|tune|evaluate
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_h0 as AH0  # noqa: E402
import analyze_o2 as AO2  # noqa: E402
import analyze_s5b as A5  # noqa: E402
import d_model_error as D  # noqa: E402
import planner_cl as PC  # noqa: E402
import references as REF  # noqa: E402

LOGS = A5.LOGS
SPECS = HERE / "sitl/specs"
SETS = {"C0": (8, 0, 12.5), "C1": (13, 0, 25.714), "C2": (14, 0, 51.429), "C3": (8, 1, 12.5), "C4": (13, 1, 25.714)}
SELECTABLE = ("C1", "C2", "C3", "C4")
ORDER = ("C3", "C1", "C4", "C2")
TUNE_SEEDS = (121, 122, 123)
EVAL_SEEDS = (1, 2, 3, 4, 5)
TIE_M = DELTA_M = 0.01
PEAK_MARGIN_M = 0.020
BOX = 0.9749
LABEL = ("SIL: x500_est (PX4 v1.17 SITL + Gazebo), PX4CL point x500_est_h0, float C model, H0 timing; (c) rate-window study")


def spec() -> str:
    lines = ["# (c) tuning (2026-12-05): C0-C4 (analyze_c.SETS), R1, seeds 121-123, 15 runs. du_max_xy normalized with the",
             "# x500_est_h0 box (0.778 m/s = 100): C0/C3 12.5 (0.0972 m/s per stage, as now; W8), C1/C4 25.714 (0.2; W13),",
             "# C2 51.429 (0.4; W14); C3/C4 with the reference start (REFSTART 1 = arena_node --ref-start).",
             "# Run with MODEL=x500_est_mocap PX4CL_POINT=x500_est_h0 (binaries: build_px4cl.py --w 8 13 14 --point x500_est_h0).",
             "# STAGE TAG MODE REF SEED LEAD_S WEIGHTS REFSTART"]
    for s in TUNE_SEEDS:
        for name, (w, rs, _) in SETS.items():
            lines.append(f"c tune_{name}_R1_seed{s} px4cl R1 {s} 0.0 {w} {rs}")
    return "\n".join(lines) + "\n"


def plan_stats(run: Path, du_xy: float) -> dict:
    """First-second share of ticks with the first stage at the rate bound; share of ticks whose plan reaches the a-box."""
    info = json.loads((run / "arena.json").read_text())
    S = A5.unpack_solves(np.load(run / "solves.npz")["a"], 3)
    t_rel = S["t_apply"][:, 0] - info["active_t0"]
    at_bound = np.array([np.any(np.abs(np.abs(S["useq"][j][0][:2] - S["u_curr"][j][:2]) - du_xy) < 1e-3)
                         for j in range(len(t_rel))])
    box = []
    for j in range(0, len(t_rel), 2):
        st = PC.rollout(S["x_pred"][j], S["useq"][j])
        box.append(bool(np.any(np.abs(st[:, 6:8]) >= BOX - 1e-3)))
    first = t_rel < 1.0
    return {"first_second_at_rate_bound_share": float(np.mean(at_bound[first])) if first.any() else None,
            "plan_reaches_a_box_share": float(np.mean(box)) if box else None}


def safe_analyze(run: Path) -> dict:
    """AH0.analyze; a run that stopped within the first 5 s has no t >= 5 s samples: its basic metrics, with the
    after-5-s metrics set to None (the run is invalid anyway: a supervisor stop)."""
    try:
        return AH0.analyze(run)
    except ValueError:
        r = A5.analyze_run(run)
        r.update({"rmse_t5_m": None, "peak_m": None, "peak_t_s": None, "peak_after_t5_m": None, "short_run": True})
        return r


def tune() -> dict:
    PC.use_point(AH0.POINT)
    A5.validated_params = AH0.h0_params
    table = {}
    for name, (w, rs, du) in SETS.items():
        runs = [A5.A3.latest(f"c_tune_{name}_R1_seed{s}_*") for s in TUNE_SEEDS]
        res = [safe_analyze(r) if r else None for r in runs]
        ok = [x is not None and AO2.run_ok(x) for x in res]
        rm = [x["rmse_3d_m"] for x in res if x]
        table[name] = {"w": w, "ref_start": rs, "du_max_xy": du, "runs": [r.name if r else None for r in runs],
                       "rmse_3d_m": rm, "median_rmse_m": float(np.median(rm)) if len(rm) == 3 else None,
                       "all_valid": all(ok), "max_tilt_deg": [x["max_tilt_deg"] for x in res if x],
                       "peak_m": [x.get("peak_m") for x in res if x], "rmse_t5_m": [x.get("rmse_t5_m") for x in res if x],
                       "failures": [x["supervisor"]["reasons"] for x in res if x and not AO2.run_ok(x)],
                       "plan_stats": [plan_stats(r, du) for r in runs if r]}
    cand = [n for n in SELECTABLE if table[n]["all_valid"] and table[n]["median_rmse_m"] is not None]
    if not cand:
        sel = {"set": None, "outcome": "fail at tuning: no selectable set"}
    else:
        best = min(table[n]["median_rmse_m"] for n in cand)
        tied = [n for n in cand if table[n]["median_rmse_m"] <= best + TIE_M]
        pick = min(tied, key=ORDER.index)
        sel = {"set": pick, "w": SETS[pick][0], "ref_start": SETS[pick][1], "du_max_xy": SETS[pick][2],
               "median_rmse_m": table[pick]["median_rmse_m"], "best_median_m": best, "tied_within_1cm": tied}
    complete = all(len(t["rmse_3d_m"]) == 3 for t in table.values())
    out = {"label": LABEL, "complete": complete, "table": table, "selection": sel}
    (LOGS / "c_tune.json").write_text(json.dumps(out, indent=1, default=float))
    if complete and sel["set"]:
        lines = [f"# (c) evaluation block: selected {sel['set']} (PX4CL_W {sel['w']}, REFSTART {sel['ref_start']}) vs fresh B1,",
                 "# R1/R2 x seeds 1-5, interleaved, first arm alternating. MODEL=x500_est_mocap PX4CL_POINT=x500_est_h0.",
                 "# STAGE TAG MODE REF SEED LEAD_S WEIGHTS REFSTART"]
        k = 0
        for s in EVAL_SEEDS:
            for ref in REF.NAMES:
                arms = [f"c eval_{sel['set']}_{ref}_seed{s} px4cl {ref} {s} 0.0 {sel['w']} {sel['ref_start']}",
                        f"c b1_{ref}_seed{s} b1 {ref} {s} 0.0"]
                lines += arms if k % 2 == 0 else arms[::-1]
                k += 1
        (SPECS / "c_eval.txt").write_text("\n".join(lines) + "\n")
    return out


def split_rmse(d) -> tuple[float, float]:
    w = (d["tg"] >= d["t0"]) & (d["tg"] <= d["t1"])
    ta = d["tg"][w] - d["t0"]
    e = np.array([REF.path_errors(d["ref"], t, d["Xg"][i, 0:3], d["yaw"])["e3d"] for i, t in zip(np.nonzero(w)[0], ta)])
    return float(np.sqrt(np.mean(e[ta < 5] ** 2))), float(np.sqrt(np.mean(e[ta >= 5] ** 2)))


def evaluate() -> dict:
    PC.use_point(AH0.POINT)
    A5.validated_params = AH0.h0_params
    sel = json.loads((LOGS / "c_tune.json").read_text())["selection"]
    if not sel.get("set"):
        raise SystemExit("no selected set")
    name = sel["set"]
    runs, paths = {}, {}
    for ref in REF.NAMES:
        for s in EVAL_SEEDS:
            for arm, pre in (("sel", f"c_eval_{name}_{ref}_seed{s}_*"), ("b1", f"c_b1_{ref}_seed{s}_*"),
                             ("c0", f"o2_eval_T1_{ref}_seed{s}_*"), ("b1_o2", f"o2_b1_{ref}_seed{s}_*")):
                r = A5.A3.latest(pre)
                paths[(arm, ref, s)] = r
                runs[(arm, ref, s)] = AH0.analyze(r) if r else None
    out = {"label": LABEL, "selected": sel, "delta_m": DELTA_M, "stops": {}, "comparison": {}}
    reg, missing = [], []
    for ref in REF.NAMES:
        for s in EVAL_SEEDS:
            old, new = A5.A3.latest(f"e2_est_b1_{ref}_seed{s}_2*"), runs[("b1", ref, s)]
            if not old:
                missing.append({"ref": ref, "seed": s})
            if old and new:
                ro = AO2.A2.analyze_b0(AO2.A2.load(old))["rmse_3d_m"]
                reg.append({"ref": ref, "seed": s, "diff_m": new["rmse_3d_m"] - ro})
    rng = {ref: [runs[("b1", ref, s)]["rmse_3d_m"] for s in EVAL_SEEDS if runs[("b1", ref, s)]] for ref in REF.NAMES}
    complete = all(runs[(a, r, s)] is not None for a in ("sel", "b1") for r in REF.NAMES for s in EVAL_SEEDS)
    out["stops"] = {"b1_regression": reg, "b1_regression_over_1cm": [x for x in reg if abs(x["diff_m"]) > 0.01],
                    "b1_regression_missing_e2": missing,
                    "b1_range_m": {k: (max(v) - min(v)) if v else None for k, v in rng.items()},
                    "b1_range_over_1cm": [k for k, v in rng.items() if v and max(v) - min(v) > 0.01], "complete": complete}
    stop = bool(out["stops"]["b1_regression_over_1cm"] or missing or out["stops"]["b1_range_over_1cm"] or not complete)
    out["stopped_before_pairing"] = stop
    if stop:
        (LOGS / "c_eval.json").write_text(json.dumps(out, indent=1, default=float))
        return out
    verdicts, meds, peaks = {}, {}, {}
    for ref in REF.NAMES:
        pairs = [{"seed": s, "sel_m": runs[("sel", ref, s)]["rmse_3d_m"], "b1_m": runs[("b1", ref, s)]["rmse_3d_m"],
                  "diff_m": runs[("sel", ref, s)]["rmse_3d_m"] - runs[("b1", ref, s)]["rmse_3d_m"]} for s in EVAL_SEEDS]
        diffs = [p["diff_m"] for p in pairs]
        fails = [s for s in EVAL_SEEDS if not AO2.run_ok(runs[("sel", ref, s)])]
        meds[ref], verdicts[ref] = float(np.median(diffs)), A5.decide(diffs, fails, DELTA_M)
        ps = [runs[("sel", ref, s)]["peak_m"] for s in EVAL_SEEDS]
        pb = [runs[("b1", ref, s)]["peak_m"] for s in EVAL_SEEDS]
        peaks[ref] = {"sel_median_m": float(np.median(ps)), "b1_median_m": float(np.median(pb)),
                      "pass": bool(np.median(ps) <= np.median(pb) + PEAK_MARGIN_M)}
        out["comparison"][ref] = {"pairs": pairs, "median_diff_m": meds[ref], "range_m": [min(diffs), max(diffs)],
                                  "failed_selected_seeds": fails, "h0_rule": verdicts[ref], "note": "n = 5: exploratory"}
    tilt = [f"{a}_{r}_seed{s}" for (a, r, s), v in runs.items() if a in ("sel", "b1") and v
            and v["supervisor"]["counts"].get("tilt", 0) > 0]
    other = [f"sel_{r}_seed{s}" for (a, r, s), v in runs.items() if a == "sel" and v and not AO2.run_ok(v)
             and f"sel_{r}_seed{s}" not in tilt]
    out["tilt_stops"], out["other_selected_failures"] = tilt, other
    if all(v == "better" for v in verdicts.values()):
        out["outcome"] = "better"
    elif all(m <= DELTA_M for m in meds.values()) and not tilt and not other:
        out["outcome"] = "acceptable"
    else:
        out["outcome"] = "fail"
    out["secondary_peak"] = {"rule": "selected median peak <= B1 median peak + 20 mm, both references", "refs": peaks,
                             "transient_fixed": all(p["pass"] for p in peaks.values())}
    # transient share of the squared-error gap: selected vs fresh B1, and C0 (option 2's T1 block) vs its own fresh B1
    shares = {}
    for arm, barm in (("sel", "b1"), ("c0", "b1_o2")):
        keys = [(r, s) for r in REF.NAMES for s in EVAL_SEEDS if paths[(arm, r, s)] and paths[(barm, r, s)]]
        g = D.gap_shares([(s, D.load(paths[(arm, r, s)])) for r, s in keys], [D.load(paths[(barm, r, s)]) for r, s in keys])
        shares[arm] = {"median_transient_share": float(np.median([x["transient_share_of_sq_gap"] for x in g])), "per_seed": g}
    out["transient_share"] = shares
    rep = {}
    for arm in ("sel", "b1", "c0"):
        for ref in REF.NAMES:
            rows = []
            for s in EVAL_SEEDS:
                r, p = runs[(arm, ref, s)], paths[(arm, ref, s)]
                if not r:
                    continue
                lo, hi = split_rmse(D.load(p))
                row = {k: r.get(k) for k in ("rmse_3d_m", "cross_rms_m", "along_rms_m", "peak_m", "peak_t_s",
                                              "max_tilt_deg", "missed_deadlines")}
                row.update({"rmse_t_lt5_m": lo, "rmse_t_ge5_m": hi,
                            "beyond_v_valid_frac": (r.get("extrapolation") or {}).get("frac")})
                if arm != "b1":
                    row.update(plan_stats(p, sel["du_max_xy"] if arm == "sel" else 12.5))
                rows.append(row)
            rep[f"{arm}_{ref}"] = rows
    out["report"] = rep
    (LOGS / "c_eval.json").write_text(json.dumps(out, indent=1, default=float))
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("spec", "tune", "evaluate"))
    a = ap.parse_args(argv)
    if a.what == "spec":
        (SPECS / "c_tune.txt").write_text(spec())
        print(SPECS / "c_tune.txt")
        return 0
    res = tune() if a.what == "tune" else evaluate()
    print(json.dumps({k: v for k, v in res.items() if k not in ("report",)}, indent=1, default=float)[:8000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
