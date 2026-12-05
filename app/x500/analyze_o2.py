"""Option 2 (X500 re-tuning on x500_est; pre-registered in .copilot/chats/2026-12-05-claude-x500-reply-g-option2-prereg.md
section 3, with T4 replaced by T4' at the user's request before any tuning run,
.copilot/chats/2026-12-05-claude-to-claude-x500-go-option2-g3.md section 2). SIL. OFFLINE (not during Gazebo runs).

  tune      the 18 tuning runs (spec sitl/specs/o2_tune.txt: T0-T5 = PX4CL_W 7-12, R1, seeds 111-113): per set the three
            3-D RMSEs and validity; selection = among T1-T5 with all three runs valid (complete, no supervisor stop -
            a tilt above 10 deg is a failure -, no Offboard loss, no net contact, no missed deadline), the lowest median
            3-D RMSE; sets within 1 cm of it are tied and the tie goes to the order T1, T2, T3, T5, T4'. T0 (W3) is the
            anchor and not selectable. No selectable set -> "fail at tuning". Writes sitl/specs/o2_eval.txt for the
            selected set (R1, R2 x seeds 1-5 x {selected, fresh B1}, interleaved by seed, first arm alternating).
  evaluate  the evaluation block: stop checks (each fresh B1 within 1 cm of its E2 B1, B1 range <= 1 cm per reference,
            all 20 runs present), then pairing by seed (selected - B1), delta = 1 cm:
              "better"      the H0 rule on both references (median < -1 cm, all five < 0, no failed selected run)
              "acceptable"  median <= +1 cm on both references, zero tilt stops across the block (B1 included), and no
                            other supervisor stop or net contact of the selected set
              otherwise     "fail"
            Reported in every case: 3-D RMSE, cross/along-track RMS, RMSE t >= 5 s, peak error and its time (start
            transient), peak after 5 s, max tilt, share of setpoints beyond v_valid_xy, missed deadlines.

    /usr/bin/python3 -s app/x500/analyze_o2.py tune
    /usr/bin/python3 -s app/x500/analyze_o2.py evaluate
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
import analyze_s2 as A2  # noqa: E402
import analyze_s5b as A5  # noqa: E402
import build_px4cl as BP  # noqa: E402
import planner_cl as PC  # noqa: E402
import references as REF  # noqa: E402

LOGS = A5.LOGS
LABEL = ("SIL: x500_est (PX4 v1.17 SITL + Gazebo), PX4CL point x500_est_h0, float C model, charged delay as H0 "
         "(engine_10x40 distribution + 4 ms); option 2 re-tuning")
SETS = {name: w for w, (name, *_rest) in BP.O2_SETS.items() if 7 <= w <= 12}   # option 2 only: "T0" -> 7, ...
SELECTABLE = ("T1", "T2", "T3", "T4'", "T5")
ORDER = ("T1", "T2", "T3", "T5", "T4'")                               # simplicity order (T4' last, user's change)
TUNE_SEEDS = (111, 112, 113)
EVAL_SEEDS = (1, 2, 3, 4, 5)
TIE_M = DELTA_M = 0.01
SPECS = HERE / "sitl/specs"


def tag(name: str) -> str:
    return name.replace("'", "p")                                     # T4' -> T4p in folder names


def tune_spec() -> str:
    lines = ["# Option 2 tuning (2026-12-05): T0-T5 = PX4CL_W 7-12 (build_px4cl.O2_SETS), R1, seeds 111-113, 18 runs.",
             "# T4 (R = 1 LSB) replaced by T4' (Q 3, Qf 30, 8 deg box) at the user's request before any tuning run.",
             "# Run with MODEL=x500_est_mocap PX4CL_POINT=x500_est_h0 (binaries: build_px4cl.py --w 7..12 --point x500_est_h0).",
             "# STAGE TAG MODE REF SEED LEAD_S [WEIGHTS]"]
    for s in TUNE_SEEDS:
        for name, w in SETS.items():
            lines.append(f"o2 tune_{tag(name)}_R1_seed{s} px4cl R1 {s} 0.0 {w}")
    return "\n".join(lines) + "\n"


def run_ok(r: dict) -> bool:
    return bool(r["valid"] and r["net_contacts"] == 0 and not r.get("missed_deadlines"))


def tune() -> dict:
    PC.use_point(AH0.POINT)
    A5.validated_params = AH0.h0_params
    table = {}
    for name in SETS:
        runs = [A5.A3.latest(f"o2_tune_{tag(name)}_R1_seed{s}_*") for s in TUNE_SEEDS]
        res = [AH0.analyze(r) if r else None for r in runs]
        ok = [x is not None and run_ok(x) for x in res]
        rm = [x["rmse_3d_m"] for x in res if x]
        table[name] = {"w": SETS[name], "runs": [r.name if r else None for r in runs], "rmse_3d_m": rm,
                       "median_rmse_m": float(np.median(rm)) if len(rm) == 3 else None, "all_valid": all(ok),
                       "max_tilt_deg": [x["max_tilt_deg"] for x in res if x],
                       "failures": [x["supervisor"]["reasons"] for x in res if x and not run_ok(x)],
                       "peak_m": [x.get("peak_m") for x in res if x], "rmse_t5_m": [x.get("rmse_t5_m") for x in res if x]}
    cand = [n for n in SELECTABLE if table[n]["all_valid"] and table[n]["median_rmse_m"] is not None]
    if not cand:
        sel = {"set": None, "outcome": "fail at tuning: no selectable set"}
    else:
        best = min(table[n]["median_rmse_m"] for n in cand)
        tied = [n for n in cand if table[n]["median_rmse_m"] <= best + TIE_M]
        pick = min(tied, key=ORDER.index)
        sel = {"set": pick, "w": SETS[pick], "median_rmse_m": table[pick]["median_rmse_m"], "best_median_m": best,
               "tied_within_1cm": tied}
    complete = all(len(t["rmse_3d_m"]) == 3 for t in table.values())
    out = {"label": LABEL, "complete": complete, "table": table, "selection": sel}
    (LOGS / "o2_tune.json").write_text(json.dumps(out, indent=1, default=float))
    if complete and sel["set"]:
        lines = [f"# Option 2 evaluation block: selected {sel['set']} (PX4CL_W {sel['w']}) vs fresh B1, R1/R2 x seeds 1-5,",
                 "# interleaved by seed, first arm alternating (as h0_sil.txt). MODEL=x500_est_mocap PX4CL_POINT=x500_est_h0.",
                 "# STAGE TAG MODE REF SEED LEAD_S [WEIGHTS]"]
        k = 0
        for s in EVAL_SEEDS:
            for ref in REF.NAMES:
                arms = [f"o2 eval_{tag(sel['set'])}_{ref}_seed{s} px4cl {ref} {s} 0.0 {sel['w']}",
                        f"o2 b1_{ref}_seed{s} b1 {ref} {s} 0.0"]
                lines += arms if k % 2 == 0 else arms[::-1]
                k += 1
        (SPECS / "o2_eval.txt").write_text("\n".join(lines) + "\n")
    return out


def evaluate() -> dict:
    PC.use_point(AH0.POINT)
    A5.validated_params = AH0.h0_params
    sel = json.loads((LOGS / "o2_tune.json").read_text())["selection"]
    if not sel.get("set"):
        raise SystemExit("no selected set")
    name = sel["set"]
    runs = {}
    for ref in REF.NAMES:
        for s in EVAL_SEEDS:
            for arm, pre in (("sel", f"o2_eval_{tag(name)}_{ref}_seed{s}_*"), ("b1", f"o2_b1_{ref}_seed{s}_*")):
                r = A5.A3.latest(pre)
                runs[(arm, ref, s)] = AH0.analyze(r) if r else None
    out = {"label": LABEL, "selected": sel, "delta_m": DELTA_M, "stops": {}, "comparison": {},
           "runs": {f"{a}_{r}_seed{s}": v for (a, r, s), v in runs.items()}}
    reg, missing = [], []
    for ref in REF.NAMES:
        for s in EVAL_SEEDS:
            old, new = A5.A3.latest(f"e2_est_b1_{ref}_seed{s}_2*"), runs[("b1", ref, s)]
            if not old:
                missing.append({"ref": ref, "seed": s})
            if old and new:
                ro = A2.analyze_b0(A2.load(old))["rmse_3d_m"]
                reg.append({"ref": ref, "seed": s, "e2_m": ro, "fresh_m": new["rmse_3d_m"], "diff_m": new["rmse_3d_m"] - ro})
    rng = {ref: [runs[("b1", ref, s)]["rmse_3d_m"] for s in EVAL_SEEDS if runs[("b1", ref, s)]] for ref in REF.NAMES}
    complete = all(v is not None for v in runs.values())
    out["stops"] = {"b1_regression": reg, "b1_regression_over_1cm": [x for x in reg if abs(x["diff_m"]) > 0.01],
                    "b1_regression_missing_e2": missing,
                    "b1_range_m": {k: (max(v) - min(v)) if v else None for k, v in rng.items()},
                    "b1_range_over_1cm": [k for k, v in rng.items() if v and max(v) - min(v) > 0.01],
                    "complete": complete}
    stop = bool(out["stops"]["b1_regression_over_1cm"] or missing or out["stops"]["b1_range_over_1cm"] or not complete)
    out["stopped_before_pairing"] = stop
    if not stop:
        verdicts, meds = {}, {}
        for ref in REF.NAMES:
            pairs = [{"seed": s, "sel_m": runs[("sel", ref, s)]["rmse_3d_m"], "b1_m": runs[("b1", ref, s)]["rmse_3d_m"],
                      "diff_m": runs[("sel", ref, s)]["rmse_3d_m"] - runs[("b1", ref, s)]["rmse_3d_m"]} for s in EVAL_SEEDS]
            diffs = [p["diff_m"] for p in pairs]
            fails = [s for s in EVAL_SEEDS if not run_ok(runs[("sel", ref, s)])]
            meds[ref] = float(np.median(diffs))
            verdicts[ref] = A5.decide(diffs, fails, DELTA_M)
            out["comparison"][ref] = {"pairs": pairs, "median_diff_m": meds[ref], "range_m": [min(diffs), max(diffs)],
                                      "failed_selected_seeds": fails, "h0_rule": verdicts[ref], "note": "n = 5: exploratory"}
        tilt_stops = [k for k, v in out["runs"].items() if v and v["supervisor"]["counts"].get("tilt", 0) > 0]
        other = [k for k, v in out["runs"].items() if k.startswith("sel") and v and not run_ok(v) and k not in tilt_stops]
        out["tilt_stops"], out["other_selected_failures"] = tilt_stops, other
        if all(v == "better" for v in verdicts.values()):
            out["outcome"] = "better"
        elif all(m <= DELTA_M for m in meds.values()) and not tilt_stops and not other:
            out["outcome"] = "acceptable"
        else:
            out["outcome"] = "fail"
    keys = ("rmse_3d_m", "cross_rms_m", "along_rms_m", "rmse_t5_m", "peak_m", "peak_t_s", "peak_after_t5_m",
            "max_tilt_deg", "missed_deadlines")
    out["report"] = {f"{arm}_{ref}": {k: [runs[(arm, ref, s)].get(k) if runs[(arm, ref, s)] else None for s in EVAL_SEEDS]
                                      for k in keys} | {"setpoints_beyond_v_valid_frac":
                                                        [(runs[(arm, ref, s)] or {}).get("extrapolation", {}).get("frac")
                                                         for s in EVAL_SEEDS]}
                     for arm in ("sel", "b1") for ref in REF.NAMES}
    (LOGS / "o2_eval.json").write_text(json.dumps(out, indent=1, default=float))
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("spec", "tune", "evaluate"))
    a = ap.parse_args(argv)
    if a.what == "spec":
        (SPECS / "o2_tune.txt").write_text(tune_spec())
        print(SPECS / "o2_tune.txt")
        return 0
    res = tune() if a.what == "tune" else evaluate()
    print(json.dumps({k: v for k, v in res.items() if k not in ("runs", "report")}, indent=1, default=float)[:8000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
