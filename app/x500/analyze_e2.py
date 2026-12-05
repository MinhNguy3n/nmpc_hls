"""Offline analysis of the E2 block (2026-12-02; run AFTER Gazebo has stopped; never alongside a run).
Label: SITL, X500 ESTIMATE (app/x500/params/x500_est.yaml: mass 2.1 kg (user), inertia = MDPI 2021 X500 scaled to
2.1 kg, propulsion = PX4's gz x500 model; PX4 stock gains with the rate gains scaled for the inertia), B0 and B1 only.

Runs: e2_est_{b0,b1}_{R1,R2}_seed{1..5} (the latest folder with arena.json per tag), model x500_est_mocap.
Per run: analyze_s2.analyze_b0 (ground-truth 3-D RMSE, along/cross-track, max error, tilt, fence margin, validity)
and analyze_s6.time_errors (RMSE over t >= 5 s, peak error). Descriptive only (no pre-registered rule):
per arm and reference the median and range; paired by seed B1 - B0; and the mockup's S6 block (s6_blk_b0/b1, the
same references and seeds) alongside, as context for how far the realistic airframe moves the baseline.

    /usr/bin/python3 app/x500/analyze_e2.py
"""

from __future__ import annotations

import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_s2 as A2  # noqa: E402
import analyze_s6 as AS6  # noqa: E402

LOGS = AS6.LOGS
LABEL = ("SITL, X500 estimate (mass 2.1 kg user; inertia MDPI 2021 scaled; propulsion PX4 gz x500 model), PX4 stock "
         "gains (rate gains scaled for the inertia); B0 and B1")
ARMS = ("b0", "b1")
REFS = ("R1", "R2")
SEEDS = (1, 2, 3, 4, 5)
KEYS = ("rmse_3d_m", "cross_rms_m", "along_rms_m", "along_mean_m", "max_error_m", "rmse_t5_m", "peak_m",
        "max_tilt_deg", "min_fence_margin_m")


def latest(prefix: str) -> Path | None:
    runs = sorted(p for p in LOGS.glob(f"{prefix}_2026*") if (p / "arena.json").exists())
    return runs[-1] if runs else None


def metrics(run: Path) -> dict:
    d = A2.load(run)
    r = A2.analyze_b0(d)
    r.update(AS6.time_errors(d))
    r["run"] = run.name
    r["net_contacts"] = d["info"].get("net_contacts", {}).get("n_samples", 0)
    r["valid"] = bool(r["valid"] and r["net_contacts"] == 0)
    r.pop("supervisor", None)
    return r


def block(prefix_fmt: str) -> dict:
    out, missing = {}, []
    for arm in ARMS:
        for ref in REFS:
            for s in SEEDS:
                run = latest(prefix_fmt.format(arm=arm, ref=ref, s=s))
                if run is None:
                    missing.append((arm, ref, s))
                    continue
                out[(arm, ref, s)] = metrics(run)
    return out, missing


def summary(rec: dict) -> dict:
    res = {}
    for arm in ARMS:
        for ref in REFS:
            rows = [rec[(arm, ref, s)] for s in SEEDS if (arm, ref, s) in rec]
            if not rows:
                continue
            res[f"{arm}_{ref}"] = {"n": len(rows), "valid": sum(r["valid"] for r in rows),
                                   **{k: {"median": float(np.median([r[k] for r in rows])),
                                          "range": [float(min(r[k] for r in rows)), float(max(r[k] for r in rows))]}
                                      for k in KEYS}}
    for ref in REFS:
        d = [rec[("b1", ref, s)]["rmse_3d_m"] - rec[("b0", ref, s)]["rmse_3d_m"]
             for s in SEEDS if ("b1", ref, s) in rec and ("b0", ref, s) in rec]
        dc = [rec[("b1", ref, s)]["cross_rms_m"] - rec[("b0", ref, s)]["cross_rms_m"]
              for s in SEEDS if ("b1", ref, s) in rec and ("b0", ref, s) in rec]
        if d:
            res[f"b1-b0_{ref}"] = {"n": len(d), "rmse_3d_diffs_m": d, "median_m": float(np.median(d)),
                                   "range_m": [min(d), max(d)], "cross_median_m": float(np.median(dc))}
    return res


def main() -> int:
    est, miss = block("e2_est_{arm}_{ref}_seed{s}")
    mock, mmiss = block("s6_blk_{arm}_{ref}_seed{s}")
    out = {"label": LABEL, "missing_e2": miss, "e2": summary(est), "s6_mockup_context": summary(mock),
           "missing_s6": mmiss,
           "per_run_e2": {f"{a}_{r}_seed{s}": v for (a, r, s), v in est.items()}}
    (LOGS / "e2_summary.json").write_text(json.dumps(out, indent=1, default=float))
    print("missing E2 runs:", miss)
    for k, v in out["e2"].items():
        if k.startswith("b1-b0"):
            print(f"{k}: median {1e3 * v['median_m']:+.0f} mm (range {1e3 * v['range_m'][0]:+.0f} .. "
                  f"{1e3 * v['range_m'][1]:+.0f}), cross {1e3 * v['cross_median_m']:+.0f} mm")
        else:
            m = out["s6_mockup_context"].get(k, {})
            print(f"{k}: valid {v['valid']}/{v['n']}, RMSE {1e3 * v['rmse_3d_m']['median']:.0f} mm "
                  f"({1e3 * v['rmse_3d_m']['range'][0]:.0f}-{1e3 * v['rmse_3d_m']['range'][1]:.0f}), cross "
                  f"{1e3 * v['cross_rms_m']['median']:.0f}, along {1e3 * v['along_rms_m']['median']:.0f} (mean "
                  f"{1e3 * v['along_mean_m']['median']:+.0f}), max {1e3 * v['max_error_m']['median']:.0f}, tilt "
                  f"{v['max_tilt_deg']['median']:.1f} deg, fence {v['min_fence_margin_m']['median']:.2f} m"
                  + (f" | mockup S6 RMSE {1e3 * m['rmse_3d_m']['median']:.0f} mm" if m else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
