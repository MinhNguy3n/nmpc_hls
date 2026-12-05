"""H2 HIL engineering check (X500 HIL, handoff 2026-12-04 section 2.H2.3): R1, seeds 1-2, W3 on the KV260 board
solver, Gazebo SITL plant. OFFLINE (run only when no Gazebo run is going). Label: HIL engineering; this shows only
that the loop closes through the board. It is NOT a tracking comparison: no verdict against SIL or B1.

Per HIL run (h2_hil_w3_R1_seed{s}_*, latest; or --runs):
  link       arena.json "hil": ticks, missed ticks (timeouts at the 50 ms wall deadline, late after t_apply,
             skipped), max consecutive, the pre-registered limits and link_fail, RTT / server compute / PL run time
  safety     supervisor result and reasons, net contacts (truth), Offboard losses (failsafe log), max tilt
  plan vs SIL, two views:
    (a) same inputs: up to --n ticks (RNG seed 2026) of the HIL run's own solver inputs, each solved offline by the
        float C model (PSO seed 1 + i, and 1001 + i for the noise floor); metrics as the bench rule: |J_common(board)
        - J_common(float)| and |v_sp,0(board) - v_sp,0(float)| against float-vs-float (median, p90). The board plan
        is the one the run applied (solves.npz useq).
    (b) same seed: the HIL run's 3-D RMSE, cross-track RMS and max error next to the H0 SIL run of the same seed
        (h0_sil_w3_R1_seed{s}_*, latest), for information only (the closed loops differ in PSO randomness and
        arithmetic, so this is not a paired comparison).

    /usr/bin/python3 -s app/x500/analyze_h2.py [--seeds 1 2] [--runs DIR ...] [--n 200]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_h0 as AH0  # noqa: E402
import analyze_s2 as A2  # noqa: E402
import analyze_s5b as A5  # noqa: E402
import arith_check as AC  # noqa: E402
import build_px4cl as BP  # noqa: E402
import planner_cl as PC  # noqa: E402
import px4cl_model as M  # noqa: E402

LOGS = A5.LOGS
NH, NU = 25, 3
LABEL = ("HIL engineering: Gazebo SITL plant (x500_est), KV260 board solver (overlay-px4cl, W3, x500_est_h0, "
         "per-axis clamp) over the wired link; no tracking claim")


def q(x) -> dict:
    x = np.asarray(x, float)
    return {"median": float(np.median(x)), "p90": float(np.percentile(x, 90)), "max": float(x.max())} if x.size else {}


def same_inputs(run: Path, n: int, flt: Path) -> dict:
    S = A5.unpack_solves(np.load(run / "solves.npz")["a"], NU)
    rng = np.random.default_rng(2026)
    idx = sorted(rng.choice(len(S["k"]), size=min(n, len(S["k"])), replace=False))
    d_cost_bf, d_cost_ff, d_sp_bf, d_sp_ff = [], [], [], []
    for i, j in enumerate(idx):
        x, xref = S["x_pred"][j], S["xref"][j]
        base = [*x, *xref, *S["u_curr"][j], *S["warm"][j]]
        ub = S["useq"][j]
        jb = AC.run_tool(flt, ["cost"], [*x, *xref, *ub.ravel()])["J"][0]
        sol = []
        for sd in (1 + i, 1001 + i):
            u = np.asarray(AC.run_tool(flt, ["solve", str(sd)], base)["u"]).reshape(NH, NU)
            sol.append((AC.run_tool(flt, ["cost"], [*x, *xref, *u.ravel()])["J"][0], u[0] * M.U_SCALE))
        (jf, vf), (jf2, vf2) = sol
        d_cost_bf.append(abs(jb - jf))
        d_cost_ff.append(abs(jf - jf2))
        d_sp_bf.append(float(np.linalg.norm(ub[0] * M.U_SCALE - vf)))
        d_sp_ff.append(float(np.linalg.norm(vf - vf2)))
    within = lambda b, f: bool(np.median(b) <= np.median(f) and np.percentile(b, 90) <= np.percentile(f, 90))  # noqa: E731
    return {"n": len(idx), "cost_board_vs_float": q(d_cost_bf), "cost_float_vs_float": q(d_cost_ff),
            "sp_board_vs_float_mps": q(d_sp_bf), "sp_float_vs_float_mps": q(d_sp_ff),
            "within_pso_noise": {"cost": within(d_cost_bf, d_cost_ff), "sp": within(d_sp_bf, d_sp_ff)}}


def run_summary(run: Path, n: int, flt: Path) -> dict:
    d = A2.load(run)
    info = d["info"]
    r = AH0.analyze(run)
    out = {"run": run.name, "label": info["label"], "solver": info.get("solver"), "result": info["result"],
           "hil": info.get("hil"),
           "safety": {"supervisor_failed": info["supervisor"]["failed"], "reasons": info["supervisor"]["reasons"],
                      "net_contacts": r["net_contacts"], "offboard_losses": r.get("offboard_losses"),
                      "max_tilt_deg": info["supervisor"]["max_tilt_deg"],
                      "min_fence_margin_m": info["supervisor"]["min_fence_margin"]},
           "tracking_info_only": {k: r.get(k) for k in ("rmse_3d_m", "cross_rms_m", "max_error_m", "rmse_t5_m", "valid")}}
    out["plan_vs_sil_same_inputs"] = same_inputs(run, n, flt) if (run / "solves.npz").exists() else None
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, nargs="+", default=[1, 2])
    ap.add_argument("--ref", default="R1")
    ap.add_argument("--prefix", default="h2_hil_w3", help="run folder prefix (h2plumb_local_inject150 for the test)")
    ap.add_argument("--runs", nargs="*", default=None, help="explicit HIL run folders (instead of prefix + seeds)")
    ap.add_argument("--n", type=int, default=200)
    ap.add_argument("--out", default=str(LOGS / "h2_hil_summary.json"))
    a = ap.parse_args(argv)
    PC.use_point(AH0.POINT)
    A5.validated_params = AH0.h0_params
    flt = BP.binary(3, point=AH0.POINT, clamp="axis")
    if not flt.exists():
        raise SystemExit(f"missing {flt}")
    t0 = time.time()
    if a.runs:
        hil = [(Path(r), json.loads((Path(r) / "arena.json").read_text())["seed"]) for r in a.runs]
    else:
        hil = [(A5.A3.latest(f"{a.prefix}_{a.ref}_seed{s}_*"), s) for s in a.seeds]
    res = {"label": LABEL, "note": "engineering check: no verdict against SIL or B1", "runs": []}
    for run, s in hil:
        if run is None:
            res["runs"].append({"seed": s, "missing": True})
            continue
        r = run_summary(Path(run), a.n, flt)
        sil = A5.A3.latest(f"h0_sil_w3_{a.ref}_seed{s}_*")
        if sil:
            rs = AH0.analyze(sil)
            r["sil_same_seed_info_only"] = {"run": sil.name, **{k: rs.get(k) for k in
                                                                ("rmse_3d_m", "cross_rms_m", "max_error_m", "rmse_t5_m")}}
        res["runs"].append({"seed": s, **r})
        print(f"seed {s}: {run.name} done ({time.time() - t0:.0f} s)", flush=True)
    res["wall_s"] = time.time() - t0
    Path(a.out).write_text(json.dumps(res, indent=1, default=float))
    print(json.dumps(res, indent=1, default=float)[:6000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
