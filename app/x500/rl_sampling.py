"""Real-link plan, section 3.3 (.copilot/chats/2026-12-06-claude-to-claude-x500-go-rule-v2-real-link.md): N2b under the
real link's sampling, OFFLINE on existing SITL logs. Label: SIL analysis (diagnostic). Question: does the real
sampling erase a meaningful part of N2b's gain?

N2b as fixed for N1 (state_est.py; L_PX4 = 10 ms): p, v from the odometry at t_e = t_meas - L_PX4, a_xy = PX4's
vehicle_local_position ax/ay at t_meas, the setpoint in force at t_e, then the solver form to t_apply with the setpoints
actually sent. D1 as in N2: the 0.5 s (stage 10) prediction error with the sent setpoints, steady ticks (t >= 5 s).
Sampling variants of the buffers N2b reads:
  N2_offline   as N2 (np.interp over the whole logged stream; slightly non-causal; reproduces N2's 20.5 mm on T1)
  sitl_causal  only samples stamped <= t_meas (a: the last available sample, held; p, v: interpolated at t_e, or the
               last sample if t_e is past it): what the live node had in SITL
  link_50hz    PX4's ax/ay thinned to the measured real-link pattern (50 Hz with alternating 10/30 ms gaps, 2026-11-26
               link test), odometry thinned to 99.6 Hz (0.4 % of samples dropped at random); causal as above
  link_drop1   link_50hz plus 1 % of the remaining ax/ay samples dropped at random
  link_drop5   link_50hz plus 5 % dropped
RNG seed 2026 for every drop pattern (per run: seed 2026 + run index). Sets:
  T1    N2's ticks: o2_eval_T1_{R1,R2}_seed1-5 (N2's 20.5 mm)
  C3N   N1's SIL C3N runs (n1_c3n_*, seeds 6-15) and this block's HIL C3N runs (hilw8_c3n_*), reported apart
Also: the starting-a RMS (against the truth-based a at t_apply) per variant.

    nice -n 19 /usr/bin/python3 -s app/x500/rl_sampling.py      -> ~/nmpc_sim/logs/x500_sitl/rl_sampling.json
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_s5b as A5  # noqa: E402
import d_model_error as D  # noqa: E402
import n2_latency as N2  # noqa: E402
import planner_cl as PC  # noqa: E402
import references as REF  # noqa: E402
import s_start_state as SS  # noqa: E402
import state_est as SE  # noqa: E402

LOGS = A5.LOGS
NH, TS = 25, 0.05
VARIANTS = ("N2_offline", "sitl_causal", "link_50hz", "link_drop1", "link_drop5")


def thin_pattern(t: np.ndarray) -> np.ndarray:
    """indices of samples nearest to a 10/30 ms alternating grid (50 Hz mean), each source sample used once."""
    keep, nxt, gap = [], t[0], (0.010, 0.030)
    g = 0
    for i, ti in enumerate(t):
        if ti >= nxt - 1e-4:
            keep.append(i)
            nxt = ti + gap[g % 2]
            g += 1
    return np.array(keep, int)


def buffers(c, variant: str, rng):
    to, po, vo = c["odom"]
    ta, aa = c["pa"][0], c["pa"][1]
    if variant in ("N2_offline", "sitl_causal"):
        return (to, po, vo), (ta, aa)
    ko = np.sort(rng.choice(len(to), size=int(round(len(to) * 0.996)), replace=False))
    ka = thin_pattern(ta)
    if variant != "link_50hz":
        p = 0.01 if variant == "link_drop1" else 0.05
        ka = ka[rng.random(len(ka)) >= p]
    return (to[ko], po[ko], vo[ko]), (ta[ka], aa[ka])


def causal_at(t, ts, vals):
    """interpolate at t using samples stamped <= t_avail only (the caller cuts the buffer); hold the last one."""
    if len(ts) == 0:
        return None
    if t >= ts[-1]:
        return np.asarray(vals[-1], float)
    return N2.at(t, ts, vals)


def n2b_start(c, variant: str, bufs) -> np.ndarray:
    d, t_a, t_m = c["d"], c["t_a"], c["t_m"]
    (to, po, vo), (ta, aa) = bufs
    tsp, psp, vsp = D.setpoints(d, t_a, back=0.4)
    sp_at = SE.sp_from_log(tsp, psp, vsp)
    te = t_m - SE.L_PX4
    if variant == "N2_offline":
        p, v, a = N2.at(te, to, po), N2.at(te, to, vo), N2.at(t_m, ta, aa)
    else:
        mo, ma = to <= t_m + 1e-9, ta <= t_m + 1e-9          # what had been stamped by t_meas
        p, v = causal_at(te, to[mo], po[mo]), causal_at(te, to[mo], vo[mo])
        a = causal_at(t_m, ta[ma], aa[ma])
    x0 = np.r_[p, v, a[0], a[1], 0.0, sp_at(te)[0]]
    x = SE.propagate(x0, te, t_a, sp_at)
    x[8] = 0.0
    return x


def evaluate(cases: list[dict], run_index: dict) -> dict:
    rows = {v: [] for v in VARIANTS}
    a_err = {v: [] for v in VARIANTS}
    bufcache = {}
    for c in cases:
        d = c["d"]
        tsp, psp, vsp = D.setpoints(d, c["t_a"])
        for v in VARIANTS:
            key = (id(d), v)
            if key not in bufcache:
                bufcache[key] = buffers(c, v, np.random.default_rng(2026 + run_index[id(d)]))
            x0 = n2b_start(c, v, bufcache[key])
            xs = D.sim(x0, c["t_a"], tsp, psp, vsp, int(round(NH * TS / D.H)))
            t = c["t_a"] + 10 * TS
            tt = D.truth_at(d, t)
            rr, tg_, nm_ = D.frame(d["ref"], t - d["t0"], d["yaw"])
            rows[v].append({"t_rel": c["t_a"] - d["t0"],
                            "p10": D.project(xs[int(round(10 * TS / D.H)), 0:3] - tt[0:3], tg_, nm_).tolist()})
            if c["t_a"] - d["t0"] >= D.T_TRANSIENT:
                a_tr = N2.at(c["t_a"], d["tg"], c["at_truth"])[0:2]
                a_err[v].append(x0[6:8] - a_tr)
    steady = lambda r: r["t_rel"] >= D.T_TRANSIENT  # noqa: E731
    out = {"n_ticks_steady": sum(1 for r in rows[VARIANTS[0]] if steady(r)), "variants": {}}
    for v in VARIANTS:
        rm = SS.rms3(rows[v], "p10", steady)
        ae = np.array(a_err[v])
        out["variants"][v] = {"rms3d_0p5s_m": rm["rms3d_m"], "start_a_rms_mps2": float(np.sqrt(np.mean(ae ** 2)))}
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=str(LOGS / "rl_sampling.json"))
    a = ap.parse_args(argv)
    PC.use_point("x500_est_h0")
    sets = {"T1": [f"o2_eval_T1_{r}_seed{s}_*" for r in REF.NAMES for s in range(1, 6)],
            "C3N_SIL_N1": [f"n1_c3n_{r}_seed{s}_*" for r in REF.NAMES for s in range(6, 16)],
            "C3N_HIL": [f"hilw8_c3n_{r}_seed{s}_*" for r in REF.NAMES for s in range(6, 16)]}
    res = {"label": "SIL analysis (diagnostic): N2b under the real link's sampling, existing SITL logs",
           "L_px4_s": SE.L_PX4, "pattern": "ax/ay 50 Hz (10/30 ms gaps), odometry 99.6 Hz; drops 1 % / 5 %; seed 2026",
           "n2_reference_T1_mm": 20.5, "sets": {}}
    for name, pats in sets.items():
        data = [(D.load(rd), rd) for rd in (A5.A3.latest(p) for p in pats) if rd]
        idx = {id(d): i for i, (d, _) in enumerate(data)}
        cases = N2.collect(data)
        o = evaluate(cases, idx)
        o["runs"] = len(data)
        base = o["variants"]["sitl_causal"]["rms3d_0p5s_m"]
        for v in VARIANTS:
            o["variants"][v]["vs_sitl_causal"] = o["variants"][v]["rms3d_0p5s_m"] / base - 1
        res["sets"][name] = o
        print(name, len(data), {v: (round(1e3 * x["rms3d_0p5s_m"], 1), round(1e3 * x["start_a_rms_mps2"], 1))
                                for v, x in o["variants"].items()}, flush=True)
    Path(a.out).write_text(json.dumps(res, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
