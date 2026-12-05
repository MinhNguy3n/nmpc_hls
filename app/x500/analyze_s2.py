"""Offline analysis of S2 arena runs (run AFTER Gazebo has stopped; never alongside a run).
Label: SITL, mockup sniff-drone constants, mockup PX4 tuning (S1: step rule failed marginally).
Ground truth is used for scoring only; the controller used PX4's fused estimate.

    /usr/bin/python3 app/x500/analyze_s2.py RUN_DIR [RUN_DIR ...] [--delta]

Per mode:
  b0          3-D RMSE, along-track / cross-track RMS, max error (truth vs the analytic reference, over the
              active window), min geofence margin and max tilt (truth), Offboard losses, supervisor failures;
              diagnostics: estimator error (estimate vs truth), PX4 tracking error (estimate vs setpoint)
  axis        bridge state vs truth per segment (position, attitude, yaw), and the direction of motion for
              each step (+x, +y, +z, +yaw must move the truth that way)
  stale       cut time, supervisor detection, PX4's reaction, landing, no re-arm
  nmpc_hover  clock check: sim vs wall time, PX4 time vs /clock, stream intervals (bursts, gaps), stale odometry
              (> 2 odometry periods), Offboard losses, repeated setpoints, the charge in sim time, solves ready
              by t_apply, the state extrapolation error at t_apply, rotor feasibility, predicted tilt
  stall       the same, plus: the stream during the stall, the missed deadline and the hold
--delta: delta per reference from the b0 runs given (seeds 1-5): max(1 cm, max - min of the per-run 3-D RMSE).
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
sys.path.insert(0, str(HERE / "sitl"))
import references as REF  # noqa: E402
import state_bridge as B  # noqa: E402
import supervisor as SV  # noqa: E402

ODOM_PERIOD = 0.01
STREAM_PERIOD = 0.02


def load(run: Path) -> dict:
    d = {"info": json.loads((run / "arena.json").read_text())}
    for k in ("odom", "gt", "stream", "ticks", "status", "fs"):
        f = run / f"{k}.npz"
        d[k] = np.load(f)["a"] if f.exists() else np.zeros((0, 1))
    ms = run / "mocap_stats.json"
    d["mocap"] = json.loads(ms.read_text()) if ms.exists() else None
    return d


def gt_states(gt: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Truth times and (n, 12) solver-convention states (ENU/FLU; velocities and Euler rates by differences)."""
    t = gt[:, 0]
    keep = np.r_[True, np.diff(t) > 1e-9]
    gt, t = gt[keep], t[keep]
    eul = np.array([B.euler_zyx(B.quat_to_rot(q)) for q in gt[:, 4:8]])
    eul[:, 2] = np.unwrap(eul[:, 2])
    pos = gt[:, 1:4]
    return t, np.hstack([pos, eul, np.gradient(pos, t, axis=0), np.gradient(eul, t, axis=0)])


def interp_states(t_src, X, t):
    return np.stack([np.interp(t, t_src, X[:, j]) for j in range(X.shape[1])], axis=1)


def active_window(info) -> tuple[float, float]:
    """[active start, active end or the first land/supervisor event, whichever is earlier]: Offboard is expected to
    end once Land is commanded, so losses after that are not counted."""
    t0 = info["active_t0"]
    stops = [e["t_sim"] for e in info["events"] if e["event"] in ("phase land",) or e["event"].startswith("supervisor")]
    return t0, min([t0 + info["active_s"], *stops])


def offboard_losses(fs: np.ndarray, t0, t1) -> int:
    if fs.size < 2:
        return 0
    w = (fs[:, 0] >= t0) & (fs[:, 0] <= t1) & (fs[:, 1] > 0.5)
    return int(w.sum())


# ---------------------------------------------------------------- b0

def analyze_b0(d) -> dict:
    info = d["info"]
    t0, t1 = active_window(info)
    tg, Xg = gt_states(d["gt"])
    w = (tg >= t0) & (tg <= t1)
    errs = [REF.path_errors(info["ref"], t - t0, Xg[i, 0:3], info["yaw_mode"]) for i, t in zip(np.where(w)[0], tg[w])]
    e3 = np.array([e["e3d"] for e in errs])
    al = np.array([e["along"] for e in errs])
    cr = np.array([e["cross"] for e in errs])
    fence = min(REF.fence_margin(p) for p in Xg[w, 0:3])
    tilt = max(SV.tilt_deg(x[3], x[4]) for x in Xg[w])
    od = d["odom"]
    wo = (od[:, 0] >= t0) & (od[:, 0] <= t1)
    est = od[wo, 5:8] - interp_states(tg, Xg, od[wo, 3])[:, 0:3]          # estimate vs truth at the sample time
    st = d["stream"]
    ws = (st[:, 0] >= t0) & (st[:, 0] <= t1)
    trk = interp_states(od[:, 0], od[:, 5:8], st[ws, 0]) - st[ws, 4:7]   # estimate vs setpoint
    res = {"rmse_3d_m": float(np.sqrt(np.mean(e3 ** 2))), "along_rms_m": float(np.sqrt(np.mean(al ** 2))),
           "along_mean_m": float(np.mean(al)), "cross_rms_m": float(np.sqrt(np.mean(cr ** 2))),
           "max_error_m": float(e3.max()), "min_fence_margin_m": float(fence), "max_tilt_deg": float(tilt),
           "offboard_losses": offboard_losses(d["fs"], t0, t1), "supervisor": info["supervisor"],
           "outcome": (info["result"] or {}).get("outcome"),
           "diag_estimator_rms_m": float(np.sqrt(np.mean(np.sum(est ** 2, axis=1)))),
           "diag_px4_tracking_rms_m": float(np.sqrt(np.mean(np.sum(trk ** 2, axis=1)))),
           "n_truth": int(w.sum())}
    res["valid"] = bool(res["outcome"] == "complete" and not info["supervisor"]["failed"] and res["offboard_losses"] == 0)
    return res


# ---------------------------------------------------------------- axis

def analyze_axis(d) -> dict:
    import arena_node as AN
    info = d["info"]
    t0 = info["active_t0"]
    tg, Xg = gt_states(d["gt"])
    od = d["odom"]
    ok = od[:, 4] > 0.5
    Xt = interp_states(tg, Xg, od[ok, 3])                                  # truth at PX4's sample time
    Xb = od[ok, 5:17]
    dyaw = np.array([B.wrap_pi(a - b) for a, b in zip(Xb[:, 5], Xt[:, 5])])
    segs, acc = [], 0.0
    for nm, dur, p, yw in AN.axis_plan():
        a, b = t0 + acc, t0 + acc + dur
        acc += dur
        w = (od[ok, 0] >= a) & (od[ok, 0] < b)
        g0 = interp_states(tg, Xg, np.array([a]))[0]
        g1 = interp_states(tg, Xg, np.array([b - 0.5]))[0]
        segs.append({"segment": nm, "n": int(w.sum()),
                     "pos_err_rms_m": float(np.sqrt(np.mean(np.sum((Xb[w, 0:3] - Xt[w, 0:3]) ** 2, axis=1)))) if w.any() else None,
                     "pos_err_max_m": float(np.max(np.linalg.norm(Xb[w, 0:3] - Xt[w, 0:3], axis=1))) if w.any() else None,
                     "rollpitch_err_max_deg": float(np.degrees(np.abs(Xb[w, 3:5] - Xt[w, 3:5]).max())) if w.any() else None,
                     "yaw_err_max_deg": float(np.degrees(np.abs(dyaw[w]).max())) if w.any() else None,
                     "vel_err_rms_m_s": float(np.sqrt(np.mean(np.sum((Xb[w, 6:9] - Xt[w, 6:9]) ** 2, axis=1)))) if w.any() else None,
                     "truth_move": (g1[0:3] - g0[0:3]).tolist(), "truth_yaw_move_deg": float(np.degrees(g1[5] - g0[5])),
                     "target": p, "target_yaw_deg": math.degrees(yw)})
    expect = {"x+": (0, 1), "x-": (0, -1), "y+": (1, 1), "y-": (1, -1), "z+": (2, 1), "z-": (2, -1)}
    dirs = {}
    for s in segs:
        if s["segment"] in expect:
            i, sg = expect[s["segment"]]
            dirs[s["segment"]] = bool(np.sign(s["truth_move"][i]) == sg and abs(s["truth_move"][i]) > 0.7)
        if s["segment"] in ("yaw+90", "yaw-90"):
            dirs[s["segment"]] = bool(np.sign(s["truth_yaw_move_deg"]) == (1 if "+" in s["segment"] else -1)
                                      and abs(abs(s["truth_yaw_move_deg"]) - 90) < 10)
    lat = od[:, 0] - od[:, 3]                                              # receipt (sim) - PX4 sample time
    return {"segments": segs, "direction_checks": dirs, "all_directions_ok": all(dirs.values()),
            "overall": {"pos_err_rms_m": float(np.sqrt(np.mean(np.sum((Xb[:, 0:3] - Xt[:, 0:3]) ** 2, axis=1)))),
                        "pos_err_max_m": float(np.max(np.linalg.norm(Xb[:, 0:3] - Xt[:, 0:3], axis=1))),
                        "rollpitch_err_max_deg": float(np.degrees(np.abs(Xb[:, 3:5] - Xt[:, 3:5]).max())),
                        "yaw_err_max_deg": float(np.degrees(np.abs(dyaw).max()))},
            "px4_time_vs_sim": {"recv_minus_sample_median_ms": float(np.median(lat) * 1e3),
                                "p99_ms": float(np.percentile(lat, 99) * 1e3), "min_ms": float(lat.min() * 1e3)},
            "outcome": (info["result"] or {}).get("outcome"), "supervisor": info["supervisor"]}


# ---------------------------------------------------------------- stale

def analyze_stale(d) -> dict:
    info = d["info"]
    ev = info["events"]
    cut = next((e for e in ev if e["event"].startswith("mocap cut")), None)
    det = next((e for e in ev if e["event"].startswith("supervisor")), None)
    st = d["status"]
    arms = st[:, 2] if st.size > 1 else np.zeros(0)
    rearm = int(np.sum((arms[1:] == 2) & (arms[:-1] != 2))) if arms.size > 1 else 0
    return {"cut_t": cut["t_sim"] if cut else None, "detected_t": det["t_sim"] if det else None,
            "detection_delay_s": (det["t_sim"] - cut["t_sim"]) if cut and det else None,
            "reason": det["event"] if det else None, "outcome": (info["result"] or {}).get("outcome"),
            "status_transitions": st.tolist() if st.size > 1 else [], "arming_transitions_to_armed": rearm,
            "no_rearm": rearm <= 1, "fs": d["fs"].tolist() if d["fs"].size > 1 else [],
            "mocap": d["mocap"]["stats"] if d["mocap"] else None}


# ---------------------------------------------------------------- clock check / stall

def analyze_nmpc(d) -> dict:
    info = d["info"]
    t0, t1 = active_window(info)
    st, od, tk = d["stream"], d["odom"], d["ticks"]
    ws = (st[:, 0] >= t0) & (st[:, 0] <= t1)
    ts_sim, ts_wall = st[ws, 0], st[ws, 1]
    dsim = np.diff(ts_sim)
    rtf = (ts_sim[-1] - ts_sim[0]) / (ts_wall[-1] - ts_wall[0]) if ws.sum() > 2 else float("nan")
    wo = (od[:, 0] >= t0) & (od[:, 0] <= t1)
    dpx4 = np.diff(od[wo, 2])
    lat = od[wo, 0] - od[wo, 3]
    vals = st[ws][:, 4:10]
    same = np.all(np.isclose(vals[1:], vals[:-1], atol=0, rtol=0), axis=1) & (st[ws][1:, 3] == 1)
    res = {"rtf_measured": float(rtf),
           "stream": {"n": int(ws.sum()), "interval_sim_ms": {"median": float(np.median(dsim) * 1e3),
                                                               "min": float(dsim.min() * 1e3), "max": float(dsim.max() * 1e3)},
                      "bursts_lt_10ms": int(np.sum(dsim < 0.010)), "gaps_gt_30ms": int(np.sum(dsim > 0.030)),
                      "clock_jumps_backwards": int(np.sum(dsim < 0)), "sources": {int(k): int(np.sum(st[ws, 3] == k))
                                                                                    for k in (0, 1, 2)},
                      "repeated_plan_setpoints": int(same.sum())},
           "odometry": {"n": int(wo.sum()), "px4_interval_ms_max": float(dpx4.max() * 1e3),
                        "stale_gt_2_periods": int(np.sum(dpx4 > 2 * ODOM_PERIOD + 1e-6)),
                        "px4_time_jumps_backwards": int(np.sum(dpx4 < 0)),
                        "recv_sim_minus_px4_sample_ms": {"median": float(np.median(lat) * 1e3),
                                                         "min": float(lat.min() * 1e3), "max": float(lat.max() * 1e3)}},
           "offboard_losses": offboard_losses(d["fs"], t0, t1), "supervisor": info["supervisor"], "nmpc": info["nmpc"],
           "outcome": (info["result"] or {}).get("outcome")}
    if tk.size > 1:
        k, t_tick, t_meas, ch_s, ch, t_apply, w0, w1, s0, s1, ready = (tk[:, i] for i in range(11))
        Xp = tk[:, 29:41]                                                   # x_pred (cols 29-40)
        Xa = interp_states(od[:, 3], od[:, 5:17], t_apply)                    # estimate at t_apply (sample time)
        dp = np.linalg.norm(Xp[:, 0:3] - Xa[:, 0:3], axis=1)
        da = np.degrees(np.abs(Xp[:, 3:5] - Xa[:, 3:5]).max(axis=1))
        res["ticks"] = {"n": int(len(k)), "ready_by_t_apply": int(ready.sum()),
                        "charge_ms": {"median": float(np.median(ch) * 1e3), "max": float(ch.max() * 1e3)},
                        "t_apply_minus_t_tick_ms_median": float(np.median(t_apply - t_tick) * 1e3),
                        "solve_wall_ms": {"median": float(np.median(w1 - w0) * 1e3), "max": float(np.max(w1 - w0) * 1e3)},
                        "solve_sim_ms": {"median": float(np.median(s1 - s0) * 1e3), "max": float(np.max(s1 - s0) * 1e3)},
                        "extrapolation_dt_ms": {"median": float(np.median(t_apply - t_meas) * 1e3),
                                                "max": float(np.max(t_apply - t_meas) * 1e3)},
                        "prediction_error_at_t_apply": {"pos_mm_median": float(np.median(dp) * 1e3),
                                                        "pos_mm_p95": float(np.percentile(dp, 95) * 1e3),
                                                        "pos_mm_max": float(dp.max() * 1e3),
                                                        "rollpitch_deg_max": float(da.max())},
                        "infeasible_stage_frac_mean": float(np.mean(tk[:, 12])),
                        "solves_with_infeasible_stage": int(np.sum(tk[:, 12] > 0)),
                        "w_min": float(tk[:, 13].min()), "w_max": float(tk[:, 14].max()),
                        "pred_states_over_10deg": int(tk[:, 15].sum()), "pred_max_tilt_deg": float(tk[:, 16].max())}
    if info["stall"][0]:
        ev = [e for e in info["events"] if e["event"].startswith("supervisor")]
        res["stall"] = {"tick": info["stall"][0], "stall_s_wall": info["stall"][1],
                        "supervisor_event": ev[0] if ev else None,
                        "stream_gap_max_ms_whole_run": float(np.diff(st[:, 0]).max() * 1e3)}
    return res


def delta(b0_results: list[dict]) -> dict:
    out = {}
    for ref in REF.NAMES:
        r = [x for x in b0_results if x["ref"] == ref]
        if r:
            rm = [x["rmse_3d_m"] for x in r]
            out[ref] = {"n": len(r), "seeds": [x["seed"] for x in r], "rmse_3d_m": rm,
                        "range_m": float(max(rm) - min(rm)), "delta_m": float(max(0.01, max(rm) - min(rm))),
                        "all_valid": all(x["valid"] for x in r)}
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--delta", action="store_true")
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    results = []
    for r in a.runs:
        d = load(Path(r))
        mode = d["info"]["mode"]
        f = {"b0": analyze_b0, "axis": analyze_axis, "stale": analyze_stale, "nmpc_hover": analyze_nmpc,
             "stall": analyze_nmpc}[mode]
        res = {"run": str(r), "mode": mode, "ref": d["info"]["ref"], "seed": d["info"]["seed"], **f(d)}
        (Path(r) / "analysis_s2.json").write_text(json.dumps(res, indent=1, default=float))
        results.append(res)
    summary = {"label": "SITL, mockup sniff-drone constants, mockup PX4 tuning (S1: step rule failed marginally)",
               "runs": results}
    if a.delta:
        summary["delta"] = delta([r for r in results if r["mode"] == "b0"])
    if a.out:
        Path(a.out).write_text(json.dumps(summary, indent=1, default=float))
    print(json.dumps(summary if len(results) > 1 or a.delta else results[0], indent=1, default=float)[:20000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
