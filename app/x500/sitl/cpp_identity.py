#!/usr/bin/env python3
"""The C++ node against the Python node, bit for bit (go-cpp-node 2.2; docs/x500/cpp_node_plan.md section 2.7).

    python3 cpp_identity.py OUT [--ref IDENTITY_REF.npz]

OUT holds py/ (cpp_tape.py: the Python node in lockstep) and cpp/ (x500_replay on OUT/tape.bin). Compared:
  requests      the request text per k (hence the Q17.15 bytes the server makes of it)
  x             the start state sent per k (float64 bytes)
  messages      every published TrajectorySetpoint, OffboardControlMode and VehicleCommand, in order, field by field
                (float32 bytes; NaN = NaN)
  logs          stream (applied setpoints), ticks (x_meas, x_pred, u0, J, diagnostics, sim times), solves (x_pred,
                u_curr, warm, useq, xref, plan positions, J), tickx, hil, lpos, mocap, status, fs, odom (the C++ raw
                fields converted by cpp_arena.odom_rows, as the Python lean node converts its own) -- every column but
                the wall-clock ones
  summary       events (text, t_sim, phase), the supervisor (decisions, reasons, margins, tilt), the result, the tick,
                N2b, staleness and HIL counters
--ref: the C++ outputs also against a stored node_replay identity reference (the slice): node_replay.compare_identity,
plus x bit for bit. Prints one line per item and IDENTITY PASS / IDENTITY FAIL; writes OUT/identity.json.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))

WALL_COLS = {"stream": [1], "ticks": [6, 7], "tickx": [7, 8, 13], "hil": [2, 3, 5], "mocap": [1], "odom": [1],
             "stages": "k_only", "solves": [], "lpos": [], "status": [], "fs": []}


def canon(a: np.ndarray) -> np.ndarray:
    a = np.array(a, np.float64, copy=True)
    a[np.isnan(a)] = np.nan
    return a


def same_bits(a, b) -> bool:
    a, b = canon(a), canon(b)
    return a.shape == b.shape and a.tobytes() == b.tobytes()


def first_diff(a, b) -> str:
    a, b = canon(a), canon(b)
    if a.shape != b.shape:
        return f"shape {a.shape} vs {b.shape}"
    bad = np.argwhere(a.view(np.uint64) != b.view(np.uint64))
    i = tuple(bad[0])
    return f"{len(bad)} values differ; first at {i}: {a[i]!r} vs {b[i]!r}"


def keep_cols(a: np.ndarray, name: str) -> np.ndarray:
    a = np.asarray(a, float)
    if a.ndim != 2 or not len(a):
        return a
    w = WALL_COLS.get(name, [])
    if w == "k_only":
        return a[:, [0, 12, 13]]
    return a[:, [i for i in range(a.shape[1]) if i not in w]]


def py_log(d: Path, name: str) -> np.ndarray:
    return np.load(d / f"{name}.npz")["a"]


def cpp_log(d: Path, name: str) -> np.ndarray:
    if name == "odom":
        import cpp_arena
        return cpp_arena.odom_rows(np.load(d / "raw" / "odom_raw.npy"))
    return np.load(d / "raw" / f"{name}.npy")


def read_requests(p: Path) -> dict:
    out = {}
    for ln in p.read_text().splitlines():
        k, txt = ln.split(" ", 1)
        out[int(k)] = txt
    return out


def compare(out: Path, ref: Path | None = None) -> dict:
    py, cp = out / "py", out / "cpp"
    res = {}
    rq_p, rq_c = read_requests(py / "requests.txt"), read_requests(cp / "requests.txt")
    diff = [k for k in rq_p if rq_c.get(k) != rq_p[k]]
    res["requests"] = {"n": len(rq_p), "same_ticks": sorted(rq_p) == sorted(rq_c), "differ": len(diff),
                       "first": diff[0] if diff else None}
    res["requests"]["pass"] = res["requests"]["same_ticks"] and not diff
    xp, xc = np.load(py / "x.npy"), np.load(cp / "x.npy")
    res["x"] = {"n": int(len(xp)), "pass": same_bits(xp, xc)}
    if not res["x"]["pass"]:
        res["x"]["diff"] = first_diff(xp, xc)
    mp, mc = np.load(py / "pubs.npy"), np.load(cp / "pubs.npy")
    # float32 fields: compare as float32 (the C++ rows hold float -> double, the Python ones float32 -> float)
    res["messages"] = {"n": int(len(mp)), "kinds": {str(int(k)): int(np.sum(mp[:, 0] == k)) for k in np.unique(mp[:, 0])}
                       if len(mp) else {}, "pass": same_bits(mp, mc)}
    if not res["messages"]["pass"]:
        res["messages"]["diff"] = first_diff(mp, mc)
    for name in ("stream", "ticks", "solves", "tickx", "hil", "stages", "lpos", "mocap", "status", "fs", "odom"):
        a, b = keep_cols(py_log(py, name), name), keep_cols(cpp_log(cp, name), name)
        r = {"rows": int(len(a)), "pass": same_bits(a, b)}
        if not r["pass"]:
            r["diff"] = first_diff(a, b)
        res[f"log_{name}"] = r
    ap = json.loads((py / "arena.json").read_text())
    sc = json.loads((cp / "node_summary.json").read_text())
    ev_p = [(e["event"], e["t_sim"], e["phase"]) for e in ap["events"]]
    ev_c = [(e["event"], e["t_sim"], e["phase"]) for e in sc["events"]]
    res["events"] = {"n": len(ev_p), "pass": ev_p == ev_c}
    if ev_p != ev_c:
        i = next((j for j, (x, y) in enumerate(zip(ev_p, ev_c)) if x != y), min(len(ev_p), len(ev_c)))
        res["events"]["first"] = [ev_p[i] if i < len(ev_p) else None, ev_c[i] if i < len(ev_c) else None]
    sup_keys = ("failed", "reasons", "counts", "min_fence_margin", "min_safety_margin", "max_tilt_deg")
    sp, scs = {k: ap["supervisor"][k] for k in sup_keys}, {k: sc["supervisor"][k] for k in sup_keys}
    res["supervisor"] = {"pass": sp == scs}
    if sp != scs:
        res["supervisor"]["py"], res["supervisor"]["cpp"] = sp, scs
    hil = ap.get("hil") or {}
    cnt_p = {"result": ap["result"], "nmpc": ap["nmpc"], "state_est_ticks": ap["state_est_ticks"],
             "staleness": {k: ap["staleness"][k] for k in ("odom", "acc", "consecutive_max")},
             "hil": {k: hil.get(k) for k in ("missed_ticks", "timeouts", "late_after_t_apply", "max_consecutive_missed")}}
    # nmpc: the Python node's keys; the C++ node's own accounting of ignored tick firings (ticks_outside_phase, go
    # session0-tickcount 3) has no Python counterpart and is reported beside the verdict, not compared.
    cnt_c = {"result": sc["result"], "nmpc": {k: sc["nmpc"].get(k) for k in ap["nmpc"]},
             "state_est_ticks": sc["state_est_ticks"],
             "staleness": sc["staleness_counts"],
             "hil": {k: sc["hil_counts"][k] for k in ("missed_ticks", "timeouts", "late_after_t_apply",
                                                      "max_consecutive_missed")}}
    res["counters"] = {"pass": cnt_p == cnt_c, "ticks_outside_phase": sc["nmpc"].get("ticks_outside_phase")}
    if cnt_p != cnt_c:
        res["counters"]["py"], res["counters"]["cpp"] = cnt_p, cnt_c
    if ref is not None:
        import node_replay as NR
        st = np.load(cp / "raw" / "stream.npy")
        n0 = len(st) - len(np.load(ref)["stream"])
        rows = mc[np.isin(mc[:, 0], (1, 2))]
        pub = np.full((len(rows), 17), np.nan)
        for j, r in enumerate(rows):                     # fake_ros.PubLog's layout (kinds 1, 2; 17 columns)
            pub[j, :] = r[:17] if r[0] == 1 else np.r_[r[:10], [np.nan] * 7]
        ks = sorted(rq_c)
        mine = out / "cpp" / "identity.npz"
        np.savez(mine, k=np.array(ks), req=np.array([rq_c[k] + "\n" for k in ks]), x=xc[:, 1:],
                 stream=st[n0:][:, [0, *range(2, st.shape[1])]], pub=pub)
        r = NR.compare_identity(ref, mine)
        r["x_bits"] = same_bits(np.load(ref)["x"], xc[:, 1:])
        r["pass"] = bool(r["pass"] and r["x_bits"])
        res["vs_reference"] = r
    res["pass"] = all(v.get("pass") for v in res.values() if isinstance(v, dict) and "pass" in v)
    (out / "identity.json").write_text(json.dumps(res, indent=1, default=str))
    return res


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("--ref", default=None)
    a = ap.parse_args(argv)
    res = compare(Path(a.out), Path(a.ref) if a.ref else None)
    for k, v in res.items():
        if isinstance(v, dict):
            extra = {kk: vv for kk, vv in v.items() if kk not in ("pass",)}
            print(f"{'ok  ' if v.get('pass') else 'FAIL'} {k}: {json.dumps(extra, default=str)[:300]}")
    print("IDENTITY PASS" if res["pass"] else "IDENTITY FAIL")
    return 0 if res["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
