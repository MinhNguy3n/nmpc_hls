#!/usr/bin/env python3
"""NMPC 2027, exploratory step after the H1 verdict (deviations log 2026-12-27): the R3 requests of the HIL block,
replayed with the BALANCE and the SPEED build of SQP-B. numpy and the standard library only (it also runs on the
board).

  make-cases LOGS OUT     rebuild each HIL block R3 run's request sequence from solves.npz (k, x_pred, u_curr, warm,
                          xref; "%.9g" as plan.cpp request_text; the leading seed field, which the backend ignores, is
                          0) -> OUT/seedN/requests.txt, plus OUT/seedN/hil_ref.txt (the run's own log per request: k,
                          u0 x U_SCALE (3, %.17g), sqp_iter, qp_iter, nlp_status, qp_status, t_prep_us, t_fb_us,
                          t_total_us, t_diag_us) and OUT/cases.json
  check CASES REPLAY      does a BALANCE replay reproduce the HIL logs? (per request: u0 bit-identical, the same
                          sqp_iter, qp_iter, nlp_status, qp_status) -> JSON on stdout; exit 1 if not
  compare CASES BAL SPEED the replay timing per build, the counts over 42 ms and over the go/no-go threshold, the
                          iterations, SPEED - BALANCE u0 and status agreement, the go/no-go -> JSON on stdout
  summary COMPARE_JSON    a few lines for the terminal

Replay output columns (x500_sqp_replay): k accepted nlp_status u0x u0y u0z t_prep_us t_fb_us t_total_us sqp_iter
qp_status res_stat a_ratio0 t_diag_us cost qp_iter.
"""

from __future__ import annotations

import json
import re
import sys
from pathlib import Path

import numpy as np

STAGE = "nmpc27hilB"
SEEDS = range(1, 11)
NH, NU, NX = 25, 3, 12
LATE_MS = 42.0
GO_MS = 40.48          # 42 ms - 1.51 ms (the block's per-tick p99 of wait + other); fixed 2026-12-27 before SPEED data
# solves.npz columns (node_core.cpp: k t_apply x_pred(12) u_curr(3) warm(25x3) useq(25x3) xref(25x12) plan(26x3) J)
C_K, C_X = 0, 2
C_U = C_X + NX
C_W = C_U + NU
C_USEQ = C_W + NH * NU
C_XREF = C_USEQ + NH * NU
# sqp.npz columns (sqp_link.hpp)
SQ = dict(k=0, nlp_status=3, sqp_iter=4, qp_status=5, qp_iter=6, t_prep_us=7, t_fb_us=8, t_total_us=9, t_diag_us=18)
R = dict(k=0, acc=1, nlp=2, u0=slice(3, 6), prep=6, fb=7, total=8, sqp_iter=9, qp_status=10, diag=13, qp_iter=15)


def u_scale(gen_hpp: Path) -> np.ndarray:
    m = re.search(r"U_SCALE\[3\]\s*=\s*\{([^}]*)\}", gen_hpp.read_text())
    return np.array([float(v) for v in m.group(1).split(",")])


def g9(v: float) -> str:
    return "%.9g" % v


def make_cases(logs: Path, out: Path, gen_hpp: Path) -> dict:
    us = u_scale(gen_hpp)
    out.mkdir(parents=True, exist_ok=True)
    man = {"stage": STAGE, "u_scale": us.tolist(), "cases": {}}
    for s in SEEDS:
        runs = sorted(p for p in logs.glob(f"{STAGE}_sqpB_R3_seed{s}_2*") if (p / "arena.json").exists())
        run = runs[-1]
        sv = np.load(run / "solves.npz")["a"]
        sq = np.load(run / "sqp.npz")["a"]
        sv = sv[np.argsort(sv[:, C_K])]
        sq = sq[np.argsort(sq[:, SQ["k"]])]
        ks, kq = sv[:, C_K].astype(int), sq[:, SQ["k"]].astype(int)
        if not np.array_equal(ks, kq) or not np.all(np.diff(ks) == 1):
            raise SystemExit(f"{run.name}: solves and sqp logs do not cover the same contiguous requests")
        d = out / f"seed{s}"
        d.mkdir(exist_ok=True)
        with open(d / "requests.txt", "w") as f:
            for r in sv:
                vals = [0.0, *r[C_X:C_X + NX], *r[C_XREF:C_XREF + NH * NX], *r[C_U:C_U + NU], *r[C_W:C_W + NH * NU]]
                f.write(f"{int(r[C_K])} " + " ".join(g9(v) for v in vals) + "\n")
        with open(d / "hil_ref.txt", "w") as f:
            for r, q in zip(sv, sq):
                u0 = r[C_USEQ:C_USEQ + NU] * us
                f.write(" ".join([str(int(r[C_K])), *("%.17g" % v for v in u0),
                                  *(str(int(q[SQ[c]])) for c in ("sqp_iter", "qp_iter", "nlp_status", "qp_status")),
                                  *("%.3f" % q[SQ[c]] for c in ("t_prep_us", "t_fb_us", "t_total_us", "t_diag_us"))])
                        + "\n")
        man["cases"][f"seed{s}"] = {"run": run.name, "requests": int(len(sv)), "k_first": int(ks[0]),
                                    "cold_first": bool(sq[0, 2] == 1), "cold_total": int(sq[:, 2].sum())}
    (out / "cases.json").write_text(json.dumps(man, indent=1) + "\n")
    return man


def load(path: Path) -> np.ndarray:
    return np.loadtxt(path, ndmin=2)


def check(cases: Path, replay: Path) -> dict:
    res, ok_all = {}, True
    for d in sorted(cases.glob("seed*"), key=lambda p: int(p.name[4:])):
        h, b = load(d / "hil_ref.txt"), load(replay / f"{d.name}.txt")
        same_k = h.shape[0] == b.shape[0] and np.array_equal(h[:, 0], b[:, R["k"]])
        if not same_k:
            res[d.name] = {"ok": False, "why": "request keys differ"}
            ok_all = False
            continue
        u_eq = np.all(h[:, 1:4] == b[:, R["u0"]], axis=1)
        it_eq = (h[:, 4] == b[:, R["sqp_iter"]]) & (h[:, 5] == b[:, R["qp_iter"]])
        st_eq = (h[:, 6] == b[:, R["nlp"]]) & (h[:, 7] == b[:, R["qp_status"]])
        ok = bool(u_eq.all() and it_eq.all() and st_eq.all())
        ok_all &= ok
        res[d.name] = {"ok": ok, "requests": int(len(h)), "u0_identical": int(u_eq.sum()),
                       "iterations_identical": int(it_eq.sum()), "statuses_identical": int(st_eq.sum()),
                       "u0_max_abs_diff": float(np.abs(h[:, 1:4] - b[:, R["u0"]]).max()),
                       "first_mismatch_k": None if ok else int(h[~(u_eq & it_eq & st_eq), 0][0])}
    return {"reproduces_hil": ok_all, "cases": res}


def stats(v) -> dict:
    v = np.asarray(v, float)
    return {"n": int(v.size), "median": float(np.median(v)), "p99": float(np.percentile(v, 99)), "max": float(v.max())}


def build_summary(rows: np.ndarray) -> dict:
    td = (rows[:, R["total"]] + rows[:, R["diag"]]) * 1e-3
    return {"t_prep_ms": stats(rows[:, R["prep"]] * 1e-3), "t_fb_ms": stats(rows[:, R["fb"]] * 1e-3),
            "t_total_plus_diag_ms": stats(td), "over_42_ms": int(np.sum(td > LATE_MS)),
            "over_go_ms": int(np.sum(td > GO_MS)), "qp_iter": stats(rows[:, R["qp_iter"]]),
            "rejected": int(np.sum(rows[:, R["acc"]] == 0)), "nlp_status_nonzero": int(np.sum(rows[:, R["nlp"]] != 0)),
            "qp_status_nonzero": int(np.sum(rows[:, R["qp_status"]] != 0))}


def compare(cases: Path, bal: Path, spd: Path) -> dict:
    names = [d.name for d in sorted(cases.glob("seed*"), key=lambda p: int(p.name[4:]))]
    B = {n: load(bal / f"{n}.txt") for n in names}
    S = {n: load(spd / f"{n}.txt") for n in names}
    H = {n: load(cases / n / "hil_ref.txt") for n in names}
    for n in names:
        if not (np.array_equal(B[n][:, 0], S[n][:, 0]) and np.array_equal(B[n][:, 0], H[n][:, 0])):
            raise SystemExit(f"{n}: request keys differ between the replays")
    Ba, Sa, Ha = (np.vstack([X[n] for n in names]) for X in (B, S, H))
    du = np.abs(Sa[:, R["u0"]] - Ba[:, R["u0"]]).max(axis=1)
    hil_td = (Ha[:, 10] + Ha[:, 11]) * 1e-3
    spd_sum = build_summary(Sa)
    out = {"label": "exploratory (after the H1 verdict); open-loop replay of the HIL block's R3 request sequences",
           "go_ms": GO_MS, "late_ms": LATE_MS, "requests": int(len(Ba)),
           "balance": build_summary(Ba), "speed": spd_sum,
           "hil_logged_balance": {"t_fb_ms": stats(Ha[:, 9] * 1e-3), "t_total_plus_diag_ms": stats(hil_td),
                                  "over_42_ms": int(np.sum(hil_td > LATE_MS)), "qp_iter": stats(Ha[:, 5])},
           "speed_minus_balance": {"u0_max_abs_ms": float(du.max()), "u0_median_abs_ms": float(np.median(du)),
                                   "share_within_1e-6": float(np.mean(du <= 1e-6)),
                                   "nlp_status_agree": float(np.mean(Sa[:, R["nlp"]] == Ba[:, R["nlp"]])),
                                   "qp_status_agree": float(np.mean(Sa[:, R["qp_status"]] == Ba[:, R["qp_status"]])),
                                   "qp_iter_diff": stats(Sa[:, R["qp_iter"]] - Ba[:, R["qp_iter"]])},
           "per_case": {n: {"balance_max_ms": float(((B[n][:, R["total"]] + B[n][:, R["diag"]]) * 1e-3).max()),
                            "speed_max_ms": float(((S[n][:, R["total"]] + S[n][:, R["diag"]]) * 1e-3).max())}
                        for n in names}}
    out["go"] = bool(spd_sum["t_total_plus_diag_ms"]["max"] <= GO_MS)
    out["decision"] = ("GO: run the 10-run exploratory HIL block (SQP-B-SPEED, R3)" if out["go"] else
                       "NO GO: stop; H1 refuted with the diagnosis")
    return out


def summary(r: dict) -> str:
    L = [r["label"], f"requests {r['requests']}; go/no-go: SPEED max(t_total + t_diag) <= {r['go_ms']} ms"]
    for name in ("hil_logged_balance", "balance", "speed"):
        b = r[name]
        t, q = b["t_total_plus_diag_ms"], b["qp_iter"]
        L.append(f"  {name:19s} total+diag median {t['median']:6.2f} p99 {t['p99']:6.2f} max {t['max']:6.2f} ms | "
                 f"over 42: {b['over_42_ms']:4d}" + (f" over {r['go_ms']}: {b['over_go_ms']:4d}" if "over_go_ms" in b else "")
                 + f" | qp_iter median {q['median']:.0f} max {q['max']:.0f}")
    d = r["speed_minus_balance"]
    L.append(f"  SPEED - BALANCE u0: max {d['u0_max_abs_ms']:.3g} m/s, median {d['u0_median_abs_ms']:.3g}, within 1e-6 "
             f"{100 * d['share_within_1e-6']:.1f} %; NLP status agree {100 * d['nlp_status_agree']:.1f} %, QP status "
             f"agree {100 * d['qp_status_agree']:.1f} %")
    L.append(r["decision"])
    return "\n".join(L)


def main(argv=None) -> int:
    a = sys.argv[1:] if argv is None else argv
    if a[:1] == ["make-cases"] and len(a) in (3, 4):
        gen = Path(a[3]) if len(a) == 4 else Path(__file__).resolve().parent / "c_generated/nmpc27_gen.hpp"
        print(json.dumps(make_cases(Path(a[1]).expanduser(), Path(a[2]), gen), indent=1))
        return 0
    if a[:1] == ["check"] and len(a) == 3:
        r = check(Path(a[1]), Path(a[2]))
        print(json.dumps(r, indent=1))
        return 0 if r["reproduces_hil"] else 1
    if a[:1] == ["compare"] and len(a) == 4:
        print(json.dumps(compare(Path(a[1]), Path(a[2]), Path(a[3])), indent=1))
        return 0
    if a[:1] == ["summary"] and len(a) == 2:
        print(summary(json.loads(Path(a[1]).read_text())))
        return 0
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(main())
