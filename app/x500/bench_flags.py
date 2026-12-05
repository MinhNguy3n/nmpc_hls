"""Cost-consistency flags with edge flips reported apart (rule fixed in
.copilot/chats/2026-12-05-claude-to-claude-x500-go-hil-w8-c3n.md section 3; for every bench from 2026-12-05 on).

Implementation-consistency check: the PL's own final fitness J_pl against the half C model's `cost` of the plan the
board returned, J_half. A plan is
  "ok"         if |J_pl - J_half| <= 1 % of |J_half|;
  "edge_flip"  if not ok, and the plan's rollout |a_x| or |a_y| (the solver-form double rollout from x, predicted
               stages 1..Nh) lies within 0.1 % of the a_x/a_y box, and scaling the plan 0.1 % inward brings the half C
               cost within 1 % of J_pl (the step penalty at the box lands the same plan on different sides);
  "flag"       otherwise. Only these count against the check: it passes if no "flag" remains.
Both edge conditions are required, so a real cost mismatch away from the box (or one the inward scaling does not
remove) stays a flag (test_bench_flags.py checks that it can fail).
"""

from __future__ import annotations

import numpy as np

import arith_check as AC
import px4cl_model as M

REL_FLAG = 0.01      # the 1 % consistency check
EDGE_TOL = 1e-3      # rollout |a| within 0.1 % of the box
INWARD = 1e-3        # the plan scaled 0.1 % inward
NH, NU = 25, 3


def axy_over_box(x0, u, box: float) -> float:
    """max over the predicted stages of |a_x|, |a_y| (solver-form rollout) divided by the box."""
    roll = M.solver_rollout(np.asarray(x0, float), np.asarray(u, float).reshape(NH, NU))
    return float(np.abs(roll[1:, 6:8]).max() / box)


def classify(J_pl: float, J_half: float, J_half_inward: float | None, axy_ratio: float | None) -> str:
    if abs(J_pl - J_half) <= REL_FLAG * max(abs(J_half), 1e-9):
        return "ok"
    if (axy_ratio is not None and J_half_inward is not None and abs(axy_ratio - 1.0) <= EDGE_TOL
            and abs(J_half_inward - J_pl) <= REL_FLAG * max(abs(J_pl), 1e-9)):
        return "edge_flip"
    return "flag"


def check_plan(half_bin, x, xref, u, J_pl: float, box: float, J_half: float | None = None) -> dict:
    """Classify one board plan (u normalized, Nh x Nu); runs the half C `cost` (twice only if needed)."""
    u = np.asarray(u, float).reshape(NH, NU)
    seq = lambda uu: [*np.ravel(x), *np.ravel(xref), *uu.ravel()]  # noqa: E731
    if J_half is None:
        J_half = AC.run_tool(half_bin, ["cost"], seq(u))["J"][0]
    out = {"J_pl": float(J_pl), "J_half": float(J_half), "rel": abs(J_pl - J_half) / max(abs(J_half), 1e-9)}
    if out["rel"] <= REL_FLAG:
        out.update(J_half_inward=None, axy_over_box=None, cls="ok")
        return out
    out["J_half_inward"] = AC.run_tool(half_bin, ["cost"], seq(u * (1 - INWARD)))["J"][0]
    out["axy_over_box"] = axy_over_box(x, u, box)
    out["cls"] = classify(J_pl, J_half, out["J_half_inward"], out["axy_over_box"])
    return out


def summary(checks: list[dict]) -> dict:
    cls = [c["cls"] for c in checks]
    rel_ok = [c["rel"] for c in checks if c["cls"] == "ok"]
    return {"n": len(cls), "within": cls.count("ok"), "edge_flips": cls.count("edge_flip"), "other_flags": cls.count("flag"),
            "pass": cls.count("flag") == 0, "max_rel_within": float(max(rel_ok)) if rel_ok else None,
            "median_rel_all": float(np.median([c["rel"] for c in checks])) if checks else None,
            "rule": "ok <= 1 %; edge flip = rollout |a| within 0.1 % of the box and the 0.1 % inward plan within 1 % of "
                    "J_pl; passes if no other flag"}
