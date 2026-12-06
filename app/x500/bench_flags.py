"""Cost-consistency check, rule v2 (fixed in .copilot/chats/2026-12-06-claude-to-claude-x500-go-rule-v2-real-link.md
section 2; replaces rule v1 of 2026-12-05-claude-to-claude-x500-go-hil-w8-c3n.md section 3; governs every bench from
2026-12-06 on, including the Versal port's X2).

J_pl = the board's own final fitness; J_half = the half C model's `cost` of the plan the board returned. A plan is
  "ok"         if |J_pl - J_half| <= max(0.01 |J_half|, K_LSB * 2^-15)   (the PL accumulates J in Q17.15);
  "edge_flip"  if not ok, and the plan's predicted rollout (solver form, double, stages 1..Nh) has |a_x| or |a_y| in
               [0.999, 1.001] x box at some stage, and the half C cost of the same plan with the box moved to 1.001 x
               or to 0.999 x box (isolated header copies: build_px4cl.py --box-scale) is ok against J_pl by the line
               above (either direction may pass);
  "flag"       otherwise.
Pass: zero flags. Edge flips are reported apart, with their count and the stages involved.
Exact grid (accepted 2026-12-06, go-k2-hilk-delay-stress section 1, a measurement fix): J_pl and every half C cost are
Q17.15 values carried as decimal text (the server's reply, the validation tool's print), so each is snapped to the
nearest multiple of 2^-15 before it is compared (snap()); a 6-decimal text (%.6f: px4cl_server.py's "Jrecomputed",
main_hls_validate's "J") is within 5e-7 of the value, well inside half an LSB (1.5e-5), so the snap recovers the exact
value at any J. (A 9-significant-digit text would not, above J ~ 1000.)

K_LSB comes from the evaluator cosims (RTL against C on the same inputs; app/x500/v2_floor.py -> v2_floor.json), fixed
before any re-scoring: see the value and its source below.
"""

from __future__ import annotations

import numpy as np

import arith_check as AC
import build_px4cl as BP
import px4cl_model as M

LSB = 2.0 ** -15
REL = 0.01
# k from the evaluator cosims, fixed 2026-12-06 before any re-scoring (app/x500/v2_floor.py -> v2_floor.json): max
# |RTL - C| = 2 LSB over the 50 valid words with J < 0.01 (the extra cosim on 4 HIL W8 ticks, records_hil.txt; the H1
# records reach no J < 0.01); the bench half C model equals the RTL's C model there within 0.017 LSB (print precision);
# every word with J >= 0.01 (max 28 LSB at J ~ 1.1, 0.17 % relative) is covered by the 1 % branch.
K_LSB = 2
EDGE_BAND = (0.999, 1.001)
BOX_SHIFTS = (1.001, 0.999)
NH, NU = 25, 3


def snap(J: float) -> float:
    """The Q17.15 value a decimal text of J stands for (nearest multiple of 2^-15)."""
    return round(float(J) / LSB) * LSB


def is_ok(J_pl: float, J_half: float, k: float | None = None) -> bool:
    k = K_LSB if k is None else k
    return abs(J_pl - J_half) <= max(REL * abs(J_half), k * LSB)


def axy_ratios(x0, u, box: float) -> np.ndarray:
    """per predicted stage 1..Nh: max(|a_x|, |a_y|) / box of the solver-form rollout."""
    roll = M.solver_rollout(np.asarray(x0, float), np.asarray(u, float).reshape(NH, NU))
    return np.abs(roll[1:, 6:8]).max(axis=1) / box


def classify(J_pl: float, J_half: float, ratios, J_shift: dict | None, k: float | None = None) -> str:
    if is_ok(J_pl, J_half, k):
        return "ok"
    ratios = np.asarray(ratios if ratios is not None else [], float)
    in_band = bool(np.any((ratios >= EDGE_BAND[0]) & (ratios <= EDGE_BAND[1])))
    if in_band and J_shift and any(is_ok(J_pl, v, k) for v in J_shift.values()):
        return "edge_flip"
    return "flag"


def binaries(w: int, point: str = "x500_est_h0", clamp: str = "axis") -> dict:
    """{None: the bench half binary, 1.001: box x 1.001, 0.999: box x 0.999} (W outside O2_SETS: no shifted builds,
    so an off-band plan can only be "ok" or "flag")."""
    if w not in BP.O2_SETS:
        return {None: BP.binary(w, half=True, point=point, clamp=clamp)}
    return {s: BP.binary(w, half=True, point=point, clamp=clamp, box_scale=s) for s in (None, *BOX_SHIFTS)}


def check_plan(bins: dict, x, xref, u, J_pl: float, box: float, J_half: float | None = None,
               k: float | None = None) -> dict:
    """Classify one board plan (u normalized, Nh x Nu). bins: binaries(w). Runs the box-shifted costs only if needed."""
    u = np.asarray(u, float).reshape(NH, NU)
    seq = [*np.ravel(x), *np.ravel(xref), *u.ravel()]
    if J_half is None:
        J_half = AC.run_tool(bins[None], ["cost"], seq)["J"][0]
    J_pl, J_half = snap(J_pl), snap(J_half)                 # exact Q17.15 grid
    out = {"J_pl": float(J_pl), "J_half": float(J_half), "d_lsb": (J_pl - J_half) / LSB,
           "rel": abs(J_pl - J_half) / max(abs(J_half), 1e-9)}
    if is_ok(J_pl, J_half, k):
        out.update(cls="ok", ratios=None, J_shift=None, stages_in_band=None)
        return out
    r = axy_ratios(x, u, box)
    stages = [int(i + 1) for i in np.where((r >= EDGE_BAND[0]) & (r <= EDGE_BAND[1]))[0]]
    J_shift = ({s: snap(AC.run_tool(bins[s], ["cost"], seq)["J"][0]) for s in BOX_SHIFTS if s in bins} or None) if stages else None
    out.update(ratios=[float(v) for v in r], stages_in_band=stages,
               J_shift={f"{s:g}": v for s, v in J_shift.items()} if J_shift else None,
               cls=classify(J_pl, J_half, r, J_shift, k))
    return out


def summary(checks: list[dict]) -> dict:
    cls = [c["cls"] for c in checks]
    edge = [c for c in checks if c["cls"] == "edge_flip"]
    return {"rule": "v2", "k_lsb": K_LSB, "n": len(cls), "within": cls.count("ok"), "edge_flips": len(edge),
            "edge_flip_stages": sorted({s for c in edge for s in c["stages_in_band"]}),
            "flags": cls.count("flag"), "pass": cls.count("flag") == 0,
            "max_abs_d_lsb_within": float(max((abs(c["d_lsb"]) for c in checks if c["cls"] == "ok"), default=0.0))}
