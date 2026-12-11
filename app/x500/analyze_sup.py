"""The supervisor and failsafe desk test's analysis, ON THE PC (go-cube-supervisor-desk 2.7, 2026-12-11).

Label: bench, CubePilot Cube Orange+ on the desk, no motors or ESCs, PX4 v1.17.0: supervisor and failsafe desk test.
A rehearsal for the same test on the 6C in the X500 (props off), which is the one that counts for plan step 13. Not a
flight result. The PASS/FAIL of each test is its sequence (sitl/sup_check.py, already run on the board, re-run here);
every time below is DESCRIPTIVE.

Inputs: the test folders (sup_runs/<T>_<time>/run1, one per test), the session's ULog converted with
    ulog2csv -m vehicle_command,vehicle_command_ack,vehicle_status,failsafe_flags,actuator_armed,
                vehicle_land_detected,offboard_control_mode,timesync_status,hover_thrust_estimate,
                vehicle_thrust_setpoint -o CSVDIR LOG.ulg
and the .ulg itself for the board check (--fc cube-orange-plus: ver_hw and ver_sw, as analyze_step4.py).
The clocks: the node, desk_mocap and sup_board.sh run on the board's system clock; a ULog time (PX4 hrt, us) maps to
it as (t - timesync_status.estimated_offset, interpolated) * 1e-6, as analyze_step4.py's up-link (SYNCT 1).
A node command's ULog timestamp is the node's stamp (its last odometry sample time, mapped by PX4's client), NOT its
send time; the command -> ack interval therefore includes up to one odometry period before the send.

Per test, the chain (each as board time and as the interval from the previous step, ms):
  every test   node: DO_SET_MODE (176) -> ack -> nav_state 14 -> the node's receipt;
               node: ARM (400) -> ack -> arming 2 -> the node's receipt
  T0/T1/T2     the trigger (T0: the takeoff failure event; T1: phase land; T2: desk_mocap's cut start -> the node's
               stale event) -> NAV_LAND (21) -> ack -> nav_state 18 -> landed -> disarmed -> the node's done
  T3           SIGKILL -> the last offboard_control_mode in the ULog -> offboard_control_signal_lost -> nav_state
               (and failsafe) -> landed -> disarmed
  T4           the prompt -> disarmed (actuator_armed) -> the node's receipt -> the node's done
Over AUTO_LAND -> landed (go-cube-supervisor-H1 1): the thrust setpoint (-vehicle_thrust_setpoint.xyz[2]) and PX4's
hover thrust estimate (hover_thrust_estimate.hover_thrust; the land detector uses it when MPC_USE_HTE = 1,
MulticopterLandDetector.cpp:102-107, 137-149), and the land detector's low-thrust threshold MPC_THR_MIN +
0.1 (hover - MPC_THR_MIN) (:254-262) at the landed time. These intervals are all ULog times (one clock).

    python3 analyze_sup.py RUN [RUN...] --tests T1,T2,... --ulog-csv DIR --ulog LOG.ulg --fc cube-orange-plus
        [--out sup_eval.json]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "sitl"))
import analyze_step4 as A4  # noqa: E402
import sup_check as SC  # noqa: E402

LABEL = SC.LABEL
CMD_NAME = {176: "DO_SET_MODE", 400: "ARM_DISARM", 21: "NAV_LAND"}


class Clock:
    def __init__(self, ts: dict | None):
        self.ts = ts if ts is not None and "estimated_offset" in ts and len(ts["timestamp"]) else None

    def __call__(self, t_us):
        t = np.asarray(t_us, float)
        off = np.interp(t, self.ts["timestamp"], self.ts["estimated_offset"]) if self.ts else 0.0
        return (t - off) * 1e-6


def changes(t: np.ndarray, v: np.ndarray) -> list[tuple[float, float]]:
    """(t, value) at each change of v (the first sample included)."""
    out = []
    for i in range(len(v)):
        if i == 0 or v[i] != v[i - 1]:
            out.append((float(t[i]), float(v[i])))
    return out


def first_after(seq, t0: float | None, pred=lambda v: True):
    if t0 is None:
        return None
    return next((t for t, v in seq if t >= t0 and pred(v)), None)


def node_status(run: Path) -> list[tuple[float, float, float]]:
    s = A4.load(run, "status")
    return [(float(r[0]), float(r[1]), float(r[2])) for r in s] if s.ndim == 2 and s.shape[1] >= 3 else []


def chain(steps: list[tuple[str, float | None]]) -> list[dict]:
    out, prev = [], None
    for name, t in steps:
        out.append({"step": name, "t": t, "ms_from_previous": None if t is None or prev is None else 1e3 * (t - prev)})
        if t is not None:
            prev = t
    return out


def thrust_over(U: dict, clk: Clock, t0: float | None, t1: float | None, thr_min: float) -> dict | None:
    """The thrust setpoint and the hover thrust estimate between t0 (AUTO_LAND) and t1 (landed), ULog times."""
    ts, he = U.get("vehicle_thrust_setpoint"), U.get("hover_thrust_estimate")
    if t0 is None or ts is None or "xyz[2]" not in ts:
        return None
    tt = clk(ts["timestamp"])
    end = t1 if t1 is not None else float(tt[-1])
    m = (tt >= t0) & (tt <= end)
    thr = -ts["xyz[2]"][m]
    out = {"thrust_at_land_start": float(thr[0]) if len(thr) else None, "thrust_min": float(thr.min()) if len(thr) else None,
           "thrust_at_landed": float(thr[-1]) if len(thr) else None, "samples": int(m.sum())}
    if he is not None and "hover_thrust" in he:
        th = clk(he["timestamp"])
        h0 = he["hover_thrust"][th <= t0]
        h1 = he["hover_thrust"][th <= end]
        out["hover_estimate_at_land_start"] = float(h0[-1]) if len(h0) else None
        out["hover_estimate_at_landed"] = float(h1[-1]) if len(h1) else None
        if len(h1):
            out["land_detector_threshold_at_landed"] = thr_min + 0.1 * (float(h1[-1]) - thr_min)
    return out


def analyze_test(test: str, run: Path, U: dict, clk: Clock, thr_min: float = 0.12) -> dict:
    items = SC.node_events(run) + SC.px4_rows(run) + SC.tool_events(run)
    seq = SC.check(test, items)
    t_lo = min((it[0] for it in items), default=None)
    t_hi = max((it[0] for it in items), default=None)
    win = (lambda t: (t >= t_lo - 1) & (t <= t_hi + 5)) if t_lo is not None else (lambda t: t == t)

    def ulog_series(topic, field):
        d = U.get(topic)
        if d is None or field not in d:
            return []
        t = clk(d["timestamp"])
        m = win(t)
        return changes(t[m], d[field][m])

    cmds = []
    vc, va = U.get("vehicle_command"), U.get("vehicle_command_ack")
    if vc is not None:
        t = clk(vc["timestamp"])
        ext = vc.get("from_external", np.ones_like(t))
        for i in np.where(win(t) & (ext == 1))[0]:
            cmds.append((float(t[i]), int(vc["command"][i]), float(vc["param1"][i])))

    def ack_after(cmd, t0):
        if va is None or t0 is None:
            return None, None
        t = clk(va["timestamp"])
        k = np.where((va["command"] == cmd) & (t >= t0 - 0.005))[0]
        return (float(t[k[0]]), int(va["result"][k[0]])) if len(k) else (None, None)

    nav = ulog_series("vehicle_status", "nav_state")
    arm = ulog_series("actuator_armed", "armed")
    if not arm:
        arm = [(t, 1.0 if v == 2 else 0.0) for t, v in ulog_series("vehicle_status", "arming_state")]
    landed = ulog_series("vehicle_land_detected", "landed")
    oblost = ulog_series("failsafe_flags", "offboard_control_signal_lost")
    ns = node_status(run)
    node_nav = [(t, n) for t, n, a in ns]
    node_arm = [(t, a) for t, n, a in ns]
    def ev_t(prefix, src=None):
        return next((it[0] for it in sorted(items, key=lambda x: x[0])
                     if isinstance(it[2], str) and it[2].startswith(prefix) and (src is None or it[1] == src)), None)

    out = {"test": test, "sequence_ok": seq["ok"], "sequence": seq["steps"], "chains": {}}

    def cmd_chain(code, pred_state, state_seq, node_seq, name):
        t_cmd = next((t for t, c, p in cmds if c == code and (code != 400 or p == 1.0)), None)
        t_ack, res = ack_after(code, t_cmd)
        t_state = first_after(state_seq, t_cmd, pred_state)
        t_node = first_after(node_seq, t_state, pred_state)
        out["chains"][name] = {"ack_result": res, "steps": chain(
            [(f"node {CMD_NAME[code]} (its stamp)", t_cmd), ("PX4 ack", t_ack), ("PX4 state change", t_state),
             ("the node's receipt", t_node)])}
        return t_state

    cmd_chain(176, lambda v: v == 14, nav, node_nav, "offboard request")
    cmd_chain(400, lambda v: v >= 1, arm, [(t, 1.0 if a == 2 else 0.0) for t, a in node_arm], "arming")
    t_dis_seq = [(t, v) for t, v in arm]
    if test in ("T0", "T1", "T2"):
        trig = {"T0": ev_t("supervisor: takeoff"), "T1": ev_t("phase land"), "T2": ev_t("cut start", "mocap")}[test]
        stale = ev_t("supervisor: stale") if test == "T2" else None
        t_land_cmd = next((t for t, c, p in cmds if c == 21), None)
        t_ack, res = ack_after(21, t_land_cmd)
        t18 = first_after(nav, t_land_cmd, lambda v: v == 18)
        t_ld = first_after(landed, t18, lambda v: v == 1)
        t_dis = first_after(t_dis_seq, t_ld, lambda v: v == 0)
        steps = [("the trigger", trig)] + ([("node: stale event", stale)] if test == "T2" else []) + [
            ("node NAV_LAND (its stamp)", t_land_cmd), ("PX4 ack", t_ack), ("nav_state 18", t18), ("landed", t_ld),
            ("disarmed", t_dis), ("node: done", ev_t("done:"))]
        out["chains"]["land"] = {"ack_result": res, "steps": chain(steps),
                                 "thrust_and_hover_estimate": thrust_over(U, clk, t18, t_ld, thr_min)}
    if test == "T3":
        kill = ev_t("node killed", "sup")
        ocm = U.get("offboard_control_mode")
        t_last = None
        if ocm is not None:
            t = clk(ocm["timestamp"])
            k = np.where(win(t) & (t <= (kill or np.inf) + 0.5))[0]
            t_last = float(t[k[-1]]) if len(k) else None
        t_lost = first_after(oblost, t_last, lambda v: v == 1)
        t_nav = first_after(nav, t_lost, lambda v: v != 14)
        nav_to = next((v for t, v in nav if t == t_nav), None)
        t_ld = first_after(landed, t_nav, lambda v: v == 1)
        t_dis = first_after(t_dis_seq, t_ld, lambda v: v == 0)
        out["chains"]["offboard loss"] = {"nav_state_after": nav_to,
                                          "thrust_and_hover_estimate": thrust_over(U, clk, t_nav, t_ld, thr_min),
                                          "steps": chain(
            [("SIGKILL", kill), ("the last offboard_control_mode in the ULog", t_last),
             ("offboard_control_signal_lost", t_lost), (f"nav_state -> {nav_to}", t_nav), ("landed", t_ld),
             ("disarmed", t_dis)])}
    if test == "T4":
        pr = ev_t("disarm prompted", "sup")
        t_dis = first_after(t_dis_seq, pr, lambda v: v == 0)
        t_node = first_after([(t, a) for t, a in node_arm], t_dis, lambda v: v == 1)
        out["chains"]["user disarm"] = {"steps": chain([("the prompt", pr), ("disarmed (ULog)", t_dis),
                                                        ("the node's receipt", t_node), ("node: done", ev_t("done:"))])}
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--tests", required=True, help="comma-separated, one per run (T0..T4)")
    ap.add_argument("--ulog-csv", required=True)
    ap.add_argument("--ulog", default=None)
    ap.add_argument("--fc", choices=sorted(A4.FC), default=None)
    ap.add_argument("--out", default=None)
    ap.add_argument("--thr-min", type=float, default=0.12, help="MPC_THR_MIN as read out (default 0.12, PX4's)")
    a = ap.parse_args(argv)
    tests = a.tests.split(",")
    if len(tests) != len(a.runs) or any(t not in SC.EXPECTED for t in tests):
        ap.error("--tests: one of T0..T4 per run")
    board = A4.board_identity(a.fc, Path(a.ulog) if a.ulog else None)
    d = Path(a.ulog_csv)
    U = {k: A4.ulog_csv(d, k) for k in ("vehicle_command", "vehicle_command_ack", "vehicle_status", "failsafe_flags",
                                         "actuator_armed", "vehicle_land_detected", "offboard_control_mode",
                                         "timesync_status", "hover_thrust_estimate", "vehicle_thrust_setpoint")}
    clk = Clock(U["timesync_status"])
    res = {"label": LABEL, "board_identity": board, "timesync_in_ulog": clk.ts is not None,
           "missing_ulog_topics": sorted(k for k, v in U.items() if v is None), "tests": []}
    print(f"== {LABEL}; board: {board['name']} ({'verified from the ULog' if board['verified'] else 'unverified'})")
    for t, r in zip(tests, a.runs):
        o = analyze_test(t, Path(r), U, clk, a.thr_min)
        res["tests"].append({"run": r, **o})
        print(f"\n== {t}: sequence {'PASS' if o['sequence_ok'] else 'FAIL'} ({r})")
        for name, c in o["chains"].items():
            print(f"| {name} | t (board) | ms from the previous step |" + (f"  (ack result {c['ack_result']})"
                                                                           if c.get("ack_result") is not None else ""))
            for s in c["steps"]:
                ms = "" if s["ms_from_previous"] is None else f"{s['ms_from_previous']:.1f}"
                tt = "-" if s["t"] is None else f"{s['t']:.3f}"
                print(f"| {s['step']} | {tt} | {ms} |")
            if c.get("thrust_and_hover_estimate"):
                print("  thrust / hover estimate (AUTO_LAND -> landed):", json.dumps(c["thrust_and_hover_estimate"]))
    out = Path(a.out) if a.out else Path(a.runs[0]).parent.parent / "sup_eval.json"
    out.write_text(json.dumps(res, indent=1, default=float))
    print(f"\nreport: {out}")
    return 0 if all(x["sequence_ok"] for x in res["tests"]) else 1


if __name__ == "__main__":
    sys.exit(main())
