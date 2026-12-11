"""The supervisor and failsafe desk test's sequence check, ON THE BOARD after each test (go-cube-supervisor-desk 2.5).

Label: bench, CubePilot Cube Orange+ on the desk, no motors or ESCs, PX4 v1.17.0: supervisor and failsafe desk test.
Pass rule: each test's expected sequence happens in the expected order (the times are descriptive, reported by
analyze_sup.py on the PC from the ULog). Inputs, all on the board's system clock (the node runs --system-time):
  RUN/node_summary.json or RUN/raw/events.jsonl   the node's events ("phase X", "supervisor: ...", "done: ...")
  RUN/mocap/desk_mocap.json, px4_monitor.csv      desk_mocap's events (cut start/end) and PX4's status as received
  RUN/sup_events.txt                              sup_board.sh's own marks ("node killed", "disarm prompted")
The expected sequences are PX4 v1.17.0's behaviour read from the source at d6f12ad (docs/x500/step4_procedure.md,
"Supervisor and failsafe desk test"); nav_state 14 = OFFBOARD, 18 = AUTO_LAND; arming_state 1 = DISARMED, 2 = ARMED.
Also: no arming before the node's first event, and no re-arming after the final disarm (outside a test).

    python3 sup_check.py RUN --test T1 [--json OUT]      exit 0: the sequence matches; 1: it does not
"""

from __future__ import annotations

import argparse
import csv
import json
import re
import sys
from pathlib import Path

LABEL = "bench, CubePilot Cube Orange+ on the desk, no motors or ESCs, PX4 v1.17.0: supervisor and failsafe desk test"
NAV_OFFBOARD, NAV_LAND = 14, 18
ARMED, DISARMED = 2, 1


def node_events(run: Path) -> list[tuple[float, str, str]]:
    """(t, 'node', text): node_summary.json's events, or the raw events.jsonl when the node was killed."""
    s = run / "node_summary.json"
    evs = []
    if s.exists():
        evs = json.loads(s.read_text()).get("events", [])
    else:
        r = run / "raw" / "events.jsonl"
        if r.exists():
            for line in r.read_text().splitlines():
                try:
                    evs.append(json.loads(line))
                except json.JSONDecodeError:
                    pass                                   # a torn last line after SIGKILL
    out = [(float(e["t_sim"]), "node", str(e["event"])) for e in evs if "t_sim" in e]
    if not s.exists():                                     # killed: add console lines the raw log does not hold
        have = {o[2] for o in out}                         # (their time is the console's print time, <= ~1 s late)
        c = run / "arena.log"
        if c.exists():
            for line in c.read_text(errors="replace").splitlines():
                m = re.match(r"^\[(?:INFO|WARN|ERROR)\] \[(\d+\.\d+)\] \[[^\]]+\]: (.*)$", line)
                if m and m.group(2) not in have:
                    out.append((float(m.group(1)), "node", m.group(2)))
    return out


def px4_rows(run: Path) -> list[tuple[float, str, list]]:
    f = run / "mocap" / "px4_monitor.csv"
    out = []
    if f.exists():
        with open(f) as fh:
            for r in csv.DictReader(fh):
                out.append((float(r["wall"]), "px4:" + r["kind"], [r["v1"], r["v2"], r["v3"]]))
    return out


def tool_events(run: Path) -> list[tuple[float, str, str]]:
    out = []
    j = run / "mocap" / "desk_mocap.json"
    if j.exists():
        out += [(float(w), "mocap", str(m)) for w, m in json.loads(j.read_text()).get("events", [])]
    s = run / "sup_events.txt"
    if s.exists():
        for line in s.read_text().splitlines():
            t, _, msg = line.partition(" ")
            if t:
                out.append((float(t), "sup", msg))
    return out


# ------------------------------------------------------------------------------------------------ matchers
def node(prefix: str):
    return lambda it: it[1] == "node" and it[2].startswith(prefix)


def node_has(*parts: str):
    return lambda it: it[1] == "node" and all(p in it[2] for p in parts)


def nav(n: int):
    return lambda it: it[1] == "px4:status" and int(it[2][0]) == n


def arming(a: int):
    return lambda it: it[1] == "px4:status" and int(it[2][1]) == a


def landed():
    return lambda it: it[1] == "px4:land" and int(it[2][0]) == 1


def offboard_lost():
    return lambda it: it[1] == "px4:fs" and int(it[2][0]) == 1


def tool(prefix: str, src: str):
    return lambda it: it[1] == src and it[2].startswith(prefix)


START = [("PX4 in Offboard (nav_state 14)", nav(NAV_OFFBOARD)), ("PX4 armed", arming(ARMED)),
         ("node: phase takeoff", node("phase takeoff"))]
TO_ACTIVE = START + [("node: phase hover_start", node("phase hover_start")), ("node: phase active", node("phase active"))]
LAND_END = [("PX4 in Land (nav_state 18)", nav(NAV_LAND)), ("PX4 landed (land detector)", landed()),
            ("PX4 disarmed (auto-disarm after landing)", arming(DISARMED))]
EXPECTED = {
    "T0": START + [("node: supervisor takeoff failure (30 s)", node("supervisor: takeoff: did not settle")),
                   ("node: phase land (NAV_LAND after the 2 s hold)", node("phase land"))] + LAND_END
          + [("node: done failed (takeoff)", node_has("done: failed", "takeoff"))],
    "T1": TO_ACTIVE + [("node: phase hold_end (40 s of active)", node("phase hold_end")),
                       ("node: phase land", node("phase land"))] + LAND_END
          + [("node: done complete", node("done: complete"))],
    "T2": TO_ACTIVE + [("desk_mocap: cut start", tool("cut start", "mocap")),
                       ("node: supervisor stale (mocap age > 0.1 s)", node("supervisor: stale: mocap age")),
                       ("node: phase land (NAV_LAND after the 2 s hold)", node("phase land"))] + LAND_END
          + [("node: done failed (stale)", node_has("done: failed", "stale"))],
    "T3": TO_ACTIVE + [("the node killed (SIGKILL)", tool("node killed", "sup")),
                       ("PX4: offboard_control_signal_lost (COM_OF_LOSS_T)", offboard_lost())] + LAND_END,
    "T4": TO_ACTIVE + [("the user prompted to force-disarm", tool("disarm prompted", "sup")),
                       ("PX4 disarmed (by the user)", arming(DISARMED)),
                       ("node: done failed (disarmed by PX4)", node_has("done: failed", "disarmed by PX4"))],
}
OUTCOME = {"T0": "failed", "T1": "complete", "T2": "failed", "T3": None, "T4": "failed"}


def check(test: str, items: list) -> dict:
    items = sorted(items, key=lambda it: it[0])
    steps, i, ok = [], 0, True
    for label, match in EXPECTED[test]:
        j = next((k for k in range(i, len(items)) if match(items[k])), None)
        if j is None:
            ok = False
            seen = next((k for k in range(len(items)) if match(items[k])), None)
            steps.append({"step": label, "ok": False,
                          "note": "not seen" if seen is None else f"seen out of order at t={items[seen][0]:.3f}"})
        else:
            steps.append({"step": label, "ok": True, "t": items[j][0], "item": f"{items[j][1]} {items[j][2]}"})
            i = j + 1
    # outside the test: armed before the node's first event, or armed again after the final disarm
    t_node0 = min((it[0] for it in items if it[1] == "node"), default=None)
    arm_rows = [it for it in items if it[1] == "px4:status" and int(it[2][1]) == ARMED]
    early = [it for it in arm_rows if t_node0 is not None and it[0] < t_node0]
    disarms = [it[0] for it in items if it[1] == "px4:status" and int(it[2][1]) == DISARMED]
    last_dis = max(disarms) if disarms else None
    first_arm = min((it[0] for it in arm_rows), default=None)
    late = [it for it in arm_rows if last_dis is not None and first_arm is not None and it[0] > last_dis
            and last_dis > first_arm]
    outside = {"armed_before_the_node": len(early), "armed_again_after_the_final_disarm": len(late)}
    if early or late:
        ok = False
    return {"test": test, "ok": ok, "steps": steps, "outside_the_test": outside}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    ap.add_argument("--test", required=True, choices=sorted(EXPECTED))
    ap.add_argument("--json", default="")
    a = ap.parse_args(argv)
    run = Path(a.run)
    items = node_events(run) + px4_rows(run) + tool_events(run)
    res = check(a.test, items)
    s = run / "node_summary.json"
    res["node_outcome"] = json.loads(s.read_text()).get("result") if s.exists() else None
    want = OUTCOME[a.test]
    if want is not None and (res["node_outcome"] or {}).get("outcome") != want:
        res["ok"] = False
    for st in res["steps"]:
        print(f"    {'PASS' if st['ok'] else 'FAIL'} {st['step']}"
              + (f"  (t {st['t']:.3f}: {st['item'][:90]})" if st["ok"] else f"  ({st['note']})"))
    print(f"    {'PASS' if not any(res['outside_the_test'].values()) else 'FAIL'} nothing armed outside the test: "
          f"{res['outside_the_test']}")
    print(f"    node outcome: {res['node_outcome']} (expected {want or 'none: the node is killed'})")
    print(f"SUP CHECK {a.test} {'PASS' if res['ok'] else 'FAIL'}")
    if a.json:
        Path(a.json).write_text(json.dumps(res, indent=1))
    return 0 if res["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
