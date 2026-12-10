#!/usr/bin/env python3
"""Identity on every input of go-cpp-node 2.2, in its order (docs/x500/cpp_node_plan.md section 4.1):
  1. the slice slice_R1_seed6_60: the node_replay default arguments (drawn charge, from the tape) against the
     committed reference slice_R1_seed6_60_identity_ref.npz AND the Python node; and the flying configuration
  2. hilw8_R1_seed6, hilw8_R2_seed6: default and flying configuration
  3. the six bench inputs (params/bench): the whole flight, flying configuration (the stub's replies from the staged
     params/bench/bench_replies_*.npz when present: the board)
  --perturbed: also the six perturbed tapes (the off-nominal paths; go-cpp-node 4.1, go-cpp-board 3.2 item 4)
Each: cpp_tape.py (the Python node in lockstep) -> x500_replay -> cpp_identity.py. Writes OUT/identity_all.json.

    python3 cpp_identity_all.py OUT --replay PATH/TO/x500_replay [--only NAME]
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
APP = HERE.parent
FLY = "--charge-fixed 0.042 --gc-pause-active --lean-callbacks"
REF = APP / "params/replay/slice_R1_seed6_60_identity_ref.npz"


PERTURBED = [  # (name, what, input, extra cpp_tape arguments)
    ("pert_mocap_gap", "bench", "bench_hilw8_c3n_R2_seed7.npz", ["--gap", "mocap:12:12.25"]),
    ("pert_timeout3", "bench", "bench_hilw8_c3n_R1_seed6.npz", ["--timeout-ks", "200,201,202"]),
    ("pert_timeouts6", "bench", "bench_hilw8_c3n_R1_seed8.npz", ["--timeout-ks", "40,41,100,300,301,500"]),
    ("pert_odom_gap", "bench", "bench_hilw8_c3n_R2_seed6.npz", ["--gap", "odom:20:20.2"]),
    ("pert_lpos_gap", "replay", "hilw8_R1_seed6.npz", ["--gap", "lpos:10:10.4", "--gap", "lpos:25:25.12"]),
    ("pert_drop_rand", "bench", "bench_hilw8_c3n_R1_seed6.npz", ["--drop-odom", "rand:0.3", "--drop-seed", "3"]),
    ("pert_sysid2", "bench", "bench_hilw8_c3n_R2_seed8.npz", ["--sysid", "2"]),     # go-step4-readiness 3.1
]


def cases() -> list:
    c = [("slice_default", "replay", APP / "params/replay/slice_R1_seed6_60.npz", "", REF),
         ("slice_fly", "replay", APP / "params/replay/slice_R1_seed6_60.npz", FLY, None)]
    for r in ("R1", "R2"):
        c.append((f"hilw8_{r}_default", "replay", APP / f"params/replay/hilw8_{r}_seed6.npz", "", None))
        c.append((f"hilw8_{r}_fly", "replay", APP / f"params/replay/hilw8_{r}_seed6.npz", FLY, None))
    for f in sorted((APP / "params/bench").glob("bench_hilw8_*.npz")):
        c.append((f.stem.replace("bench_hilw8_c3n_", "bench_") + "_fly", "bench", f, FLY, None))
    return c


def perturbed() -> list:
    return [(n, w, APP / ("params/bench" if w == "bench" else "params/replay") / f, FLY, None, x)
            for n, w, f, x in PERTURBED]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("--replay", required=True)
    ap.add_argument("--only", default=None)
    ap.add_argument("--perturbed", action="store_true", help="also the six perturbed tapes")
    a = ap.parse_args(argv)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    py = sys.executable
    summary = {}
    todo = [(*c, []) for c in cases()] + (perturbed() if a.perturbed else [])
    for name, what, inp, nargs, ref, extra in todo:
        if a.only and a.only != name:
            continue
        d = out / name
        t0 = time.monotonic()
        r = subprocess.run([py, "-s", str(HERE / "cpp_tape.py"), what, str(inp), str(d), f"--node-args={nargs}",
                            *extra], capture_output=True, text=True)
        if r.returncode:
            summary[name] = {"pass": False, "error": "tape: " + r.stderr[-800:]}
            print(f"FAIL {name}: tape {r.stderr[-300:]}")
            continue
        r = subprocess.run([a.replay, str(d / "tape.bin"), str(d / "cpp")], capture_output=True, text=True)
        if r.returncode:
            summary[name] = {"pass": False, "error": "x500_replay: " + (r.stderr + r.stdout)[-800:]}
            print(f"FAIL {name}: x500_replay {(r.stderr + r.stdout)[-300:]}")
            continue
        r = subprocess.run([py, "-s", str(HERE / "cpp_identity.py"), str(d)] + (["--ref", str(ref)] if ref else []),
                           capture_output=True, text=True)
        res = json.loads((d / "identity.json").read_text())
        tape = json.loads((d / "tape.json").read_text())
        summary[name] = {"pass": res["pass"], "inputs": inp.name, "node_args": nargs, "events": tape["events"],
                         "requests": res["requests"]["n"], "messages": res["messages"]["n"],
                         "message_kinds": res["messages"].get("kinds"), "stream_rows": res["log_stream"]["rows"],
                         "events_compared": res["events"]["n"], "seconds": round(time.monotonic() - t0, 1),
                         "failing": [k for k, v in res.items() if isinstance(v, dict) and v.get("pass") is False],
                         "vs_reference": res.get("vs_reference", {}).get("pass")}
        print(f"{'PASS' if res['pass'] else 'FAIL'} {name}: {summary[name]}", flush=True)
    (out / "identity_all.json").write_text(json.dumps(summary, indent=1))
    ok = all(v["pass"] for v in summary.values())
    print("ALL IDENTICAL" if ok else "NOT ALL IDENTICAL")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
