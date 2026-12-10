#!/usr/bin/env python3
"""The lean callbacks' building blocks against the originals, bit for bit (2026-12-07, go-callbacks-vehicle-bench 2),
on THIS machine's numpy (the board's BLAS may treat signed zeros differently from the PC's):
  odometry_lean vs odometry_to_state  every odometry sample of the bench inputs + edge cases + random states
  setpoint_to_ned_lean vs setpoint_to_ned, ref_yaw vs ref_at().yaw, setpoint_lean vs Plan.setpoint,
  Supervisor.check_lean vs Supervisor.check (decisions, margins, tilt)
Prints "LEAN CHECK PASS" or "LEAN CHECK FAIL: ..." (exit 0 / 1). app/x500/test_state_bridge_lean.py runs the same.

    python3 lean_check.py [--inputs DIR]        (default: app/x500/params/bench)
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import planner_cl as PC  # noqa: E402
import references as REF  # noqa: E402
import state_bridge as B  # noqa: E402
import supervisor as SV  # noqa: E402


def same(a, b) -> bool:
    a, b = np.asarray(a, float), np.asarray(b, float)
    return a.shape == b.shape and a.tobytes() == b.tobytes()


def fields(x):
    o = B.state_to_odometry(x)
    return (B.POSE_FRAME_NED, o["position"].astype(np.float32), o["q"].astype(np.float32), B.VEL_FRAME_NED,
            o["velocity"].astype(np.float32), o["angular_velocity"].astype(np.float32))


def pair_ok(args, ua, ub, t=(5, 4)) -> str | None:
    ref = B.odometry_to_state(*args, ua, *t)
    new = B.odometry_lean(*args, ub, *t)
    if ref.valid != new.valid or ref.reason != new.reason:
        return f"validity {ref.reason!r} vs {new.reason!r}"
    if (ref.t_us, ref.t_sample_us) != (new.t_us, new.t_sample_us) or not same(ref.x, new.x):
        return f"x {ref.x} vs {new.x}"
    if ref.valid and not (same(new.x_lean[:9], ref.x[:9]) and np.all(np.isnan(new.x_lean[9:]))
                          and same(new.x9, ref.x[:9])):
        return "x_lean / x9"
    if ua.last != ub.last and not (ua.last is None and ub.last is None):
        return "unwrapper state"
    return None


def edge_cases() -> list:
    z3, nz3 = np.zeros(3, np.float32), np.array([-0.0, -0.0, -0.0], np.float32)
    cases = [(1, z3, np.array([1, 0, 0, 0], np.float32), 1, z3, z3),
             (1, nz3, np.array([1, -0.0, -0.0, -0.0], np.float32), 1, nz3, nz3),
             (1, z3, np.array([0, 0, 0, 1], np.float32), 1, z3, z3),
             (1, z3, np.array([0, -0.0, -0.0, 1], np.float32), 1, nz3, z3),
             (1, z3, np.array([0, 0, 0, -1], np.float32), 1, z3, z3),
             (1, z3, np.array([math.cos(math.pi / 4), 0, math.sin(math.pi / 4), 0], np.float32), 1, z3, z3),
             (1, np.full(3, np.nan, np.float32), np.array([1, 0, 0, 0], np.float32), 1, z3, z3),
             (2, z3, np.array([1, 0, 0, 0], np.float32), 1, z3, z3)]
    rng = np.random.default_rng(3)
    for _ in range(2000):
        x = rng.normal(0, 1, 12)
        x[4] = rng.choice([rng.uniform(-1.4, 1.4), math.pi / 2 - rng.uniform(0, 2e-3)])
        x[3], x[5] = rng.uniform(-math.pi, math.pi), rng.uniform(-math.pi, math.pi)
        cases.append(fields(x))
    return cases


def run_checks(inputs: Path) -> dict:
    fails, n = [], {"recorded": 0, "edge": 0}
    for f in sorted(inputs.glob("bench_hilw8_*.npz")):
        ua, ub = B.YawUnwrapper(), B.YawUnwrapper()
        for r in np.load(f)["odom"]:
            x = r[4:16]
            if r[3] > 0.5 and np.all(np.isfinite(x)):
                e = pair_ok(fields(x), ua, ub, (int(r[1] * 1e6), int(r[2] * 1e6)))
                n["recorded"] += 1
                if e:
                    fails.append(f"{f.name}: {e}")
                    break
    ua, ub = B.YawUnwrapper(), B.YawUnwrapper()
    for c in edge_cases():
        e = pair_ok(c, ua, ub)
        n["edge"] += 1
        if e:
            fails.append(f"edge: {e}")
            break
    rng = np.random.default_rng(5)
    vals = [np.zeros(3), np.array([-0.0, 0.0, -0.0]), *rng.normal(0, 3, (300, 3))]
    for p in vals:
        for yaw in (0.0, -0.0, math.pi, -math.pi, float(rng.uniform(-10, 10))):
            a, b = B.setpoint_to_ned(p, vals[7], yaw), B.setpoint_to_ned_lean(p, vals[7], yaw)
            if not (same(a[0], b[0]) and same(a[1], b[1]) and same([a[2]], [b[2]])):
                fails.append("setpoint_to_ned_lean")
                break
    for name in REF.NAMES:
        for mode in ("tangent", "constant"):
            for t in (-1.0, 0.0, 0.01, 12.345, REF.DURATION, REF.DURATION + 3, *rng.uniform(-2, 45, 200)):
                if not same([REF.ref_at(name, float(t), mode).yaw], [REF.ref_yaw(name, float(t), mode)]):
                    fails.append(f"ref_yaw {name} {mode} {t}")
                    break
    for _ in range(50):
        pl = PC.Plan(1, float(rng.uniform(0, 50)), rng.normal(0, 2, (PC.NH + 1, 12)), rng.normal(0, 1, (PC.NH, 3)), 0.0)
        PC.lean_tables(pl)
        for t in (pl.t_apply - 0.1, pl.t_apply, *(pl.t_apply + rng.uniform(0, 1.4, 40)), pl.t_apply + 5):
            a, b = pl.setpoint(float(t)), PC.setpoint_lean(pl, float(t))
            if not (same(a[0], b[0]) and same(a[1], b[1])):
                fails.append("setpoint_lean")
                break
    for _ in range(3000):
        x = rng.normal(0, 1.5, 9)
        x[2] = abs(x[2]) + 0.3
        x[3:5] = rng.normal(0, 0.15, 2)
        s1, s2 = SV.Supervisor(), SV.Supervisor()
        for ph in ("takeoff", "hover_start", "active", "hold_end"):
            ma, oa = float(rng.choice([0.01, 0.2])), float(rng.choice([0.01, 0.5]))
            r1 = s1.check(1.0, ph, np.r_[x, np.nan, np.nan, np.nan], True, ma, oa)
            r2 = s2.check_lean(1.0, ph, tuple(float(v) for v in x), True, ma, oa)
            if r1 != r2 or (s1.min_fence_margin, s1.min_safety_margin, s1.max_tilt_deg, s1.reasons, s1.counts) != \
                    (s2.min_fence_margin, s2.min_safety_margin, s2.max_tilt_deg, s2.reasons, s2.counts):
                fails.append("check_lean")
                break
    return {"pass": not fails, "fails": fails[:5], "samples": n}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--inputs", default=str(HERE.parent / "params" / "bench"))
    a = ap.parse_args(argv)
    r = run_checks(Path(a.inputs))
    print(f"lean check: {r['samples']['recorded']} recorded odometry samples, {r['samples']['edge']} edge/random cases; "
          f"numpy {np.__version__}")
    print("LEAN CHECK PASS" if r["pass"] else f"LEAN CHECK FAIL: {r['fails']}")
    return 0 if r["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
