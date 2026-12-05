"""H0 (2026-12-04): offline check of the excite_hi excitation before any Gazebo run. Simulates PX4's closed loop
(px4cl_model, PX4 v1.17 stock position gains as flown by x500_est) over the excitation's setpoints, for a range of
acceleration lags tau_xy (x500_est's is not identified yet), and checks: the geofence margin (the supervisor trips
inside 0 m), the predicted tilt (|a_xy| / g; the supervisor trips above 10 deg) and the horizontal speeds reached.
The model has no integrator and no attitude dynamics beyond the lag, so a margin is kept: pass = fence margin
>= 0.5 m and predicted tilt <= 8 deg at every tau. Label: offline model check, not SITL.

    /usr/bin/python3 app/x500/check_excite_hi.py
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "sitl"))
import px4cl_model as M  # noqa: E402
import references as REF  # noqa: E402

STOCK = {"Kp_xy": 0.95, "Kv_xy": 1.8, "Kd_xy": 0.2, "Kp_z": 1.0, "Kv_z": 4.0, "Kd_z": 0.0}
TAUS = (0.08, 0.15, 0.25, 0.40)
RULE = {"fence_margin_m": 0.5, "tilt_deg": 8.0}


def excitation(seed: int):
    import arena_node as A                       # needs no ROS at import (rclpy is imported inside run())
    dur = A.EXCH_STEP_S + A.EXC_SINE_S
    tt, vv, pp = A.excite_table(seed, dur, [0.0, 0.0, 1.5], dt=0.01, fn=A.excite_hi_v)
    return tt, vv, pp, dur


def check(seed: int, tau: float) -> dict:
    tt, vv, pp, dur = excitation(seed)
    P = M.Params(tau_xy=tau, tau_z=0.05, **STOCK)
    x0 = np.r_[pp[0], np.zeros(6), pp[0]]
    ts, xs = M.simulate(x0, tt, vv, dur, P, h=0.01, p_sp=pp)
    a = np.hypot(xs[:, 6], xs[:, 7])
    v = np.hypot(xs[:, 3], xs[:, 4])
    fence = min(REF.fence_margin(p) for p in xs[::5, 0:3])
    import arena_node as A
    steps = ts <= tt[0] + A.EXCH_STEP_S
    tilt = np.degrees(np.arctan(a / 9.81))
    return {"seed": seed, "tau_xy": tau, "duration_s": dur, "max_tilt_deg": float(tilt.max()), "max_tilt_pulses_deg": float(tilt[steps].max()),
            "max_tilt_sine_deg": float(tilt[~steps].max()),
            "min_fence_margin_m": float(fence), "max_v_xy_m_s": float(v.max()),
            "max_v_sp_xy_m_s": float(np.hypot(vv[:, 0], vv[:, 1]).max()),
            "time_v_xy_above_0p8_s": float(np.sum(v > 0.8) * 0.01), "z_range_m": [float(xs[:, 2].min()),
                                                                                 float(xs[:, 2].max())]}


def main() -> int:
    rows = [check(s, t) for s in (201, 202, 203, 204) for t in TAUS]
    ok = all(r["min_fence_margin_m"] >= RULE["fence_margin_m"] and r["max_tilt_deg"] <= RULE["tilt_deg"] for r in rows)
    for r in rows:
        print(f"seed {r['seed']} tau {r['tau_xy']:.2f}: tilt {r['max_tilt_deg']:.1f} deg (pulses {r['max_tilt_pulses_deg']:.1f}, sine {r['max_tilt_sine_deg']:.1f}), fence {r['min_fence_margin_m']:.2f} m, "
              f"v_xy max {r['max_v_xy_m_s']:.2f} (sp {r['max_v_sp_xy_m_s']:.2f}), >0.8 m/s for {r['time_v_xy_above_0p8_s']:.1f} s, "
              f"z {r['z_range_m'][0]:.2f}-{r['z_range_m'][1]:.2f}, active {r['duration_s']:.1f} s")
    print("PASS" if ok else "FAIL", RULE)
    (HERE / "check_excite_hi.json").write_text(json.dumps({"rule": RULE, "pass": ok, "rows": rows}, indent=1))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
