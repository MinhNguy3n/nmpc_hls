"""NMPC 2027 (plan Task 4) tilt check: from a run's PX4 ULog, the realised tilt setpoint (vehicle_attitude_setpoint q_d)
over the whole log, takeoff and landing included, and the tilt parameters as PX4 logged them. Pass: MPC_TILTMAX_AIR = 9,
MPC_TILTMAX_LND <= 9, SYS_VEHICLE_RESP < 0 (initial and every change) and max tilt setpoint <= 9 deg + 0.1.
Also reported (not part of the pass): the realised roll/pitch tilt (vehicle_attitude q) and its margin to the
supervisor's tilt stop, TILT_ENVELOPE_DEG = 10 (app/x500/supervisor.py:31): a stop is a failed run for decide().
Writes RUN/tilt_check.json. Needs pyulog (the SITL image has it); arena_session.sh runs it on every nmpc27* run.

    python3 tilt_check.py RUN_DIR
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

LIMIT_DEG, TOL_DEG = 9.0, 0.1
SUPERVISOR_TILT_DEG = 10.0


def tilt_deg(d, key):
    q = np.stack([d[f"{key}[{i}]"] for i in range(4)], axis=1)    # w x y z
    return np.degrees(np.arccos(np.clip(1.0 - 2.0 * (q[:, 1] ** 2 + q[:, 2] ** 2), -1.0, 1.0)))


def main() -> int:
    from pyulog import ULog

    run = Path(sys.argv[1])
    ulgs = sorted(run.glob("*.ulg"))
    if not ulgs:
        print(f"tilt_check: no .ulg in {run}")
        return 2
    u = ULog(str(ulgs[-1]), ["vehicle_attitude_setpoint", "vehicle_attitude"])
    d = u.get_dataset("vehicle_attitude_setpoint").data
    tilt = tilt_deg(d, "q_d")
    t = (d["timestamp"] - d["timestamp"][0]) * 1e-6
    da = u.get_dataset("vehicle_attitude").data
    tilt_real = tilt_deg(da, "q")
    j = int(np.argmax(tilt_real))
    params = {}
    for name in ("MPC_TILTMAX_AIR", "MPC_TILTMAX_LND", "SYS_VEHICLE_RESP"):
        vals = [u.initial_parameters.get(name)] + [v for (_, n, v) in u.changed_parameters if n == name]
        params[name] = {"initial": u.initial_parameters.get(name), "changes": vals[1:], "final": vals[-1]}
    ok_params = (params["MPC_TILTMAX_AIR"]["final"] == 9.0 and params["MPC_TILTMAX_LND"]["final"] <= 9.0
                 and all(v is not None and v < 0 for v in [params["SYS_VEHICLE_RESP"]["initial"]]
                         + params["SYS_VEHICLE_RESP"]["changes"]))
    i = int(np.argmax(tilt))
    res = {"ulg": ulgs[-1].name, "n": int(len(tilt)), "max_tilt_sp_deg": float(tilt[i]), "t_max_s": float(t[i]),
           "p99_tilt_sp_deg": float(np.percentile(tilt, 99)), "limit_deg": LIMIT_DEG, "tol_deg": TOL_DEG,
           "max_tilt_real_deg": float(tilt_real[j]), "t_max_real_s": float((da["timestamp"][j] - d["timestamp"][0]) * 1e-6),
           "p99_tilt_real_deg": float(np.percentile(tilt_real, 99)), "supervisor_tilt_deg": SUPERVISOR_TILT_DEG,
           "margin_to_supervisor_deg": float(SUPERVISOR_TILT_DEG - tilt_real[j]),
           "params": params, "params_ok": bool(ok_params),
           "pass": bool(ok_params and tilt[i] <= LIMIT_DEG + TOL_DEG)}
    (run / "tilt_check.json").write_text(json.dumps(res, indent=1, default=float))
    print(f"tilt_check: max tilt setpoint {tilt[i]:.2f} deg at t = {t[i]:.1f} s; realised max {tilt_real[j]:.2f} deg "
          f"(margin to the 10 deg stop {SUPERVISOR_TILT_DEG - tilt_real[j]:.2f}); params ok {ok_params}; "
          f"{'PASS' if res['pass'] else 'FAIL'}")
    return 0 if res["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
