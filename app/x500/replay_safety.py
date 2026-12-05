"""Offline replay of logged runs through the layer-2 safety trip (2026-11-24 supervisor decision, checks 1-2).
Uses PX4's estimate (the bridge state the supervisor saw), over the phases the trip applies to (hover_start, active).
    /usr/bin/python3 app/x500/replay_safety.py RUN_DIR [...]
"""
from __future__ import annotations
import json, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import references as REF  # noqa: E402
import supervisor as SV  # noqa: E402


def replay(run: Path) -> dict:
    info = json.loads((run / "arena.json").read_text())
    od = np.load(run / "odom.npz")["a"]
    ev = {e["event"]: e["t_sim"] for e in info["events"]}
    t_hs = ev.get("phase hover_start")
    t_end = min([info["active_t0"] + info["active_s"]] + [e["t_sim"] for e in info["events"] if e["event"].startswith("supervisor")])
    w = (od[:, 0] >= t_hs) & (od[:, 0] <= t_end) & (od[:, 4] > 0.5)
    first, min_m, face_min = None, np.inf, None
    for r in od[w]:
        x = r[5:17]
        sm = SV.safety_margins(x)
        f = min(sm, key=sm.get)
        if sm[f] < min_m:
            min_m, face_min = sm[f], f
        if first is None and sm[f] <= 0:
            ax, sg, xnet = SV.NETS[f]
            kb = SV.K_B_Z if ax == 2 else SV.K_B_XY
            v_out = max(sg * x[6 + ax], 0.0)
            stop = sg * x[ax] + kb * v_out
            first = {"t": float(r[0]), "t_rel_active": float(r[0] - info["active_t0"]), "face": f,
                     "pos": x[0:3].round(3).tolist(), "v_out": round(v_out, 3), "predicted_stop_along_normal": round(stop, 3),
                     "net_minus_radius": xnet - SV.R_DRONE, "room_left_m": round(xnet - SV.R_DRONE - stop, 3)}
    actual = info["supervisor"]["reasons"][0] if info["supervisor"]["reasons"] else None
    return {"run": run.name, "min_safety_margin_m": round(float(min_m), 4), "at_face": face_min,
            "would_trip": first is not None, "first_trip": first, "actual_end": actual}


if __name__ == "__main__":
    for a in sys.argv[1:]:
        print(json.dumps(replay(Path(a))))
