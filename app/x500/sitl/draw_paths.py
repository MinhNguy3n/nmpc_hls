"""Draw the reference and the flown path in an open Gazebo GUI (visualisation only; for screen recordings).

Runs inside the GUI container (`GUI=1 GPU=1 NAME=nmpc-gzgui MEM=3g app/x500/docker/run_px4.sh shell`, then
`docker exec -it nmpc-gzgui bash` for a second shell), with `gz sim -g` already open. Uses only the `gz` CLI
(the image has no Python gz bindings): `gz service -s /marker` to draw, `gz topic -e` on the ground-truth odometry.

  green line   the reference (references.py, the arena frame = Gazebo's world frame), drawn once
  red line     the drone's ground-truth path (Gazebo), extended as it flies
  yellow ball  the reference point at the current time: starts when the run's arena.log reports "phase active"
               (sim time taken from the odometry stamp at that moment: approximate, to within one log line)

    python3 ~/nmpc_hls/app/x500/sitl/draw_paths.py --ref R1      # start it before or during the run; Ctrl-C ends
Re-running it clears the old drawings first. Commands nothing; reads Gazebo and the log folder only.
"""

from __future__ import annotations

import argparse
import glob
import os
from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import references as REF  # noqa: E402

NS = "x500paths"
GZ = shutil.which("gz") or "/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz"


def colour(r: float, g: float, b: float) -> str:
    c = f"{{r: {r} g: {g} b: {b} a: 1}}"
    return f"material: {{ambient: {c} diffuse: {c} emissive: {c}}}"


def marker_text(mid: int, kind: str, pts=None, rgb=(1, 1, 1), pose=None, size=0.1) -> str:
    s = f'ns: "{NS}" id: {mid} action: ADD_MODIFY type: {kind} visibility: GUI {colour(*rgb)}'
    if pose is not None:
        s += f" pose: {{position: {{x: {pose[0]:.4f} y: {pose[1]:.4f} z: {pose[2]:.4f}}}}}"
        s += f" scale: {{x: {size} y: {size} z: {size}}}"
    for p in pts if pts is not None else []:
        s += f" point: {{x: {p[0]:.4f} y: {p[1]:.4f} z: {p[2]:.4f}}}"
    return s


def send(req: str) -> bool:
    r = subprocess.run([GZ, "service", "-s", "/marker", "--reqtype", "gz.msgs.Marker", "--reptype", "gz.msgs.Empty",
                        "--timeout", "2000", "--req", req], capture_output=True, text=True)
    return r.returncode == 0 and "timed out" not in (r.stdout + r.stderr).lower()


class OdomReader(threading.Thread):
    """Parses `gz topic -e` text output (proto3: zero fields are omitted, so blocks reset to 0 when opened)."""

    def __init__(self, topic: str):
        super().__init__(daemon=True)
        self.proc = subprocess.Popen([GZ, "topic", "-e", "-t", topic], stdout=subprocess.PIPE, text=True, bufsize=1)
        self.lock = threading.Lock()
        self.latest = None                       # (t_sim, x, y, z)

    def run(self):
        path, stamp, pos = [], [0, 0], [0.0, 0.0, 0.0]
        for line in self.proc.stdout:
            line = line.strip()
            if line.endswith("{"):
                path.append(line[:-1].strip())
                if path == ["header", "stamp"]:
                    stamp = [0, 0]
                elif path == ["pose", "position"]:
                    pos = [0.0, 0.0, 0.0]
            elif line == "}":
                if path == ["pose", "position"]:
                    with self.lock:
                        self.latest = (stamp[0] + stamp[1] * 1e-9, *pos)
                if path:
                    path.pop()
            elif ":" in line:
                k, v = (x.strip() for x in line.split(":", 1))
                if path == ["header", "stamp"] and k in ("sec", "nsec"):
                    stamp[0 if k == "sec" else 1] = int(v)
                elif path == ["pose", "position"] and k in ("x", "y", "z"):
                    pos["xyz".index(k)] = float(v)


def active_seen(logs: str, t_start: float) -> bool:
    """True once the newest run folder created after this script started has 'phase active' in its arena.log."""
    runs = [d for d in glob.glob(os.path.join(logs, "*_*")) if os.path.getmtime(d) >= t_start - 5]
    for d in sorted(runs, key=os.path.getmtime, reverse=True)[:1]:
        f = os.path.join(d, "arena.log")
        if os.path.exists(f):
            with open(f, errors="replace") as fh:
                return "phase active" in fh.read()
    return False


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ref", choices=REF.NAMES, default="R1")
    ap.add_argument("--model", default="x500_sniff_mocap_0")
    ap.add_argument("--logs", default=os.path.expanduser("~/logs/x500_sitl"))
    ap.add_argument("--spacing", type=float, default=0.03, help="min distance between path points (m)")
    ap.add_argument("--no-ref-ball", action="store_true")
    a = ap.parse_args(argv)
    t_start = time.time()

    if not send(f'ns: "{NS}" action: DELETE_ALL'):
        raise SystemExit("no /marker service: is `gz sim -g` open in this container?")
    ref = np.array([REF.ref_at(a.ref, t).p for t in np.linspace(0.0, REF.DURATION, 400)])
    send(marker_text(1, "LINE_STRIP", ref, (0.0, 0.8, 0.0)))
    print(f"reference {a.ref} drawn (green); waiting for /model/{a.model}/odometry_gt ...", flush=True)

    rd = OdomReader(f"/model/{a.model}/odometry_gt")
    rd.start()
    path, t_active, sent_n = [], None, 0
    try:
        while True:
            time.sleep(0.25)
            with rd.lock:
                cur = rd.latest
            if cur is None:
                continue
            t_sim, p = cur[0], np.array(cur[1:])
            if not path or np.linalg.norm(p - path[-1]) >= a.spacing:
                path.append(p)
            if len(path) >= 2 and len(path) != sent_n:
                send(marker_text(2, "LINE_STRIP", path, (0.9, 0.0, 0.0)))
                sent_n = len(path)
            if not a.no_ref_ball:
                if t_active is None and active_seen(a.logs, t_start):
                    t_active = t_sim
                    print(f"phase active at sim t = {t_sim:.2f} s: reference ball started", flush=True)
                if t_active is not None:
                    q = REF.ref_at(a.ref, min(t_sim - t_active, REF.DURATION)).p
                    send(marker_text(3, "SPHERE", pose=q, rgb=(1.0, 0.85, 0.0), size=0.12))
    except KeyboardInterrupt:
        pass
    finally:
        rd.proc.terminate()
    print(f"stopped; {len(path)} path points drawn (the drawings stay until the GUI closes or this is re-run)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
