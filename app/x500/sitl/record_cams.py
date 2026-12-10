#!/usr/bin/env python3
"""Camera recording of an arena run (visualisation only; label: SITL / HIL in SITL, a recording, not an evaluation).
Runs INSIDE the SITL container during the session (arena_session.sh with RECORD_CAMS=1), with the gz server started
with --headless-rendering on the GPU (run_px4.sh GPU=1). Uses only the gz CLI.

  - the reference, drawn beforehand: a static, visual-only model of green beads along references.py's path (R1/R2),
    spawned before takeoff (it has no collision: the drone flies through it)
  - cameras: static models, each with one camera sensor (sim-time update rate) that saves its frames as PNG files into
    OUT/cams/<view>/; each frame's sim time is recorded from the sensor's camera_info stamps (OUT/cams/<view>_stamps.txt)
  - OUT/cams/cams.json: every camera's pose (eye, look-at, roll/pitch/yaw), field of view and image size, so that
    render_run_video.py can project the logged paths into each frame
Ends on SIGINT/SIGTERM (the session's end). Commands nothing; touches the world only by spawning these static models.

    python3 record_cams.py --ref R1 --out OUT [--views top,oblique,side,close] [--rate 20] [--size 960x540]
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import references as REF  # noqa: E402

GZ = shutil.which("gz") or "/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz"
WORLD = "arena_7x8"

# eye, look-at (arena ENU = Gazebo world frame), horizontal field of view (rad)
VIEWS = {
    "top": ((0.0, -0.01, 10.5), (0.0, 0.0, 0.0), 1.05),
    "oblique": ((-4.6, -5.8, 4.3), (0.2, 0.3, 1.2), 0.95),
    "side": ((9.0, 0.0, 2.2), (0.0, 0.0, 1.6), 0.95),
    "close": ((4.2, -3.2, 2.4), (1.4, -0.4, 1.6), 1.1),
}


def look_at(eye, target) -> tuple[float, float, float]:
    """roll, pitch, yaw of a Gazebo camera (looks along its +x) at eye looking at target (roll 0)."""
    dx, dy, dz = (t - e for t, e in zip(target, eye))
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))
    return 0.0, pitch, yaw


def gz_create(sdf: str) -> bool:
    req = 'sdf: "' + sdf.replace("\\", "\\\\").replace('"', '\\"') + '"'
    r = subprocess.run([GZ, "service", "-s", f"/world/{WORLD}/create", "--reqtype", "gz.msgs.EntityFactory",
                        "--reptype", "gz.msgs.Boolean", "--timeout", "8000", "--req", req],
                       capture_output=True, text=True)
    return "data: true" in r.stdout


def bead_sdf(ref: str, step_s: float = 0.25, radius: float = 0.022) -> str:
    """The reference path as green visual-only spheres (one model, one link, many visuals)."""
    vis = []
    n = int(REF.DURATION / step_s) + 1
    for i in range(n):
        p = REF.ref_at(ref, i * step_s).p
        vis.append(f"<visual name='b{i}'><pose>{p[0]:.4f} {p[1]:.4f} {p[2]:.4f} 0 0 0</pose><geometry><sphere>"
                   f"<radius>{radius}</radius></sphere></geometry><material><ambient>0.1 0.8 0.1 1</ambient>"
                   f"<diffuse>0.1 0.8 0.1 1</diffuse><emissive>0.05 0.5 0.05 1</emissive></material>"
                   f"<cast_shadows>false</cast_shadows></visual>")
    return (f"<sdf version='1.9'><model name='rec_reference_{ref}'><static>true</static><link name='l'>"
            + "".join(vis) + "</link></model></sdf>")


def camera_sdf(name: str, eye, rpy, hfov: float, w: int, h: int, rate: float, save: Path) -> str:
    return (f"<sdf version='1.9'><model name='rec_cam_{name}'><static>true</static>"
            f"<pose>{eye[0]} {eye[1]} {eye[2]} {rpy[0]} {rpy[1]} {rpy[2]}</pose><link name='l'>"
            f"<sensor name='cam_{name}' type='camera'><always_on>1</always_on><update_rate>{rate}</update_rate>"
            f"<topic>/rec/{name}/image</topic><camera><horizontal_fov>{hfov}</horizontal_fov>"
            f"<image><width>{w}</width><height>{h}</height><format>R8G8B8</format></image>"
            f"<clip><near>0.1</near><far>80</far></clip><save enabled='true'><path>{save}</path></save>"
            f"</camera></sensor></link></model></sdf>")


def stamps(name: str, path: Path, stop: threading.Event) -> None:
    """The sim time of each frame, from the camera's camera_info stamps (one line per frame: sec)."""
    p = subprocess.Popen([GZ, "topic", "-e", "-t", f"/rec/{name}/camera_info", "--json-output"],
                         stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    with path.open("w") as f:
        while not stop.is_set():
            ln = p.stdout.readline()
            if not ln:
                break
            try:
                st = json.loads(ln)["header"]["stamp"]
                f.write(f"{int(st.get('sec', 0)) + int(st.get('nsec', 0)) * 1e-9:.6f}\n")
                f.flush()
            except (ValueError, KeyError):
                pass
    p.terminate()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ref", default="R1", choices=REF.NAMES)
    ap.add_argument("--out", required=True)
    ap.add_argument("--views", default="top,oblique,side,close")
    ap.add_argument("--rate", type=float, default=20.0, help="frames per SIM second")
    ap.add_argument("--size", default="960x540")
    ap.add_argument("--no-beads", action="store_true")
    a = ap.parse_args(argv)
    out = Path(a.out) / "cams"
    out.mkdir(parents=True, exist_ok=True)
    w, h = (int(v) for v in a.size.split("x"))
    meta = {"label": "camera recording (visualisation only)", "ref": a.ref, "rate_hz_sim": a.rate, "width": w,
            "height": h, "world": WORLD, "views": {}, "beads": None}
    for _ in range(120):                                   # the world must exist
        r = subprocess.run([GZ, "service", "-i", "--service", f"/world/{WORLD}/create"], capture_output=True, text=True)
        if "Service providers" in r.stdout:
            break
        time.sleep(0.5)
    if not a.no_beads:
        meta["beads"] = {"ok": gz_create(bead_sdf(a.ref)), "step_s": 0.25, "radius_m": 0.022}
    stop = threading.Event()
    threads = []
    for name in a.views.split(","):
        eye, target, hfov = VIEWS[name]
        rpy = look_at(eye, target)
        d = out / name
        d.mkdir(exist_ok=True)
        t = threading.Thread(target=stamps, args=(name, out / f"{name}_stamps.txt", stop), daemon=True)
        t.start()
        threads.append(t)
        ok = gz_create(camera_sdf(name, eye, rpy, hfov, w, h, a.rate, d))
        meta["views"][name] = {"eye": eye, "target": target, "rpy": rpy, "hfov": hfov, "spawned": ok,
                               "frames_dir": str(d), "stamps": str(out / f"{name}_stamps.txt")}
        print(f"record_cams: {name} spawned {ok}", flush=True)
    (out / "cams.json").write_text(json.dumps(meta, indent=1))
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    try:
        while not stop.is_set():
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    stop.set()
    for name in meta["views"]:
        meta["views"][name]["frames"] = len(list((out / name).glob("*.png")))
    (out / "cams.json").write_text(json.dumps(meta, indent=1))
    print("record_cams: stopped;", {k: v.get("frames") for k, v in meta["views"].items()}, flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
