"""Live monitor of an arena run: the drone's Gazebo ground-truth path against the reference in three views, and the
x, y, z errors over time (visualisation only; commands nothing, reads Gazebo and the log folder).

Live, inside the GUI container (it has the gz CLI, matplotlib and an X display; the host's gz is Fortress and cannot
talk to the container's Harmonic). Start it before the run; it follows the first run folder created after it starts:

    python3 ~/nmpc_hls/app/x500/sitl/monitor_paths.py --ref R1 --model x500_est_mocap_0

Replay of a logged run (no Gazebo needed; host: /usr/bin/python3 -s ..., or in the container):

    python3 app/x500/sitl/monitor_paths.py --replay ~/nmpc_sim/logs/x500_sitl/e2_est_b1_R1_seed1_20261202_214824

Window: top view (x-y, looking down), front view (x-z, looking north), side view (y-z, looking west) with the arena
nets, the geofence, the reference (dashed), the path (grey before and after the active phase, blue during it), the
drone (filled dot) and the reference point at the same time (ring); below, the errors drone - reference in x, y, z
and the 3-D distance (mm) against the time in the active phase, with the running RMS.

Reference timing (live): the active phase starts when arena.log prints "phase active". That line's stamp is wall
time, so the sim time of the start is the latest sim time minus the wall time since the stamp times the measured
real-time factor (from the odometry stream). Expect a few ms of error. Replay uses arena.json's active_t0 (exact).
When the run ends (arena.log "done:", or the replay's end) or the window is closed, a PNG and a CSV are written to
--out (default <logs>/monitor/).
"""

from __future__ import annotations

import argparse
import collections
import glob
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import threading
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import references as REF  # noqa: E402

GZ = shutil.which("gz") or "/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz"
STAMP = re.compile(r"\[(?:INFO|WARN|ERROR)\] \[(\d+\.\d+)\] \[[^\]]*\]: (.*)")
DT_KEEP = 0.0195                   # one sample per 20 ms of sim time (gz publishes every 4 ms; 0.02 exactly made
                                   # the spacing irregular through float rounding and shifted the RMS by ~1.4 mm)
HOLD_S = 3.0                       # arena_node: hold_end after the active phase


# ------------------------------------------------------------------ inputs

class OdomParser:
    """`gz topic -e` text of gz.msgs.Odometry -> (t_sim, x, y, z) at the end of each pose.position block (proto3
    omits zero fields, so each block resets to 0 when it opens). Same grammar as draw_paths.OdomReader."""

    def __init__(self):
        self.path, self.stamp, self.pos = [], [0, 0], [0.0, 0.0, 0.0]

    def feed(self, line: str):
        line = line.strip()
        if line.endswith("{"):
            self.path.append(line[:-1].strip())
            if self.path == ["header", "stamp"]:
                self.stamp = [0, 0]
            elif self.path == ["pose", "position"]:
                self.pos = [0.0, 0.0, 0.0]
        elif line == "}":
            done = self.path == ["pose", "position"]
            if self.path:
                self.path.pop()
            if done:
                return (self.stamp[0] + self.stamp[1] * 1e-9, *self.pos)
        elif ":" in line:
            k, v = (x.strip() for x in line.split(":", 1))
            if self.path == ["header", "stamp"] and k in ("sec", "nsec"):
                self.stamp[0 if k == "sec" else 1] = int(v)
            elif self.path == ["pose", "position"] and k in ("x", "y", "z"):
                self.pos["xyz".index(k)] = float(v)
        return None


class LiveSource(threading.Thread):
    """Ground truth from `gz topic -e`; each sample is stamped with the wall time it arrived."""

    def __init__(self, topic: str):
        super().__init__(daemon=True)
        self.proc = subprocess.Popen([GZ, "topic", "-e", "-t", topic], stdout=subprocess.PIPE, text=True, bufsize=1)
        self.q = collections.deque()
        self.lock = threading.Lock()

    def run(self):
        p = OdomParser()
        for line in self.proc.stdout:
            s = p.feed(line)
            if s is not None:
                with self.lock:
                    self.q.append((time.time(), *s))

    def drain(self) -> list:
        with self.lock:
            out = list(self.q)
            self.q.clear()
        return out

    def stop(self):
        self.proc.terminate()


def find_run(logs: str, t_start: float) -> str | None:
    """The newest run folder created after this monitor started (5 s grace)."""
    runs = [d for d in glob.glob(os.path.join(logs, "*_*")) if os.path.isdir(d) and os.path.getmtime(d) >= t_start - 5]
    return max(runs, key=os.path.getmtime) if runs else None


def log_events(run: str) -> dict:
    """arena.log events -> {"active": wall stamp, "done": wall stamp, "outcome": text}, whichever have appeared."""
    out = {}
    f = os.path.join(run, "arena.log")
    if not os.path.exists(f):
        return out
    with open(f, errors="replace") as fh:
        for line in fh:
            m = STAMP.search(line)
            if not m:
                continue
            ts, msg = float(m.group(1)), m.group(2).strip()
            if msg == "phase active":
                out["active"] = ts
            elif msg.startswith("done:"):
                out["done"], out["outcome"] = ts, msg
    return out


def rtf_estimate(hist: collections.deque) -> float | None:
    """Sim seconds per wall second over the recent (wall, t_sim) history (least squares slope)."""
    if len(hist) < 20:
        return None
    a = np.array(hist)
    if a[-1, 0] - a[0, 0] < 1.0:
        return None
    return float(np.polyfit(a[:, 0], a[:, 1], 1)[0])


# ------------------------------------------------------------------ state

class Track:
    def __init__(self, ref: str, yaw_mode: str = "tangent"):
        self.ref, self.yaw_mode = ref, yaw_mode
        self.t, self.p = [], []
        self.t_active = None                       # sim time of the active-phase start

    def add(self, t_sim: float, p) -> bool:
        if self.t and t_sim < self.t[-1] - 1.0:    # sim time went back: a new simulation, start over
            self.t, self.p, self.t_active = [], [], None
        if self.t and t_sim - self.t[-1] < DT_KEEP:
            return False
        self.t.append(t_sim)
        self.p.append(np.asarray(p, float))
        return True

    def arrays(self):
        return np.array(self.t), np.array(self.p).reshape(-1, 3)

    def errors(self):
        """(t in the active phase, e = p - ref (n, 3)) over the active phase and the end hold."""
        t, p = self.arrays()
        if self.t_active is None or not len(t):
            return np.zeros(0), np.zeros((0, 3))
        ta = t - self.t_active
        w = (ta >= 0) & (ta <= REF.DURATION + HOLD_S)
        r = np.array([REF.ref_at(self.ref, x, self.yaw_mode).p for x in ta[w]]).reshape(-1, 3)
        return ta[w], p[w] - r


# ------------------------------------------------------------------ figure

INK, INK2, MUTED, SURFACE, GRID = "#0b0b0b", "#52514e", "#8a8984", "#fcfcfb", "#e6e5e0"
BLUE, ORANGE, AQUA, YELLOW = "#2a78d6", "#eb6834", "#1baf7a", "#eda100"
PRE = "#b9b8b2"


class Monitor:
    VIEWS = (("top view (looking down)", 0, 1, "x east (m)", "y north (m)"),
             ("front view (looking north)", 0, 2, "x east (m)", "z up (m)"),
             ("side view (looking west)", 1, 2, "y north (m)", "z up (m)"))

    def __init__(self, track: Track, title: str):
        import matplotlib.pyplot as plt
        self.plt, self.track = plt, track
        plt.rcParams.update({"font.size": 9, "axes.edgecolor": MUTED, "axes.labelcolor": INK2, "xtick.color": INK2,
                             "ytick.color": INK2, "axes.titlecolor": INK, "figure.facecolor": SURFACE,
                             "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE})
        self.fig = plt.figure(figsize=(14, 8.2))
        gs = self.fig.add_gridspec(2, 3, height_ratios=[1.15, 1], hspace=0.28, wspace=0.25, top=0.88)
        self.axv = [self.fig.add_subplot(gs[0, i]) for i in range(3)]
        self.axe = self.fig.add_subplot(gs[1, :])
        tr = np.linspace(0, REF.DURATION, 1200)
        rp = np.array([REF.ref_at(track.ref, x, track.yaw_mode).p for x in tr])
        lim = {0: REF.ARENA["x"], 1: REF.ARENA["y"], 2: (0.0, max(3.0, rp[:, 2].max() + 0.5))}
        fen = {0: REF.FENCE["x"], 1: REF.FENCE["y"]}
        self.art = []
        for ax, (name, i, j, xl, yl) in zip(self.axv, self.VIEWS):
            ax.add_patch(plt.Rectangle((lim[i][0], lim[j][0]), lim[i][1] - lim[i][0], lim[j][1] - lim[j][0],
                                       fill=False, ec=MUTED, lw=1.4))
            if j in fen:
                ax.add_patch(plt.Rectangle((fen[i][0], fen[j][0]), fen[i][1] - fen[i][0], fen[j][1] - fen[j][0],
                                           fill=False, ec=MUTED, lw=0.9, ls=(0, (4, 3))))
            ax.plot(rp[:, i], rp[:, j], color=INK, lw=1.1, ls=(0, (2, 2)), label="reference")
            pre, = ax.plot([], [], color=PRE, lw=1.4, label="path outside the active phase")
            act, = ax.plot([], [], color=BLUE, lw=1.8, label="path, active phase")
            ref_pt, = ax.plot([], [], "o", ms=9, mfc="none", mec=ORANGE, mew=2, label="reference now")
            drone, = ax.plot([], [], "o", ms=6, color=BLUE, mec=INK, mew=0.6, label="drone now")
            self.art.append((i, j, pre, act, ref_pt, drone))
            pad = 0.25
            ax.set_xlim(lim[i][0] - pad, lim[i][1] + pad)
            ax.set_ylim(lim[j][0] - pad, lim[j][1] + pad)
            if j != 2:
                ax.set_aspect("equal")
            ax.set_xlabel(xl)
            ax.set_ylabel(yl)
            ax.set_title(name, fontsize=10, loc="left")
            ax.grid(color=GRID, lw=0.6)
        h, l = self.axv[0].get_legend_handles_labels()
        self.fig.legend(h, l, loc="upper center", bbox_to_anchor=(0.5, 0.965), fontsize=8, frameon=False, ncol=5)
        self.el = {k: self.axe.plot([], [], color=c, lw=1.6, label=f"e{k} = {k} - {k}_ref")[0]
                   for k, c in zip("xyz", (BLUE, ORANGE, AQUA))}
        self.el["3d"], = self.axe.plot([], [], color=MUTED, lw=1.0, ls=(0, (3, 2)), label="3-D distance")
        self.axe.axhline(0, color=MUTED, lw=0.8)
        self.axe.axvline(REF.DURATION, color=MUTED, lw=0.8, ls=":")
        self.axe.text(REF.DURATION, 0.02, " reference stops", color=INK2, fontsize=7.5, va="bottom",
                      transform=self.axe.get_xaxis_transform())
        self.axe.set_xlim(0, REF.DURATION + HOLD_S)
        self.axe.set_ylim(-100, 100)
        self.axe.set_xlabel("time in the active phase (s)")
        self.axe.set_ylabel("error (mm)")
        self.axe.set_title("drone minus reference (Gazebo ground truth)", fontsize=10, loc="left")
        self.axe.legend(loc="upper right", fontsize=8, frameon=False, ncol=4)
        self.axe.grid(color=GRID, lw=0.6)
        self.stats = self.axe.text(0.005, 0.97, "waiting for the active phase ...", transform=self.axe.transAxes,
                                   va="top", fontsize=8.5, family="monospace", color=INK)
        for ax in (*self.axv, self.axe):
            for sp in ("top", "right"):
                ax.spines[sp].set_visible(False)
        self.title = self.fig.suptitle(title, fontsize=9, color=INK2, x=0.01, ha="left")
        self.closed = False
        self.fig.canvas.mpl_connect("close_event", lambda e: setattr(self, "closed", True))

    def update(self, status: str = ""):
        tr = self.track
        t, p = tr.arrays()
        if not len(t):
            return
        ta = t - tr.t_active if tr.t_active is not None else np.full(len(t), -1.0)
        act = (ta >= 0) & (ta <= REF.DURATION)
        tnow = ta[-1]
        q = REF.ref_at(tr.ref, min(max(tnow, 0.0), REF.DURATION), tr.yaw_mode).p if tr.t_active is not None else None
        for i, j, pre, line, ref_pt, drone in self.art:
            pre.set_data(np.where(act, np.nan, p[:, i]), np.where(act, np.nan, p[:, j]))
            line.set_data(np.where(act, p[:, i], np.nan), np.where(act, p[:, j], np.nan))
            drone.set_data([p[-1, i]], [p[-1, j]])
            ref_pt.set_data(([q[i]], [q[j]]) if q is not None else ([], []))
        te, e = tr.errors()
        if len(te):
            mm = 1e3 * e
            for k, n in enumerate("xyz"):
                self.el[n].set_data(te, mm[:, k])
            d3 = np.linalg.norm(mm, axis=1)
            self.el["3d"].set_data(te, d3)
            top = max(100.0, float(np.abs(mm).max()) * 1.1, float(d3.max()) * 1.1)
            self.axe.set_ylim(-top, top)
            w = te <= REF.DURATION
            rms = np.sqrt(np.mean(mm[w] ** 2, axis=0)) if w.any() else np.full(3, np.nan)
            rms3 = float(np.sqrt(np.mean(d3[w] ** 2))) if w.any() else float("nan")
            self.stats.set_text(f"t = {te[-1]:5.1f} s   now: ex {mm[-1, 0]:+6.0f}  ey {mm[-1, 1]:+6.0f}  "
                                f"ez {mm[-1, 2]:+6.0f}  |e| {d3[-1]:5.0f} mm\n"
                                f"RMS over the active phase so far: x {rms[0]:4.0f}  y {rms[1]:4.0f}  z {rms[2]:4.0f}  "
                                f"3-D {rms3:4.0f} mm" + (f"\n{status}" if status else ""))
        elif status:
            self.stats.set_text(status)

    def save(self, out: Path, stem: str) -> Path:
        out.mkdir(parents=True, exist_ok=True)
        png = out / f"{stem}.png"
        self.fig.savefig(png, dpi=130, bbox_inches="tight")
        t, p = self.track.arrays()
        ta = t - self.track.t_active if self.track.t_active is not None else np.full(len(t), np.nan)
        with open(out / f"{stem}.csv", "w") as f:
            f.write(f"# monitor_paths.py, ref {self.track.ref}; Gazebo ground truth; reference at t_active\n"
                    "t_sim_s,t_active_s,x_m,y_m,z_m,ref_x_m,ref_y_m,ref_z_m,ex_m,ey_m,ez_m\n")
            for a, b, x in zip(t, ta, p):
                r = REF.ref_at(self.track.ref, b, self.track.yaw_mode).p if np.isfinite(b) and \
                    0 <= b <= REF.DURATION + HOLD_S else np.full(3, np.nan)
                f.write(f"{a:.3f},{b:.3f},{x[0]:.4f},{x[1]:.4f},{x[2]:.4f},{r[0]:.4f},{r[1]:.4f},{r[2]:.4f},"
                        f"{x[0] - r[0]:.4f},{x[1] - r[1]:.4f},{x[2] - r[2]:.4f}\n")
        return png


# ------------------------------------------------------------------ main loops

def run_live(a) -> int:
    t_start = time.time()
    track = Track(a.ref, a.yaw_mode)
    topic = f"/model/{a.model}/odometry_gt"
    mon = Monitor(track, f"LIVE  {a.model}  ref {a.ref}  (Gazebo ground truth from {topic})")
    src = LiveSource(topic)
    src.start()
    print(f"monitoring {topic}; start the arena run now (Ctrl-C or close the window to stop)", flush=True)
    hist = collections.deque(maxlen=400)
    run, ev, done_wall, saved = None, {}, None, None
    try:
        while not mon.closed:
            for wall, ts, x, y, z in src.drain():
                hist.append((wall, ts))
                track.add(ts, (x, y, z))
            run = run or find_run(a.logs, t_start)
            status = f"run folder: {os.path.basename(run)}" if run else "waiting for a new run folder ..."
            if run:
                ev = log_events(run)
                rtf = rtf_estimate(hist)
                if track.t_active is None and "active" in ev and rtf and hist:
                    wall_last, ts_last = hist[-1]
                    track.t_active = ts_last - (wall_last - ev["active"]) * rtf
                    print(f"active phase from sim t = {track.t_active:.3f} s (RTF {rtf:.3f})", flush=True)
                if "done" in ev and done_wall is None:
                    done_wall = time.time()
                    print(ev["outcome"], flush=True)
                if rtf:
                    status += f"   RTF {rtf:.2f}"
                if "outcome" in ev:
                    status += f"   {ev['outcome']}"
            mon.update(status)
            mon.plt.pause(1.0 / a.fps)
            if done_wall is not None and saved is None and time.time() - done_wall > 2.0:
                saved = mon.save(Path(a.out), os.path.basename(run))
                print(f"saved {saved} (and .csv); the window stays open until closed", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        src.stop()
    if saved is None and track.t:
        stem = os.path.basename(run) if run else time.strftime("live_%Y%m%d_%H%M%S")
        print(f"saved {mon.save(Path(a.out), stem)} (and .csv)")
    return 0


def run_replay(a) -> int:
    run = Path(a.replay)
    info = json.loads((run / "arena.json").read_text())
    gt = np.load(run / "gt.npz")["a"]
    track = Track(info["ref"], info.get("yaw_mode", "tangent"))
    mon = Monitor(track, f"REPLAY  {run.name}  ref {info['ref']}  (Gazebo ground truth from gt.npz)")
    i0 = int(np.searchsorted(gt[:, 0], info["active_t0"] - a.lead_in))
    i1 = int(np.searchsorted(gt[:, 0], info["active_t0"] + REF.DURATION + HOLD_S + a.lead_out))
    gt = gt[i0:i1]
    track.t_active = info["active_t0"]
    wall0, t0 = time.time(), gt[0, 0]
    k, step = 0, 1.0 / a.fps
    while k < len(gt) and not mon.closed:
        t_target = gt[0, 0] + (time.time() - wall0) * a.speed if a.speed > 0 else gt[k, 0] + step * 4
        while k < len(gt) and gt[k, 0] <= t_target:
            track.add(gt[k, 0], gt[k, 1:4])
            k += 1
        if a.speed > 0:
            mon.update(f"replay x{a.speed:g}, sim t {gt[min(k, len(gt) - 1), 0] - t0:.1f} s")
            mon.plt.pause(step)
    mon.update(f"replay of {run.name}: {(info.get('result') or {}).get('outcome')}")
    png = mon.save(Path(a.out), f"replay_{run.name}")
    print(f"saved {png} (and .csv)")
    if a.speed > 0 and not mon.closed:
        mon.plt.show()
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ref", choices=REF.NAMES, default="R1")
    ap.add_argument("--yaw-mode", default="tangent", choices=("tangent", "constant"))
    ap.add_argument("--model", default="x500_est_mocap_0", help="Gazebo model name (the arena spawns <MODEL>_0)")
    ap.add_argument("--logs", default=os.path.expanduser("~/logs/x500_sitl"), help="run folders (container path)")
    ap.add_argument("--out", default=None, help="PNG/CSV folder (default <logs>/monitor)")
    ap.add_argument("--fps", type=float, default=8.0, help="window refresh rate")
    ap.add_argument("--replay", default=None, help="a logged arena run folder instead of the live simulation")
    ap.add_argument("--speed", type=float, default=2.0, help="replay: sim seconds per wall second (0 = no window)")
    ap.add_argument("--lead-in", type=float, default=6.0, help="replay: sim seconds before the active phase")
    ap.add_argument("--lead-out", type=float, default=0.0, help="replay: sim seconds after the end hold")
    a = ap.parse_args(argv)
    if a.out is None:
        a.out = os.path.join(os.path.dirname(a.replay.rstrip("/")) if a.replay else a.logs, "monitor")
    if a.replay and a.speed == 0:
        import matplotlib
        matplotlib.use("Agg")
    return run_replay(a) if a.replay else run_live(a)


if __name__ == "__main__":
    raise SystemExit(main())
