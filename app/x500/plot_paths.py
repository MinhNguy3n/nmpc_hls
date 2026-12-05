"""Travelled path vs reference, from the Gazebo ground truth of S2/S3 runs (offline; never during a Gazebo run).
Label: SITL, mockup constants and tuning, float solver surrogate (board timing charged).

    /usr/bin/python3 app/x500/plot_paths.py [--out DIR]

Per reference (R1 circle, R2 helix): top view (x, y) with the arena nets, the geofence, the reference and each run's
truth path over the active window (a cross marks where the supervisor ended a failed run); the height over time; and
the 3-D error to the reference over time. Runs shown (seed 1 or the first tuning seed): B0, the NMPC with the frozen
lead (evaluation), and, for R1, the NMPC sweep at leads 8 and 20 Ts (both ended by the supervisor). Writes PNG files
and a CSV of every plotted path.
"""

from __future__ import annotations

import argparse
import glob
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import references as REF  # noqa: E402

LOGS = Path.home() / "nmpc_sim/logs/x500_sitl"
LABEL = "SITL, mockup sniff-drone constants and PX4 tuning, float solver surrogate (board timing charged)"
INK, INK2, MUTED, SURFACE, GRID = "#0b0b0b", "#52514e", "#8a8984", "#fcfcfb", "#e6e5e0"
SERIES = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100"]       # validated (light surface): blue, orange, aqua, yellow
STYLES = ["-", "-", "--", ":"]


def latest(pattern):
    c = sorted(p for p in glob.glob(str(LOGS / pattern)) if (Path(p) / "arena.json").exists())
    return Path(c[-1]) if c else None


def load_path(run: Path):
    info = json.loads((run / "arena.json").read_text())
    gt = np.load(run / "gt.npz")["a"]
    t0 = info["active_t0"]
    stops = [e["t_sim"] for e in info["events"] if e["event"].startswith("supervisor")]
    t_end = min([t0 + info["active_s"], *stops])
    w = (gt[:, 0] >= t0) & (gt[:, 0] <= t_end)
    t = gt[w, 0] - t0
    p = gt[w, 1:4]
    e = np.array([np.linalg.norm(pp - REF.ref_at(info["ref"], tt, info["yaw_mode"]).p) for tt, pp in zip(t, p)])
    failed = bool(stops)
    reason = info["supervisor"]["reasons"][0].split(" at ")[0] if failed else ""
    rmse = float(np.sqrt(np.mean(e ** 2)))
    return {"t": t, "p": p, "e": e, "failed": failed, "reason": reason, "rmse": rmse, "info": info}


def runs_for(ref: str, frozen_lead_steps: int):
    out = [("B0 (PX4 tracks the reference)", latest(f"s2_b0_{ref}_seed1_2*")),
           (f"NMPC setpoints, lead {frozen_lead_steps} Ts (frozen)", latest(f"s3_eval_{ref}_seed1_*"))]
    if ref == "R1":
        out += [("NMPC setpoints, lead 8 Ts (sweep)", latest("s3_tune_R1_seed101_lead08_*")),
                ("NMPC setpoints, lead 20 Ts (sweep)", latest("s3_tune_R1_seed101_lead20_*"))]
    return [(n, r) for n, r in out if r is not None]


def plot(ref: str, frozen: int, outdir: Path) -> Path:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "axes.edgecolor": MUTED, "axes.labelcolor": INK2, "xtick.color": INK2,
                         "ytick.color": INK2, "axes.titlecolor": INK, "figure.facecolor": SURFACE,
                         "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE})
    data = [(n, load_path(r), r) for n, r in runs_for(ref, frozen)]
    fig = plt.figure(figsize=(12, 6.2))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.05, 1.25], hspace=0.38, wspace=0.22)
    ax = fig.add_subplot(gs[:, 0])
    az = fig.add_subplot(gs[0, 1])
    ae = fig.add_subplot(gs[1, 1], sharex=az)
    # arena, fence, reference
    ax.add_patch(plt.Rectangle((REF.ARENA["x"][0], REF.ARENA["y"][0]), 7.0, 8.0, fill=False, ec=MUTED, lw=1.5))
    ax.add_patch(plt.Rectangle((REF.FENCE["x"][0], REF.FENCE["y"][0]), REF.FENCE["x"][1] - REF.FENCE["x"][0],
                               REF.FENCE["y"][1] - REF.FENCE["y"][0], fill=False, ec=MUTED, lw=1, ls=(0, (4, 3))))
    ax.text(REF.ARENA["x"][0] + 0.1, REF.ARENA["y"][1] - 0.3, "nets", color=INK2, fontsize=8)
    ax.text(REF.FENCE["x"][0] + 0.1, REF.FENCE["y"][1] - 0.3, "geofence (1 m inside)", color=INK2, fontsize=8)
    tr = np.linspace(-0.0, REF.DURATION, 800)
    rp = np.array([REF.ref_at(ref, t).p for t in tr])
    ax.plot(rp[:, 0], rp[:, 1], color=INK, lw=1.2, ls=(0, (2, 2)), label="reference", zorder=2)
    az.plot(tr, rp[:, 2], color=INK, lw=1.2, ls=(0, (2, 2)), label="reference")
    for i, (name, d, run) in enumerate(data):
        c, s = SERIES[i], STYLES[i]
        lab = (f"{name}: RMSE {d['rmse']:.2f} m" + (f" over its first {d['t'][-1]:.1f} s — ended by the supervisor: "
                                                      f"{d['reason']}" if d["failed"] else " (whole 40 s)"))
        ax.plot(d["p"][:, 0], d["p"][:, 1], color=c, lw=2, ls=s, label=lab, zorder=3 + i)
        az.plot(d["t"], d["p"][:, 2], color=c, lw=2, ls=s)
        ae.plot(d["t"], d["e"], color=c, lw=2, ls=s)
        if d["failed"]:
            ax.plot(*d["p"][-1, 0:2], marker="X", ms=9, color=c, mec=SURFACE, mew=1.5, zorder=10)
            ae.plot(d["t"][-1], d["e"][-1], marker="X", ms=8, color=c, mec=SURFACE, mew=1.5)
        short = d["t"][-1] < 3.0                         # very short series: label above, clear of the others
        ae.annotate(name.split(" (")[0] if "B0" in name else name.replace("NMPC setpoints, ", ""),
                    (d["t"][-1], d["e"][-1]), xytext=(4, 16 if short else 0), textcoords="offset points",
                    fontsize=7.5, color=INK2, va="center",
                    arrowprops=dict(arrowstyle="-", color=MUTED, lw=0.6) if short else None)
    ax.plot(*REF.ref_at(ref, 0).p[:2], marker="o", ms=6, color=INK, zorder=11)
    ax.annotate("start", REF.ref_at(ref, 0).p[:2], xytext=(10, -16), textcoords="offset points", fontsize=8, color=INK2)
    ax.set_aspect("equal")
    ax.set_xlim(-3.8, 3.8)
    ax.set_ylim(-4.3, 4.3)
    ax.set_xlabel("x east (m)")
    ax.set_ylabel("y north (m)")
    ax.set_title(f"{ref}: top view, travelled path (Gazebo truth) vs reference", fontsize=10, loc="left")
    ax.grid(color=GRID, lw=0.6)
    ax.legend(loc="lower left", bbox_to_anchor=(0.0, -0.36), fontsize=7.5, frameon=False)
    az.set_ylabel("height z (m)")
    az.set_title("height over time", fontsize=10, loc="left")
    az.grid(color=GRID, lw=0.6)
    ae.set_ylabel("3-D error to reference (m)")
    ae.set_xlabel("time in the active phase (s)")
    ae.set_title("position error over time", fontsize=10, loc="left")
    ae.grid(color=GRID, lw=0.6)
    ae.set_xlim(0, REF.DURATION + 6)
    for a in (ax, az, ae):
        for sp in ("top", "right"):
            a.spines[sp].set_visible(False)
    fig.suptitle(LABEL, fontsize=8, color=INK2, x=0.01, ha="left", y=0.995)
    out = outdir / f"x500_paths_{ref}.png"
    fig.savefig(out, dpi=150, bbox_inches="tight")
    plt.close(fig)
    with open(outdir / f"x500_paths_{ref}.csv", "w") as f:
        f.write(f"# {LABEL}\n# series,run,t_s,x_m,y_m,z_m,err3d_m\n")
        for name, d, run in data:
            for t, p, e in zip(d["t"][::5], d["p"][::5], d["e"][::5]):
                f.write(f"{name},{run.name},{t:.3f},{p[0]:.4f},{p[1]:.4f},{p[2]:.4f},{e:.4f}\n")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=str(LOGS / "figures"))
    ap.add_argument("--frozen-lead-steps", type=int, default=1)
    a = ap.parse_args(argv)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    for ref in REF.NAMES:
        print(plot(ref, a.frozen_lead_steps, out))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
