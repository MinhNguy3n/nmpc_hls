"""Travelled path vs reference for the X500-estimate SITL runs of 2026-12-02/03 (E1 and E2). Offline: run only when
no Gazebo block is running.

    /usr/bin/python3 app/x500/plot_paths_est.py [--out DIR]

E2 (arena, x500_est_mocap; one figure per reference R1 circle, R2 helix): top view with the nets and the geofence,
the reference, and the Gazebo ground-truth path of B0 and B1 (seed 1; seeds 1-5 agree within 2 mm, see the CSV),
with the mockup's S6 B0/B1 seed-1 paths for context; a zoom on the start, where the error peaks; the height error;
and the 3-D, cross-track and along-track error over time for all five seeds.

E1 (flight tests, 2 m circle phase; x500_est, x500_estlo, PX4 stock x500): PX4's own position estimate against the
setpoint circle. E1 uses the estimate, not Gazebo truth, because the E1 numbers were computed from it and the stock
run logged no ground truth (0 samples). In the est/estlo runs the estimate and the time-aligned truth differ by
about 3 cm RMS over the whole flight.

The model each run flew is read from its px4.log; the label string inside arena.json / flight.json is the mockup's
hard-coded text and is not used. Writes PNG files and CSVs of every plotted path.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import re
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import references as REF  # noqa: E402
import plot_paths as PP  # noqa: E402

LOGS = PP.LOGS
INK, INK2, MUTED, SURFACE, GRID = PP.INK, PP.INK2, PP.MUTED, PP.SURFACE, PP.GRID
BLUE, ORANGE, AQUA, YELLOW = PP.SERIES
SEEDS = (1, 2, 3, 4, 5)
LABEL_E2 = ("SITL (PX4 v1.17.0 + Gazebo Harmonic), X500 estimate x500_est_mocap: mass 2.1 kg, inertia MDPI 2021 "
            "scaled, propulsion PX4 gz x500 model. Paths are Gazebo ground truth.")
LABEL_E1 = ("SITL (PX4 v1.17.0 + Gazebo Harmonic), E1 flight tests, 2 m circle at 0.5 m/s. Paths are PX4's position "
            "estimate (EKF2), the signal the E1 table used.")


def model_of(run: Path) -> str:
    m = re.findall(r"x500_[a-z_]*[a-z]", (run / "px4.log").read_text(errors="replace"))
    return max(set(m), key=m.count) if m else "?"


def load_seed_paths(prefix: str) -> list:
    out = []
    for s in SEEDS:
        run = PP.latest(prefix.format(s=s) + "_2026*")
        if run is not None:
            d = PP.load_path(run)
            info = d["info"]
            pe = [REF.path_errors(info["ref"], t, p, info["yaw_mode"]) for t, p in zip(d["t"], d["p"])]
            d["cross"] = np.array([e["cross"] for e in pe])
            d["along"] = np.array([e["along"] for e in pe])
            d["run"], d["seed"], d["model"] = run, s, model_of(run)
            out.append(d)
    return out


def _style(plt):
    plt.rcParams.update({"font.size": 9, "axes.edgecolor": MUTED, "axes.labelcolor": INK2, "xtick.color": INK2,
                         "ytick.color": INK2, "axes.titlecolor": INK, "figure.facecolor": SURFACE,
                         "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE})


def _clean(*axes):
    for a in axes:
        a.grid(color=GRID, lw=0.6)
        for sp in ("top", "right"):
            a.spines[sp].set_visible(False)


def plot_e2(ref: str, outdir: Path) -> Path:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    _style(plt)
    est = {arm: load_seed_paths(f"e2_est_{arm}_{ref}_seed{{s}}") for arm in ("b0", "b1")}
    mock = {arm: load_seed_paths(f"s6_blk_{arm}_{ref}_seed{{s}}")[:1] for arm in ("b0", "b1")}
    for arm in ("b0", "b1"):
        bad = [d["model"] for d in est[arm] if d["model"] != "x500_est_mocap"]
        if bad or len(est[arm]) != len(SEEDS):
            raise SystemExit(f"E2 {arm} {ref}: expected 5 runs of x500_est_mocap, got {len(est[arm])} ({bad})")
    series = [("B0, X500 estimate", est["b0"], BLUE, "-", 2.0),
              ("B1, X500 estimate", est["b1"], ORANGE, "-", 2.0),
              ("B0, mockup (S6)", mock["b0"], AQUA, "--", 1.3),
              ("B1, mockup (S6)", mock["b1"], YELLOW, ":", 1.6)]

    fig = plt.figure(figsize=(13, 9.6))
    gs = fig.add_gridspec(3, 3, width_ratios=[1.0, 0.62, 1.55], height_ratios=[1, 1, 1], hspace=0.5, wspace=0.3)
    ax = fig.add_subplot(gs[0:2, 0:2])
    ins = fig.add_subplot(gs[2, 0])
    az = fig.add_subplot(gs[2, 1])
    ae = fig.add_subplot(gs[0, 2])
    ac = fig.add_subplot(gs[1, 2], sharex=ae)
    aa = fig.add_subplot(gs[2, 2], sharex=ae)

    ax.add_patch(plt.Rectangle((REF.ARENA["x"][0], REF.ARENA["y"][0]), 7.0, 8.0, fill=False, ec=MUTED, lw=1.5))
    ax.add_patch(plt.Rectangle((REF.FENCE["x"][0], REF.FENCE["y"][0]), REF.FENCE["x"][1] - REF.FENCE["x"][0],
                               REF.FENCE["y"][1] - REF.FENCE["y"][0], fill=False, ec=MUTED, lw=1, ls=(0, (4, 3))))
    ax.text(REF.ARENA["x"][0] + 0.1, REF.ARENA["y"][1] - 0.3, "nets", color=INK2, fontsize=8)
    ax.text(REF.FENCE["x"][0] + 0.1, REF.FENCE["y"][1] - 0.3, "geofence (1 m inside)", color=INK2, fontsize=8)
    tr = np.linspace(0.0, REF.DURATION, 1600)
    rp = np.array([REF.ref_at(ref, t).p for t in tr])
    ax.plot(rp[:, 0], rp[:, 1], color=INK, lw=1.2, ls=(0, (2, 2)), label="reference", zorder=2)

    # zoom on the start (the peak error at ~0.9 s)
    p0 = REF.ref_at(ref, 0).p
    zx, zy = (p0[0] - 0.3, p0[0] + 0.6), (p0[1] - 0.15, p0[1] + 0.95)
    ins.plot(rp[:, 0], rp[:, 1], color=INK, lw=1.2, ls=(0, (2, 2)))

    for name, runs, c, ls, lw in series:
        if not runs:
            continue
        d = runs[0]
        rm = [x["rmse"] for x in runs]
        rng = f", seeds 1-5 {1e3 * min(rm):.0f}-{1e3 * max(rm):.0f} mm" if len(runs) > 1 else ", seed 1"
        ax.plot(d["p"][:, 0], d["p"][:, 1], color=c, lw=lw, ls=ls, zorder=3,
                label=f"{name}: 3-D RMSE {1e3 * d['rmse']:.0f} mm{rng}")
        ins.plot(d["p"][:, 0], d["p"][:, 1], color=c, lw=lw, ls=ls)
        k = int(np.argmax(d["e"][d["t"] < 3.0]))          # the start peak: drone and reference point at that time
        q = REF.ref_at(ref, d["t"][k]).p
        ins.plot([d["p"][k, 0], q[0]], [d["p"][k, 1], q[1]], color=c, lw=0.8, ls="-", marker="o", ms=3)
        az.plot(d["t"], 1e3 * (d["p"][:, 2] - np.array([REF.ref_at(ref, t).p[2] for t in d["t"]])), color=c, lw=lw,
                ls=ls)
        for k, x in enumerate(runs):                       # every seed (they overlap within 2 mm)
            lab = name if k == 0 else None
            ae.plot(x["t"], 1e3 * x["e"], color=c, lw=lw if k == 0 else 0.6, ls=ls, label=lab, alpha=1 if k == 0 else 0.6)
            ac.plot(x["t"], 1e3 * x["cross"], color=c, lw=lw if k == 0 else 0.6, ls=ls, alpha=1 if k == 0 else 0.6)
            aa.plot(x["t"], 1e3 * x["along"], color=c, lw=lw if k == 0 else 0.6, ls=ls, alpha=1 if k == 0 else 0.6)
        if d["failed"]:
            ax.plot(*d["p"][-1, 0:2], marker="X", ms=9, color=c, mec=SURFACE, mew=1.5, zorder=10)

    for a in (ax, ins):
        a.plot(*p0[:2], marker="o", ms=6, color=INK, zorder=11)
    ax.annotate("start", p0[:2], xytext=(-34, -12), textcoords="offset points", fontsize=8, color=INK2)
    ins.set_xlim(*zx)
    ins.set_ylim(*zy)
    ins.set_aspect("equal")
    ins.set_xlabel("x east (m)")
    ins.set_ylabel("y north (m)")
    ins.set_title("start, zoomed: thin lines join drone and\nreference point at the error peak", fontsize=8.5,
                  loc="left")
    ax.add_patch(plt.Rectangle((zx[0], zy[0]), zx[1] - zx[0], zy[1] - zy[0], fill=False, ec=MUTED, lw=0.8))
    ax.set_aspect("equal")
    ax.set_xlim(-3.8, 3.8)
    ax.set_ylim(-4.3, 4.3)
    ax.set_xlabel("x east (m)")
    ax.set_ylabel("y north (m)")
    ax.set_title(f"{ref}: top view, travelled path vs reference", fontsize=10, loc="left")
    h, l = ax.get_legend_handles_labels()
    fig.legend(h, l, loc="upper left", bbox_to_anchor=(0.05, 0.065), fontsize=8, frameon=False, ncol=2)
    az.set_ylabel("height error (mm)")
    az.set_xlabel("time (s)")
    az.set_title("height error (seed 1)", fontsize=8.5, loc="left")
    az.axhline(0, color=MUTED, lw=0.8)
    ae.set_ylabel("3-D error (mm)")
    ae.set_title("3-D distance to the reference point (all five seeds; seed 1 bold)", fontsize=10, loc="left")
    ae.legend(loc="upper right", fontsize=7.5, frameon=False)
    ac.set_ylabel("cross-track (mm)")
    ac.set_title("cross-track error (+ = outside the circle)", fontsize=10, loc="left")
    aa.set_ylabel("along-track (mm)")
    aa.set_xlabel("time in the active phase (s)")
    aa.set_title("along-track error (- = behind the reference)", fontsize=10, loc="left")
    aa.set_xlim(0, REF.DURATION)
    for a in (ac, aa):
        a.axhline(0, color=MUTED, lw=0.8)
    _clean(ax, ins, az, ae, ac, aa)
    fig.suptitle(LABEL_E2, fontsize=8, color=INK2, x=0.01, ha="left", y=0.995)
    out = outdir / f"x500_est_e2_paths_{ref}.png"
    fig.savefig(out, dpi=150, bbox_inches="tight")
    plt.close(fig)
    with open(outdir / f"x500_est_e2_paths_{ref}.csv", "w") as f:
        f.write(f"# {LABEL_E2}\n# series,run,model,seed,t_s,x_m,y_m,z_m,err3d_m,cross_m,along_m\n")
        for name, runs, *_ in series:
            for d in runs:
                for i in range(0, len(d["t"]), 5):
                    p = d["p"][i]
                    f.write(f"\"{name}\",{d['run'].name},{d['model']},{d['seed']},{d['t'][i]:.3f},{p[0]:.4f},"
                            f"{p[1]:.4f},{p[2]:.4f},{d['e'][i]:.4f},{d['cross'][i]:.4f},{d['along'][i]:.4f}\n")
    return out


# ------------------------------------------------------------------ E1

def load_e1_circle(run: Path) -> dict:
    """Circle phase: PX4 estimate (NED, local origin) and the setpoint circle, as in analyze_s1. Returned in ENU
    (x east, y north, z up) relative to the circle's start setpoint, time from the phase start."""
    flight = json.loads((run / "flight.json").read_text())
    od = np.load(run / "px4_odometry.npz")["a"]
    sp = np.load(run / "setpoints.npz")["a"]
    ev = {e["event"]: e["px4_t_us"] for e in flight["events"]}
    a, b = ev["phase circle"], ev["phase circle_end"]
    w = (od[:, 0] >= a) & (od[:, 0] < b)
    sw = sp[(sp[:, 0] >= a) & (sp[:, 0] < b) & (sp[:, 1] == 0)]
    t = od[w, 0]
    ref = np.stack([np.interp(t, sw[:, 0], sw[:, 2 + k]) for k in range(3)], axis=1)
    o = sw[0, 2:5]
    enu = lambda x: np.c_[x[:, 1] - o[1], x[:, 0] - o[0], -(x[:, 2] - o[2])]
    p, r = enu(od[w, 1:4]), enu(ref)
    e = np.linalg.norm(p - r, axis=1)
    return {"t": (t - a) * 1e-6, "p": p, "r": r, "e": e, "rmse": float(np.sqrt(np.mean(e ** 2))),
            "outcome": flight["result"]["outcome"], "model": model_of(run), "run": run}


def plot_e1(outdir: Path) -> Path:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    _style(plt)
    runs = [("x500_est (upper inertia)", "e1b_est_full", BLUE, "-"),
            ("x500_estlo (lower inertia)", "e1b_estlo_full", ORANGE, "--"),
            ("PX4 stock x500", "e1b_stock_full", AQUA, ":")]
    data = []
    for name, pre, c, ls in runs:
        cand = sorted(p for p in LOGS.glob(pre + "_2026*") if (p / "flight.json").exists())
        if not cand:
            raise SystemExit(f"E1 run {pre} missing")
        data.append((name, load_e1_circle(cand[-1]), c, ls))
    fig = plt.figure(figsize=(12, 5.2))
    gs = fig.add_gridspec(1, 2, width_ratios=[1.0, 1.35], wspace=0.22)
    ax, ae = fig.add_subplot(gs[0]), fig.add_subplot(gs[1])
    r0 = data[0][1]["r"]
    ax.plot(r0[:, 0], r0[:, 1], color=INK, lw=1.2, ls=(0, (2, 2)), label="setpoint circle (reference)", zorder=2)
    for name, d, c, ls in data:
        ax.plot(d["p"][:, 0], d["p"][:, 1], color=c, lw=1.8, ls=ls, zorder=3,
                label=f"{name}: RMS {1e3 * d['rmse']:.0f} mm, max {1e3 * d['e'].max():.0f} mm ({d['outcome']})")
        ae.plot(d["t"], 1e3 * d["e"], color=c, lw=1.8, ls=ls, label=name)
    ax.plot(0, 0, marker="o", ms=6, color=INK, zorder=11)
    ax.annotate("start", (0, 0), xytext=(8, -4), textcoords="offset points", fontsize=8, color=INK2)
    ax.set_aspect("equal")
    ax.set_xlabel("east from the start (m)")
    ax.set_ylabel("north from the start (m)")
    ax.set_title("E1 circle: top view, PX4 estimate vs setpoints", fontsize=10, loc="left")
    ax.legend(loc="upper left", bbox_to_anchor=(0.0, -0.12), fontsize=7.5, frameon=False)
    ae.set_ylabel("3-D error to the setpoint (mm)")
    ae.set_xlabel("time in the circle phase (s)")
    ae.set_title("error over time (one lap, 25.1 s, then hold at the end point)", fontsize=10, loc="left")
    ae.legend(loc="upper right", fontsize=7.5, frameon=False)
    _clean(ax, ae)
    fig.suptitle(LABEL_E1, fontsize=8, color=INK2, x=0.01, ha="left", y=1.0)
    out = outdir / "x500_est_e1_circle.png"
    fig.savefig(out, dpi=150, bbox_inches="tight")
    plt.close(fig)
    with open(outdir / "x500_est_e1_circle.csv", "w") as f:
        f.write(f"# {LABEL_E1}\n# series,run,model,t_s,x_m,y_m,z_m,ref_x_m,ref_y_m,ref_z_m,err3d_m\n")
        for name, d, *_ in data:
            for i in range(0, len(d["t"]), 2):
                p, r = d["p"][i], d["r"][i]
                f.write(f"\"{name}\",{d['run'].name},{d['model']},{d['t'][i]:.3f},{p[0]:.4f},{p[1]:.4f},{p[2]:.4f},"
                        f"{r[0]:.4f},{r[1]:.4f},{r[2]:.4f},{d['e'][i]:.4f}\n")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=str(LOGS / "figures"))
    a = ap.parse_args(argv)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    print(plot_e1(out))
    for ref in REF.NAMES:
        print(plot_e2(ref, out))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
