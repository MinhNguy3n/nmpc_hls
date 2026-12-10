#!/usr/bin/env python3
"""Videos of a recorded arena run (visualisation only; host side, after the run; label from the run's arena.json).

Input: a run folder with cams/ (record_cams.py: PNG frames per view, their sim-time stamps, cams.json with each
camera's pose and field of view), gt.npz (Gazebo ground truth; in HIL-K the PC recorder's, substituted) and
arena.json (active_t0, the reference). Each frame gets, projected through its camera (pinhole: the pose and the
horizontal field of view of cams.json):
  red line     the X500's flown path (ground truth) up to the frame's sim time
  yellow ring  the reference point at that time (active phase); the reference itself is in the scene (green beads)
  text         the view, the sim time, the phase, the 3-D distance to the reference, the run's label
Output (OUT, default <run>/video/): one MP4 per view, and mosaic.mp4 (2 x 2 views, with the 3-D error over time
in a strip below), all at sim-time speed (the frame rate is the cameras' sim-time rate: playback = flight time).

    python3 render_run_video.py RUN [--out DIR] [--title "..."]
Needs numpy, OpenCV (cv2) and ffmpeg on the host.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import re
import subprocess
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import references as REF  # noqa: E402


def rot(rpy) -> np.ndarray:
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx


def project(P: np.ndarray, cam: dict, w: int, h: int) -> tuple[np.ndarray, np.ndarray]:
    """World points (N, 3) -> pixel coordinates (N, 2) and a mask of points in front of the camera."""
    R = rot(cam["rpy"])
    c = (np.asarray(P, float) - np.asarray(cam["eye"], float)) @ R          # = R^T (p - eye), rows
    f = (w / 2) / math.tan(cam["hfov"] / 2)
    front = c[:, 0] > 0.05
    x = np.where(front, c[:, 0], 1.0)
    return np.c_[w / 2 - f * c[:, 1] / x, h / 2 - f * c[:, 2] / x], front


def frames_of(d: Path) -> list[Path]:
    fs = list(d.glob("*.png"))
    return sorted(fs, key=lambda p: int(re.findall(r"(\d+)", p.stem)[-1]) if re.findall(r"(\d+)", p.stem) else 0)


def ffmpeg_writer(path: Path, w: int, h: int, fps: float):
    return subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s",
                             f"{w}x{h}", "-r", f"{fps}", "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf",
                             "20", str(path)], stdin=subprocess.PIPE)


def main(argv=None) -> int:
    import cv2
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    ap.add_argument("--out", default=None)
    ap.add_argument("--title", default=None)
    a = ap.parse_args(argv)
    run = Path(a.run)
    out = Path(a.out) if a.out else run / "video"
    out.mkdir(parents=True, exist_ok=True)
    cams = json.loads((run / "cams/cams.json").read_text())
    info = json.loads((run / "arena.json").read_text())
    ref, t_act = info.get("ref", cams["ref"]), info.get("active_t0")
    title = a.title or info.get("label", "")
    w, h, fps = int(cams["width"]), int(cams["height"]), float(cams["rate_hz_sim"])
    gt = np.load(run / "gt.npz")["a"]
    gt = gt[np.argsort(gt[:, 0])]
    phases = sorted((e["t_sim"], e["event"][6:]) for e in info.get("events", []) if e["event"].startswith("phase "))

    def phase_at(t):
        ph = "preflight"
        for tt, name in phases:
            if tt <= t:
                ph = name
        return ph

    def ref_at(t):
        return REF.ref_at(ref, t - t_act).p if t_act is not None else None

    views = {}
    for name, cam in cams["views"].items():
        fr = frames_of(Path(run / "cams" / name))
        st = [float(x) for x in (run / "cams" / f"{name}_stamps.txt").read_text().split()] if \
            (run / "cams" / f"{name}_stamps.txt").exists() else []
        n = min(len(fr), len(st))
        if n == 0:
            print(f"{name}: no frames or stamps ({len(fr)}, {len(st)})")
            continue
        views[name] = {"cam": cam, "frames": fr[:n], "t": np.array(st[:n])}
        print(f"{name}: {n} frames, sim {st[0]:.2f} - {st[n - 1]:.2f} s (frames {len(fr)}, stamps {len(st)})")
    if not views:
        return 1
    t0 = max(v["t"][0] for v in views.values())
    t1 = min(v["t"][-1] for v in views.values())
    grid = np.arange(t0, t1, 1.0 / fps)
    # the 3-D error over the active phase, for the strip
    act = gt[(gt[:, 0] >= (t_act or 0)) & (gt[:, 0] <= (t_act or 0) + REF.DURATION)] if t_act is not None else gt[:0]
    err = np.array([np.linalg.norm(r[1:4] - ref_at(r[0])) for r in act]) if len(act) else np.zeros(0)
    names = list(views)[:4]
    writers = {n: ffmpeg_writer(out / f"{n}.mp4", w, h, fps) for n in names}
    W2, H2 = 2 * w, 2 * h
    strip_h = int(0.18 * H2)
    mos = ffmpeg_writer(out / "mosaic.mp4", W2, H2 + strip_h, fps)
    font = cv2.FONT_HERSHEY_SIMPLEX
    for t in grid:
        tiles = []
        k_gt = np.searchsorted(gt[:, 0], t, side="right")
        path = gt[max(0, k_gt - 4000):k_gt, 1:4]
        p_now = gt[k_gt - 1, 1:4] if k_gt else None
        r_now = ref_at(t) if (t_act is not None and t_act <= t <= t_act + REF.DURATION) else None
        for n in names:
            v = views[n]
            i = int(np.argmin(np.abs(v["t"] - t)))
            img = cv2.imread(str(v["frames"][i]))
            if img is None:
                img = np.zeros((h, w, 3), np.uint8)
            if len(path) > 1:                           # semi-transparent, so the reference beads stay visible
                uv, fr = project(path, v["cam"], w, h)
                pts = uv[fr].round().astype(np.int32)
                if len(pts) > 1:
                    ov = img.copy()
                    cv2.polylines(ov, [pts.reshape(-1, 1, 2)], False, (40, 40, 230), 2, cv2.LINE_AA)
                    img = cv2.addWeighted(ov, 0.75, img, 0.25, 0)
            if r_now is not None:
                uv, fr = project(np.array([r_now]), v["cam"], w, h)
                if fr[0]:
                    cv2.circle(img, tuple(uv[0].round().astype(int)), 9, (0, 220, 255), 2, cv2.LINE_AA)
            e_txt = (f"  |p - ref| {1e3 * np.linalg.norm(p_now - r_now):5.0f} mm"
                     if (r_now is not None and p_now is not None) else "")
            cv2.putText(img, f"{n}  t = {t:6.2f} s (sim)  {phase_at(t)}{e_txt}", (12, 28), font, 0.62,
                        (255, 255, 255), 2, cv2.LINE_AA)
            cv2.putText(img, "green: reference   red: X500 flown path (Gazebo truth)   yellow: reference now", (12, h - 14),
                        font, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
            writers[n].stdin.write(img.tobytes())
            tiles.append(img)
        while len(tiles) < 4:
            tiles.append(np.zeros((h, w, 3), np.uint8))
        top = np.vstack([np.hstack(tiles[0:2]), np.hstack(tiles[2:4])])
        strip = np.full((strip_h, W2, 3), 24, np.uint8)
        cv2.putText(strip, title[:170], (12, 24), font, 0.58, (230, 230, 230), 1, cv2.LINE_AA)
        if len(err):
            x0, x1, y0, y1 = 70, W2 - 20, 62, strip_h - 14
            ta = act[:, 0] - t_act
            emax = max(0.05, 1.3 * float(np.percentile(err[ta >= 5.0], 99))) if np.any(ta >= 5.0) else 0.25
            cv2.rectangle(strip, (x0, y0), (x1, y1), (90, 90, 90), 1)
            xs = x0 + (ta / REF.DURATION) * (x1 - x0)
            ys = y1 - (np.minimum(err, emax) / emax) * (y1 - y0)
            shown = act[:, 0] <= t
            if shown.sum() > 1:
                pts = np.c_[xs[shown], ys[shown]].round().astype(np.int32)
                cv2.polylines(strip, [pts.reshape(-1, 1, 2)], False, (40, 40, 230), 2, cv2.LINE_AA)
            if t_act <= t <= t_act + REF.DURATION:          # the time cursor
                xc = int(round(x0 + ((t - t_act) / REF.DURATION) * (x1 - x0)))
                cv2.line(strip, (xc, y0), (xc, y1), (0, 220, 255), 1, cv2.LINE_AA)
            for frac in (0.5, 1.0):                         # the y axis
                yy = int(round(y1 - frac * (y1 - y0)))
                cv2.putText(strip, f"{1e3 * frac * emax:.0f}", (12, yy + 5), font, 0.45, (170, 170, 170), 1,
                            cv2.LINE_AA)
            cv2.putText(strip, f"3-D distance X500 - reference, mm (active phase, {REF.DURATION:.0f} s; values above "
                        f"{1e3 * emax:.0f} mm, the start transient, clipped)", (x0, y0 - 8), font, 0.5,
                        (200, 200, 200), 1, cv2.LINE_AA)
        mos.stdin.write(np.vstack([top, strip]).tobytes())
    for p in [*writers.values(), mos]:
        p.stdin.close()
        p.wait()
    rms = float(np.sqrt(np.mean(err ** 2))) if len(err) else float("nan")
    (out / "video.json").write_text(json.dumps({"run": run.name, "views": names, "fps_sim": fps, "frames": len(grid),
                                                "sim_span_s": [float(t0), float(t1)], "active_rmse_3d_m": rms,
                                                "label": title}, indent=1))
    print(f"videos in {out}: {', '.join(n + '.mp4' for n in names)}, mosaic.mp4 ({len(grid)} frames at {fps} fps "
          f"= sim time; active 3-D RMSE {1e3 * rms:.1f} mm)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
