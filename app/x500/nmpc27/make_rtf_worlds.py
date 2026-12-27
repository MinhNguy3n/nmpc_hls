"""NMPC 2027 Task 5: the slower arena worlds for the converged arm's RTF check (deviation 2026-12-26).

Each world is a copy of the standard arena world (`gen_est/worlds/arena_7x8.sdf`, real_time_factor 0.5, the speed
of every SITL block) that differs ONLY in <real_time_factor>, the world's name (= the file name, as PX4 requires) and the
generated-by comment. Written to
`nmpc27/worlds/`; with --install, also copied next to arena_7x8.sdf into the PX4 tree's worlds folder (adds files,
changes none: arena_7x8.sdf is never touched). The world is chosen at launch (env WORLD for batch.sh /
arena_session.sh), never with a runtime set_physics call.

    python3 app/x500/nmpc27/make_rtf_worlds.py [--install]
"""

from __future__ import annotations

import argparse
import difflib
import re
import shutil
from pathlib import Path

HERE = Path(__file__).resolve().parent
X500 = HERE.parent
SRC = X500 / "gen_est/worlds/arena_7x8.sdf"
OUT = HERE / "worlds"
RTFS = {"arena_7x8_rtf0p25": 0.25, "arena_7x8_rtf0p1": 0.1, "arena_7x8_rtf0p05": 0.05}
STANDARD_RTF = 0.5


def px4_worlds() -> Path:
    env = dict(re.findall(r'^(\w+)=["\']?([^"\'\s#]*)', (X500 / "docker/pins.env").read_text(), re.M))
    d = Path(env["PX4_HOST_DIR"].replace("$HOME", str(Path.home()))).expanduser()
    return d / "PX4-Autopilot/Tools/simulation/gz/worlds"


def build(src: str, rtf: float, name: str) -> str:
    """real_time_factor -> rtf, and the world's name -> name (PX4 uses PX4_GZ_WORLD both as the file name and as the
    world name in its gz services, /world/<name>/...; the ground truth topic /model/<model>_0/odometry_gt has none)."""
    t, k = re.subn(r'<world name="arena_7x8">', f'<world name="{name}">', src)
    if k != 1:
        raise ValueError(f"expected one world element named arena_7x8, found {k}")
    t, n = re.subn(r"<real_time_factor>[^<]*</real_time_factor>", f"<real_time_factor>{rtf}</real_time_factor>", t)
    if n != 1:
        raise ValueError(f"expected one real_time_factor, found {n}")
    t, m = re.subn(r"real_time_factor 0\.5,", f"real_time_factor {rtf} (NMPC 2027 RTF check: a copy of arena_7x8.sdf, "
                   "nmpc27/make_rtf_worlds.py),", t, count=1)
    if m != 1:
        raise ValueError("generated-by comment not found")
    return t


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--install", action="store_true", help="copy into the PX4 tree's worlds folder (adds files only)")
    a = ap.parse_args()
    src = SRC.read_text()
    assert f"<real_time_factor>{STANDARD_RTF}</real_time_factor>" in src, "the standard world is not at RTF 0.5"
    installed = px4_worlds() / "arena_7x8.sdf"
    if a.install and installed.read_text() != src:
        raise SystemExit(f"{installed} differs from {SRC}: not installing")
    OUT.mkdir(exist_ok=True)
    for name, rtf in RTFS.items():
        t = build(src, rtf, name)
        changed = [ln for ln in difflib.unified_diff(src.splitlines(), t.splitlines(), lineterm="", n=0)
                   if ln[:1] in "+-" and not ln.startswith(("+++", "---"))]
        assert len(changed) == 6, changed       # the comment, world-name and real_time_factor lines, - and +
        dst = OUT / f"{name}.sdf"
        dst.write_text(t)
        print(f"wrote {dst} (real_time_factor {rtf})")
        if a.install:
            tgt = px4_worlds() / dst.name
            shutil.copyfile(dst, tgt)
            print(f"installed {tgt}")


if __name__ == "__main__":
    main()
