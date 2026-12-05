"""Check that a px4_msgs checkout matches a PX4-Autopilot tree, message by message (S0).

PX4's ROS 2 interface needs the px4_msgs definitions to be the ones the PX4 client was built with
(for the unversioned messages exactly; the versioned ones could go through the translation node, which
this setup does not use). This compares PX4's msg/*.msg and msg/versioned/*.msg with px4_msgs/msg, and
PX4's srv/*.srv with px4_msgs/srv, by file name and exact text: the set PX4's own Tools/copy_to_ros_ws.sh
copies into px4_msgs. msg/px4_msgs_old/ (the old "...V0" definitions) is a separate ROS package,
px4_msgs_old, used only by the translation node, so it is not part of px4_msgs and is not compared
(first image build, 2026-11-23: the earlier recursive scan listed its 9 files as missing).

    python3 check_px4_msgs.py <PX4 msg dir> <PX4 srv dir> <px4_msgs dir>

Exit 0 when identical; 1 with the differences listed otherwise.
"""

from __future__ import annotations

from pathlib import Path
import sys


def collect(roots: list[Path], pattern: str) -> dict[str, str]:
    """Files matching `pattern` directly in each root (not in deeper subfolders)."""
    return {p.name: p.read_text() for r in roots if r.is_dir() for p in r.glob(pattern)}


def compare(px4: dict[str, str], ros: dict[str, str]) -> dict[str, list[str]]:
    return {"missing": sorted(set(px4) - set(ros)),
            "extra": sorted(set(ros) - set(px4)),
            "differ": sorted(n for n in set(px4) & set(ros) if px4[n] != ros[n])}


def main(argv: list[str]) -> int:
    if len(argv) != 3:
        print(__doc__)
        return 2
    msg_dir, srv_dir, msgs_pkg = (Path(a) for a in argv)
    bad = False
    for kind, px4, ros in (("msg", collect([msg_dir, msg_dir / "versioned"], "*.msg"),
                            collect([msgs_pkg / "msg"], "*.msg")),
                           ("srv", collect([srv_dir], "*.srv"), collect([msgs_pkg / "srv"], "*.srv"))):
        r = compare(px4, ros)
        print(f"px4_msgs check ({kind}): PX4 {len(px4)}, px4_msgs {len(ros)}; "
              + ", ".join(f"{len(v)} {k}" for k, v in r.items()))
        for k, v in r.items():
            if v:
                print(f"  {k}: {v[:20]}{' ...' if len(v) > 20 else ''}")
        bad |= any(r.values()) or (kind == "msg" and not px4)  # an empty msg tree means a wrong path
    print("px4_msgs check:", "FAIL" if bad else "OK (identical)")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
