"""Tests for docker/check_px4_msgs.py (S0): the px4_msgs vs PX4 message check used in the image build."""

from __future__ import annotations

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent / "docker"))
import check_px4_msgs as C  # noqa: E402


def _tree(root: Path, files: dict[str, str]) -> None:
    for rel, text in files.items():
        p = root / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(text)


def _setup(tmp: Path, px4_msg: dict, px4_srv: dict, ros: dict) -> list[str]:
    _tree(tmp / "px4/msg", px4_msg)
    _tree(tmp / "px4/srv", px4_srv)
    _tree(tmp / "px4_msgs", ros)
    return [str(tmp / "px4/msg"), str(tmp / "px4/srv"), str(tmp / "px4_msgs")]


def test_identical_trees_pass_including_versioned_subdir(tmp_path):
    a = _setup(tmp_path, {"A.msg": "uint64 timestamp\n", "versioned/VehicleOdometry.msg": "float32[3] position\n"},
               {"VehicleCommand.srv": "x\n---\ny\n"},
               {"msg/A.msg": "uint64 timestamp\n", "msg/VehicleOdometry.msg": "float32[3] position\n",
                "srv/VehicleCommand.srv": "x\n---\ny\n"})
    assert C.main(a) == 0


def test_px4_msgs_old_package_is_not_compared(tmp_path):
    # msg/px4_msgs_old/ is the translation node's separate package; its V0 files are not in px4_msgs.
    a = _setup(tmp_path, {"A.msg": "a\n", "px4_msgs_old/msg/AV0.msg": "old\n"}, {}, {"msg/A.msg": "a\n"})
    assert C.main(a) == 0


def test_text_difference_fails(tmp_path):
    a = _setup(tmp_path, {"A.msg": "uint64 timestamp\n"}, {},
               {"msg/A.msg": "uint64 timestamp_sample\n"})
    assert C.main(a) == 1


def test_missing_and_extra_fail(tmp_path):
    assert C.main(_setup(tmp_path / "m", {"A.msg": "a\n", "B.msg": "b\n"}, {}, {"msg/A.msg": "a\n"})) == 1
    assert C.main(_setup(tmp_path / "e", {"A.msg": "a\n"}, {}, {"msg/A.msg": "a\n", "msg/C.msg": "c\n"})) == 1


def test_empty_px4_tree_fails(tmp_path):
    assert C.main(_setup(tmp_path, {}, {}, {})) == 1
