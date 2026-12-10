"""The C++ vehicle node (app/x500/cpp; go-cpp-node 2.2): its unit tests, the link client, identity with the Python node
on the slice (also against the committed identity reference) and on two perturbed slices, and the run-directory
adapter. Skipped when the binaries are not built: build with
    cmake -S app/x500/cpp -B ~/nmpc_sim/x500_cpp/build_native && make -C ~/nmpc_sim/x500_cpp/build_native
or point X500_CPP_BUILD at a build directory."""
from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "sitl"))
BUILD = Path(os.environ.get("X500_CPP_BUILD", Path.home() / "nmpc_sim/x500_cpp/build_native"))
REPLAY = BUILD / "x500_replay"
SLICE = HERE / "params/replay/slice_R1_seed6_60.npz"
REF = HERE / "params/replay/slice_R1_seed6_60_identity_ref.npz"
FLY = "--charge-fixed 0.042 --gc-pause-active --lean-callbacks"

pytestmark = pytest.mark.skipif(not REPLAY.exists(), reason=f"C++ node not built ({BUILD})")


def tape_and_compare(out: Path, *extra, ref: Path | None = None) -> dict:
    r = subprocess.run([sys.executable, "-s", str(HERE / "sitl/cpp_tape.py"), "replay", str(SLICE), str(out), *extra],
                       capture_output=True, text=True, timeout=300)
    assert r.returncode == 0, r.stderr[-2000:]
    r = subprocess.run([str(REPLAY), str(out / "tape.bin"), str(out / "cpp")], capture_output=True, text=True,
                       timeout=120)
    assert r.returncode == 0, r.stderr[-2000:] + r.stdout[-500:]
    import cpp_identity
    return cpp_identity.compare(out, ref)


def test_core_unit_tests_and_vectors(tmp_path):
    v = tmp_path / "v.bin"
    subprocess.run([sys.executable, "-s", str(HERE / "sitl/cpp_vectors.py"), str(v)], check=True, capture_output=True)
    r = subprocess.run([str(BUILD / "x500_core_tests"), str(v)], capture_output=True, text=True, timeout=300)
    assert r.returncode == 0 and "0 failed" in r.stdout, r.stdout[-2000:] + r.stderr[-2000:]


def test_link_client():
    r = subprocess.run([str(BUILD / "x500_link_test")], capture_output=True, text=True, timeout=60)
    assert r.returncode == 0 and "0 failed" in r.stdout, r.stdout + r.stderr


def test_identity_on_the_slice_against_python_and_the_reference(tmp_path):
    res = tape_and_compare(tmp_path / "d", ref=REF)
    assert res["pass"], {k: v for k, v in res.items() if isinstance(v, dict) and not v.get("pass")}
    assert res["requests"]["n"] == 60 and res["messages"]["n"] == 310 and res["vs_reference"]["pass"]


def test_identity_on_perturbed_slices(tmp_path):
    """The off-nominal paths: 3 withheld replies (HIL misses, the deadline stop), an ax/ay gap (the N2b fallback)."""
    res = tape_and_compare(tmp_path / "t", "--timeout-ks", "20,21,22", f"--node-args={FLY}")
    assert res["pass"], res
    s = json.loads((tmp_path / "t/cpp/node_summary.json").read_text())
    assert s["hil_counts"]["max_consecutive_missed"] == 3 and s["supervisor"]["counts"]["deadline"] == 1
    res = tape_and_compare(tmp_path / "g", "--gap", "lpos:0.3:0.5", f"--node-args={FLY}")
    assert res["pass"], res
    s = json.loads((tmp_path / "g/cpp/node_summary.json").read_text())
    assert s["state_est_ticks"]["fallback"] > 0


def test_identity_check_fails_on_a_changed_request(tmp_path):
    out = tmp_path / "d"
    assert tape_and_compare(out)["pass"]
    p = out / "cpp/requests.txt"
    lines = p.read_text().splitlines(keepends=True)
    k, txt = lines[5].split(" ", 1)
    lines[5] = f"{k} {txt.replace(' ', '  ', 1)}"
    p.write_text("".join(lines))
    import cpp_identity
    assert not cpp_identity.compare(out)["requests"]["pass"]


def test_adapter_builds_the_python_layout(tmp_path):
    out = tmp_path / "d"
    assert tape_and_compare(out, f"--node-args={FLY}")["pass"]
    import cpp_arena
    info = cpp_arena.convert(out / "cpp")
    for name in ("stream", "ticks", "solves", "stages", "hil", "odom"):
        a = np.load(out / "cpp" / f"{name}.npz")["a"]
        b = np.load(out / "py" / f"{name}.npz")["a"]
        assert a.shape == b.shape, name
    # the odometry log made by the adapter equals the Python node's (it converts the same raw fields)
    a, b = np.load(out / "cpp/odom.npz")["a"], np.load(out / "py/odom.npz")["a"]
    assert np.array_equal(np.delete(a, 1, axis=1), np.delete(b, 1, axis=1), equal_nan=True)
    assert info["state_est_ticks"] == {"n2b": 60, "fallback": 0} and info["nmpc"]["ticks"] == 60
    assert info["stalls"]["gc_full"]["n"] == 0 and json.loads((out / "cpp/arena.json").read_text())["node"] == \
        "x500_cpp_node"


def test_adapter_loads_chunks_of_a_killed_run(tmp_path):
    """go-cpp-board 2.1: a killed node leaves raw/<log>.f64 chunks (raw/logs.json) and no node_summary.json: the adapter
    loads whole rows (a partial last row dropped), rebuilds the summary with the outcome incomplete, and the layout."""
    out = tmp_path / "d"
    assert tape_and_compare(out, f"--node-args={FLY}")["pass"]
    run = out / "cpp"
    raw = run / "raw"
    import cpp_arena
    meta = {"format": "test", "interval_s": 1.0, "logs": {}}
    for f in raw.glob("*.npy"):
        a = np.load(f)
        cols = a.shape[1] if a.ndim == 2 else 1
        meta["logs"][f.stem] = {"cols": cols, "chunk_rows": 0}
        data = a.astype("<f8").tobytes()
        if f.stem == "ticks" and len(a):
            data += a[-1].astype("<f8").tobytes()[:40]          # a partial row: the kill came mid-write
        (raw / f"{f.stem}.f64").write_bytes(data)
        f.unlink()
    (raw / "logs.json").write_text(json.dumps(meta))
    s = json.loads((run / "node_summary.json").read_text())
    (raw / "events.jsonl").write_text("".join(json.dumps(e) + "\n" for e in s["events"]) + '{"event": "par')
    (raw / "args.json").write_text(json.dumps(["--mode", "px4cl", "--ref", "R1", "--remote", "stub:0",
                                               "--charge-fixed", "0.042", "--state-est", "n2b"]))
    (run / "node_summary.json").unlink()
    info = cpp_arena.convert(run)
    assert info["result"]["outcome"] == "incomplete" and "killed" in info["result"]["reason"]
    assert info["summary_rebuilt"] and info["nmpc"]["solves"] == 60 and info["charge_fixed"] == 0.042
    assert np.load(run / "ticks.npz")["a"].shape == (60, 44)
    assert [e["event"] for e in info["events"]] == [e["event"] for e in s["events"]]


BENCH = HERE / "params/bench/bench_hilw8_c3n_R1_seed6.npz"


def dry_run(tmp_path, *gap) -> tuple:
    """go-step4-readiness 3.2: a bench tape replayed by the C++ core in --dry mode (the Python node has no dry mode)."""
    out = tmp_path / "t"
    r = subprocess.run([sys.executable, "-s", str(HERE / "sitl/cpp_tape.py"), "bench", str(BENCH), str(out),
                        f"--node-args={FLY}", *gap], capture_output=True, text=True, timeout=600)
    assert r.returncode == 0, r.stderr[-2000:]
    r = subprocess.run([str(REPLAY), str(out / "tape.bin"), str(out / "dry"), "--extra-args", "--dry --dry-duration 30",
                        "--reuse-replies"], capture_output=True, text=True, timeout=300)
    assert r.returncode == 0, r.stderr[-2000:] + r.stdout[-500:]
    d = out / "dry"
    return (np.load(d / "pubs.npy"), np.load(d / "raw/dry.npy"), np.load(d / "raw/stream.npy"),
            json.loads((d / "node_summary.json").read_text()))


def test_dry_mode_sends_no_command_and_streams_at_50_hz(tmp_path):
    pubs, dry, st, s = dry_run(tmp_path)
    kind = pubs[:, 0]
    assert int(np.sum(kind == 3)) == 0                                   # no vehicle_command, over the whole tape
    sp = pubs[kind == 1]
    assert len(sp) == int(np.sum(kind == 2)) and np.all(sp[:, 2] == 0)  # timestamp 0: PX4 stamps the reception
    assert np.array_equal(sp[:, 16], np.arange(1, len(sp) + 1))         # the sequence number in yawspeed
    ocm = pubs[kind == 2]
    assert np.all(ocm[:, 2] == 0) and np.all(ocm[:, 3] == 1) and np.all(ocm[:, 8:10] == 0)   # position on; no thrust
    bits = ocm[:, 4] + 2 * ocm[:, 5] + 4 * ocm[:, 6] + 8 * ocm[:, 7]   # and direct_actuator; the sequence modulo 16
    assert np.array_equal(bits, np.arange(1, len(ocm) + 1) % 16)
    t = st[:, 0]
    assert abs((len(t) - 1) / (t[-1] - t[0]) - 50.0) < 0.5 and set(st[:, 2].astype(int)) == {7}   # phase "dry"
    assert s["result"] == {"outcome": "complete", "reason": "dry run: 30.0 s"} and len(dry) >= 590
    assert any(e["event"].startswith("DRY MODE") for e in s["events"]) and dry[:, 2].sum() == 0   # real-state ticks


def test_dry_mode_without_a_position_uses_the_fixed_hover_state(tmp_path):
    pubs, dry, st, s = dry_run(tmp_path, "--gap", "odom:-60:200", "--gap", "lpos:-60:200")   # no odometry at all
    assert int(np.sum(pubs[:, 0] == 3)) == 0 and len(dry) >= 590 and np.all(dry[:, 2] == 1)   # every tick labelled
    assert s["result"]["outcome"] == "complete"
