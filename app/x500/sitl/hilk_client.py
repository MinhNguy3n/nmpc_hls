#!/usr/bin/env python3
"""HIL-K, PC side (2026-12-06, go-k2-hilk-delay-stress section 5): start one arena_node run on the KV260 through the
board's hilk_runner.py (no login), wait for it, and unpack the run folder it returns into --out. Used by
arena_session.sh instead of running arena_node.py locally when HILK=1. Everything else of the session (Gazebo, PX4
SITL, the agent, the clock bridge, the mocap node) runs on the PC as usual; the node on the board reaches them over DDS
on the cable (ROS_DOMAIN_ID 42).

    python3 hilk_client.py --run-id TAG --out DIR [--timeout 1500] -- <arena_node args>
Exit code: 0 complete, 2 failed or incomplete (as arena_node), 3 refused or no answer from the board.
"""

from __future__ import annotations

import argparse
import io
import json
from pathlib import Path
import shutil
import sys
import tarfile
import time


def substitute_truth(out: Path) -> None:
    """With the board's ground-truth subscription off (arena_node --gt-off; go-dstress-hilk-retry 3.2 step 4), the run's
    truth comes from the PC recording (hilk_recorder.py, written into the same folder by arena_session.sh): gt.npz in
    the node's format (the board's empty one kept as gt_board.npz) and net contact judged by the same function
    (supervisor.net_contact) on the same truth, with arena.json noting the source."""
    import numpy as np
    info_f, rec_f = out / "arena.json", out / "pc_recorder.npz"
    if not info_f.exists() or not rec_f.exists():
        return
    info = json.loads(info_f.read_text())
    if not info.get("gt_off"):
        return
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    import supervisor as SV
    g = np.load(rec_f)["gt"]
    if len(g) == 0:
        return
    if (out / "gt.npz").exists():
        (out / "gt.npz").rename(out / "gt_board.npz")
    rows = g[np.argsort(g[:, 1]), 1:]
    np.savez_compressed(out / "gt.npz", a=rows)
    contacts = []
    for r in rows:
        faces = SV.net_contact(r[1:4])
        if faces:
            contacts.append([float(r[0]), ",".join(faces)])
    info["net_contacts"] = {"n_samples": len(contacts), "first": contacts[0] if contacts else None,
                            "source": "PC recording (hilk_recorder.py; the board's ground-truth subscription was off)"}
    info["truth_source"] = "pc_recorder"
    info_f.write_text(json.dumps(info, indent=1, default=float))


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if "--" in argv:
        i = argv.index("--")
        own, node_args = argv[:i], argv[i + 1:]
    else:
        own, node_args = argv, []
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run-id", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--timeout", type=float, default=1500.0, help="s wall for the whole run")
    ap.add_argument("--answer-timeout", type=float, default=30.0, help="s wall for the board to accept the command")
    ap.add_argument("--check-first", type=float, default=0.0,
                    help="s: before the run, a decode check of the node's topics on the board (no node), unpacked into "
                         "OUT/topic_check/ (go-dstress-hilk-retry 3.2 step 2)")
    ap.add_argument("--expect-node-impl", choices=("python", "cpp"), default="python",
                    help="the node the board's runner must run (its status reports node_impl; go-cpp-board 4): a "
                         "mismatch aborts the run (exit 3)")
    ap.add_argument("--substitute-only", action="store_true",
                    help="only the ground-truth substitution (arena_session.sh, after the PC recorder has stopped)")
    a = ap.parse_args(own)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    if a.substitute_only:
        substitute_truth(out)
        return 0
    rid = f"{a.run_id}_{time.strftime('%H%M%S')}"

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from std_msgs.msg import String, UInt8MultiArray

    class Client(Node):
        def __init__(self):
            super().__init__("hilk_client")
            rel = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
            self.pub = self.create_publisher(String, "/hilk/run_cmd", rel)
            self.create_subscription(String, "/hilk/status", self.on_status, rel)
            self.create_subscription(UInt8MultiArray, "/hilk/result", self.on_result, rel)
            self.states, self.result, self.results = [], None, {}

        def on_status(self, m):
            try:
                d = json.loads(m.data)
            except ValueError:
                return
            if d.get("run_id") in (rid, None) or d.get("state") == "ready":
                self.states.append(d)
                print(f"board: {m.data}", flush=True)

        def on_result(self, m):
            if m.layout.dim and m.layout.dim[0].label in (rid, rid + "_check"):
                self.results[m.layout.dim[0].label] = bytes(m.data)
            if m.layout.dim and m.layout.dim[0].label == rid:
                self.result = bytes(m.data)

    rclpy.init()
    node = Client()
    def unpack(data: bytes, dest: Path) -> None:
        dest.mkdir(parents=True, exist_ok=True)
        with tarfile.open(fileobj=io.BytesIO(data), mode="r:gz") as tf:
            for mem in tf.getmembers():
                if mem.name.startswith("/") or ".." in Path(mem.name).parts:
                    raise SystemExit(f"unsafe member {mem.name}")
            top = tf.getnames()[0].split("/")[0]
            tmp = dest / ".hilk_tmp"
            tf.extractall(tmp)
        for f in (tmp / top).iterdir():
            shutil.move(str(f), str(dest / f.name))
        shutil.rmtree(tmp)

    if a.check_first > 0:                                 # the decode check first, with no node on the board
        chk = String()
        chk.data = json.dumps({"run_id": rid + "_check", "args": node_args, "check": a.check_first})
        tc = time.monotonic()
        while time.monotonic() - tc < a.answer_timeout + a.check_first + 30 and rid + "_check" not in node.results:
            if node.count_subscribers("/hilk/run_cmd") > 0 and not any(
                    s.get("run_id") == rid + "_check" for s in node.states):
                node.pub.publish(chk)
            t1 = time.monotonic()
            while time.monotonic() - t1 < 2.0 and rid + "_check" not in node.results:
                rclpy.spin_once(node, timeout_sec=0.05)
        if rid + "_check" in node.results:
            unpack(node.results[rid + "_check"], out / "topic_check")
            print("HIL-K: decode check done:", (out / "topic_check" / "topic_check.json").exists(), flush=True)
        else:
            print("HIL-K: no decode-check result from the board", flush=True)
    cmd = String()
    cmd.data = json.dumps({"run_id": rid, "args": node_args})
    t0 = time.monotonic()
    accepted = False
    try:
        while time.monotonic() - t0 < a.answer_timeout and not accepted:   # resend until the board answers
            if node.count_subscribers("/hilk/run_cmd") > 0:
                node.pub.publish(cmd)
            t1 = time.monotonic()
            while time.monotonic() - t1 < 2.0:
                rclpy.spin_once(node, timeout_sec=0.05)
                st = [s for s in node.states if s.get("run_id") == rid]
                if st:
                    accepted = True
                    break
        st = [s for s in node.states if s.get("run_id") == rid]
        if not st or st[-1]["state"] == "refused":
            print(f"HIL-K: the board did not accept the run: {st[-1] if st else 'no answer'}", flush=True)
            (out / "hilk_refused.json").write_text(json.dumps(st[-1] if st else {"reason": "no answer"}))
            return 3
        impl = st[-1].get("node_impl", "python")         # (runners before go-cpp-board report none: python)
        if impl != a.expect_node_impl:
            node.pub.publish(String(data=json.dumps({"abort": True})))
            print(f"HIL-K: the board's runner runs the {impl} node, not {a.expect_node_impl} (abort sent; restart "
                  f"hilk_start.sh with --node-impl {a.expect_node_impl})", flush=True)
            (out / "hilk_refused.json").write_text(json.dumps({"reason": f"node_impl {impl}", **st[-1]}))
            return 3
        while time.monotonic() - t0 < a.timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.result is not None:
                break
        if node.result is None:
            node.pub.publish(String(data=json.dumps({"abort": True})))
            print("HIL-K: no result from the board within the timeout (abort sent)", flush=True)
            return 3
        for f in ("arena.log",):                          # the board's copy replaces any local one
            if (out / f).exists():
                (out / f).unlink()
        unpack(node.result, out)
        substitute_truth(out)                             # (a no-op until pc_recorder.npz exists; see --substitute-only)
        (out / "hilk_status.json").write_text(json.dumps([s for s in node.states if s.get("run_id") == rid], indent=1))
        log = (out / "arena.log").read_text() if (out / "arena.log").exists() else ""
        for ln in log.splitlines():
            if any(k in ln for k in ("phase", "supervisor", "done", "HIL", '{"result')):
                print(ln, flush=True)
        info = json.loads((out / "arena.json").read_text()) if (out / "arena.json").exists() else {}
        return 0 if (info.get("result") or {}).get("outcome") == "complete" else 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
