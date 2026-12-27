#!/usr/bin/env python3
"""NMPC 2027 (plan Task 7), ON THE KV260: the scheduling helper. The user starts it WITH sudo, in its own terminal,
before the HIL runner, and stops it with Ctrl-C after the last run:

  sudo python3 ~/x500_hil/nmpc27/tools/nmpc27_sched.py

While it runs:
  - the CPU governor is `performance` on every CPU (the previous governor and, for `userspace`, scaling_setspeed are
    recorded and restored at exit);
  - every new thread named x500_solver in a process named x500_node is moved to CPU 3 and set to SCHED_FIFO 80, and
    read back. Nothing else is touched: the runner starts the node on CPUs 0-2 (SCHED_OTHER), so the executor (PX4's
    state, the tick), the writer and the DDS threads stay there.
Log (JSON lines, CLOCK_MONOTONIC as the node's logs use, so the analysis can check the setting came before the
first tick): ~/x500_hil/nmpc27/sched_logs/sched_<date>.jsonl, owned by the sudo user; heartbeat file `alive` (mtime,
each second), which the runner's --require-sched checks. Root is needed only for SCHED_FIFO and the governor.
"""

from __future__ import annotations

import argparse
import glob
import json
import os
from pathlib import Path
import signal
import time


def rd(p: str) -> str:
    try:
        return Path(p).read_text().strip()
    except OSError as e:
        return f"? ({e.strerror})"


def cpufreq() -> dict:
    out = {}
    for d in sorted(glob.glob("/sys/devices/system/cpu/cpu[0-9]*/cpufreq")):
        c = d.split("/")[-2]
        out[c] = {k: rd(f"{d}/{f}") for k, f in (("governor", "scaling_governor"), ("cur_khz", "scaling_cur_freq"),
                                                 ("min_khz", "scaling_min_freq"), ("max_khz", "scaling_max_freq"),
                                                 ("setspeed", "scaling_setspeed"))}
    return out


def policies() -> list:
    return sorted(glob.glob("/sys/devices/system/cpu/cpufreq/policy*"))


def system() -> dict:
    return {"cpufreq": cpufreq(), "sched_rt_runtime_us": rd("/proc/sys/kernel/sched_rt_runtime_us"),
            "sched_rt_period_us": rd("/proc/sys/kernel/sched_rt_period_us"),
            "isolcpus": rd("/sys/devices/system/cpu/isolated"), "kernel": os.uname().release}


def comm(pid: str, tid: str | None = None) -> str:
    return rd(f"/proc/{pid}/task/{tid}/comm" if tid else f"/proc/{pid}/comm")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cpu", type=int, default=3)
    ap.add_argument("--prio", type=int, default=80)
    ap.add_argument("--process", default="x500_node")
    ap.add_argument("--thread", default="x500_solver")
    ap.add_argument("--governor", default="performance", help="'keep' leaves the governor as it is")
    ap.add_argument("--logdir", default=None, help="default ~SUDO_USER/x500_hil/nmpc27/sched_logs")
    ap.add_argument("--poll", type=float, default=0.25)
    ap.add_argument("--self-cpu", type=int, default=0, help="the CPU this helper runs on (kept off --cpu)")
    ap.add_argument("--no-root-ok", action="store_true", help="test off the board: run without root (FIFO and the "
                    "governor then fail and are logged as failed)")
    a = ap.parse_args(argv)
    if os.geteuid() != 0 and not a.no_root_ok:
        print("REFUSED: needs root (sudo python3 ...): SCHED_FIFO and the governor")
        return 1
    uid, gid = int(os.environ.get("SUDO_UID", os.getuid())), int(os.environ.get("SUDO_GID", os.getgid()))
    home = Path(os.path.expanduser(f"~{os.environ['SUDO_USER']}") if "SUDO_USER" in os.environ else Path.home())
    logdir = Path(a.logdir) if a.logdir else home / "x500_hil/nmpc27/sched_logs"
    logdir.mkdir(parents=True, exist_ok=True)
    os.chown(logdir, uid, gid)
    logf = logdir / f"sched_{time.strftime('%Y%m%d_%H%M%S')}.jsonl"
    alive = logdir / "alive"
    fh = open(logf, "a", buffering=1)
    os.chown(logf, uid, gid)

    def log(ev: str, **kw):
        rec = {"ev": ev, "t_mono": time.monotonic(), "t_wall": time.time(), **kw}
        fh.write(json.dumps(rec) + "\n")
        print(json.dumps(rec), flush=True)

    os.sched_setaffinity(0, {a.self_cpu})
    log("start", args=vars(a), system=system())
    saved = {p: (rd(f"{p}/scaling_governor"), rd(f"{p}/scaling_setspeed")) for p in policies()}
    if a.governor != "keep":
        for p in policies():
            try:
                Path(f"{p}/scaling_governor").write_text(a.governor)
                log("governor_set", policy=p, governor=rd(f"{p}/scaling_governor"))
            except OSError as e:
                log("governor_failed", policy=p, error=str(e))

    stop = [False]

    def on_sig(*_):
        stop[0] = True
    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)

    done: set = set()      # (pid, tid) handled
    t_alive = 0.0
    while not stop[0]:
        now = time.monotonic()
        if now - t_alive >= 1.0:
            alive.touch()
            if t_alive == 0.0:
                os.chown(alive, uid, gid)
            t_alive = now
        for pd in glob.glob("/proc/[0-9]*"):
            pid = pd.rsplit("/", 1)[1]
            if comm(pid) != a.process:
                continue
            for td in glob.glob(f"{pd}/task/[0-9]*"):
                tid = td.rsplit("/", 1)[1]
                if (pid, tid) in done or comm(pid, tid) != a.thread:
                    continue
                done.add((pid, tid))
                t_seen = time.monotonic()
                err = []
                try:
                    os.sched_setaffinity(int(tid), {a.cpu})
                except OSError as e:
                    err.append(f"affinity: {e}")
                try:
                    os.sched_setscheduler(int(tid), os.SCHED_FIFO, os.sched_param(a.prio))
                except OSError as e:
                    err.append(f"fifo: {e}")
                try:
                    pol, prm, cpus = (os.sched_getscheduler(int(tid)), os.sched_getparam(int(tid)).sched_priority,
                                      sorted(os.sched_getaffinity(int(tid))))
                except OSError as e:     # the thread ended meanwhile
                    pol, prm, cpus = None, None, None
                    err.append(f"readback: {e}")
                ok = pol == os.SCHED_FIFO and prm == a.prio and cpus == [a.cpu]
                log("thread_set", pid=int(pid), tid=int(tid), comm=a.thread, t_seen=t_seen,
                    policy={os.SCHED_FIFO: "SCHED_FIFO", os.SCHED_OTHER: "SCHED_OTHER"}.get(pol, pol),
                    priority=prm, cpus=cpus, ok=ok, errors=err,
                    process_cpus=sorted(os.sched_getaffinity(int(pid))) if os.path.exists(pd) else None)
        done = {(p, t) for p, t in done if os.path.exists(f"/proc/{p}/task/{t}")}
        time.sleep(a.poll)

    if a.governor != "keep":
        for p, (g, sp) in saved.items():
            try:
                Path(f"{p}/scaling_governor").write_text(g)
                if g == "userspace" and sp.isdigit():
                    Path(f"{p}/scaling_setspeed").write_text(sp)
                log("governor_restored", policy=p, governor=rd(f"{p}/scaling_governor"),
                    setspeed=rd(f"{p}/scaling_setspeed"))
            except OSError as e:
                log("governor_restore_failed", policy=p, error=str(e), wanted=g)
    log("stop", system=system())
    try:
        alive.unlink()
    except OSError:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
