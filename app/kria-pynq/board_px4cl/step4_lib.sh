#!/bin/bash
# Shared by cpp_session_a.sh, step4_board.sh and step4_rehearsal.sh (go-step4-lab 2.1, 2.5). Sourced, not run.
# Talks to nothing outside the board; starts nothing by itself (step4_start_dry_node starts the node it is given).

# The hash of the C++ node's staged sources: the files stage_hilk.sh copies (*.hpp, *.cpp, CMakeLists.txt,
# package.xml under APP/cpp), by relative path, sorted. cpp_session_a.sh writes it next to the binary after a good
# build (x500_node.src_sha256); step4_board.sh refuses a binary whose stamp differs from the sources staged now.
step4_src_hash() {   # APP (the app/x500 directory)
  (cd "$1" && find cpp -type f \( -name '*.hpp' -o -name '*.cpp' -o -name CMakeLists.txt -o -name package.xml \) \
     | LC_ALL=C sort | xargs sha256sum) | sha256sum | cut -d' ' -f1
}

# The binary's stamp check: prints the verdict; returns 0 only if the stamp exists and equals the staged sources' hash.
step4_check_stamp() {   # BIN APP
  local stamp="$1.src_sha256" now
  now=$(step4_src_hash "$2")
  if [ ! -f "$stamp" ]; then
    echo "REFUSED: $1 has no source stamp ($stamp): it was built before go-step4-lab; rebuild with cpp_session_a.sh"
    return 1
  fi
  if [ "$(cat "$stamp")" != "$now" ]; then
    echo "REFUSED: $1 was built from other sources (stamp $(cut -c1-12 "$stamp"), staged now ${now:0:12}): rebuild with cpp_session_a.sh"
    return 1
  fi
  echo "binary stamp OK: $1 built from the staged sources (${now:0:12})"
}

# The solve server's address, from the one place it is set: the socket serve_px4cl.sh's server listens on (its BIND,
# PORT). Read from /proc/net/tcp (readable without sudo). Prints HOST:PORT (a wildcard bind gives 127.0.0.1);
# returns 1 if nothing listens on PORT.
step4_server_addr() {   # [PORT] (default 5760)
  python3 - "${1:-5760}" <<'PY'
import socket, struct, sys
port = int(sys.argv[1])
for f, fam in (("/proc/net/tcp", 4), ("/proc/net/tcp6", 6)):
    try:
        lines = open(f).read().splitlines()[1:]
    except OSError:
        continue
    for ln in lines:
        p = ln.split()
        ip_hex, port_hex = p[1].split(":")
        if p[3] != "0A" or int(port_hex, 16) != port:          # 0A: LISTEN
            continue
        if fam == 4:
            ip = socket.inet_ntoa(struct.pack("<I", int(ip_hex, 16)))
        else:
            ip = socket.inet_ntop(socket.AF_INET6, b"".join(struct.pack("<I", int(ip_hex[i:i + 8], 16))
                                                             for i in range(0, 32, 8)))
            ip = ip[7:] if ip.startswith("::ffff:") else ip
        if ip in ("0.0.0.0", "::"):
            ip = "127.0.0.1"
        print(f"{ip}:{port}")
        sys.exit(0)
sys.exit(1)
PY
}

# Checks that the server at ADDR answers with MODEL. Prints the server's banner or the reason.
step4_check_server() {   # ADDR MODEL
  python3 - "$1" "$2" <<'PY'
import socket, sys
h, p = sys.argv[1].rsplit(":", 1)
try:
    s = socket.create_connection((h, int(p)), timeout=3); l = s.makefile().readline(); s.close()
except OSError as e:
    print(f"no answer from {sys.argv[1]}: {e}"); sys.exit(1)
print("server:", l.strip())
sys.exit(0 if (not sys.argv[2] or f"model={sys.argv[2]}" in l) else 1)   # (an empty MODEL: the PC test's C model)
PY
}

# Finds the server and checks its model; sets STEP4_SERVER. The refusal says where the address came from.
step4_find_server() {   # MODEL [PORT]
  local port=${2:-5760} addr
  if [ -n "${SERVER:-}" ]; then
    addr=$SERVER; echo "solve server: $addr (from SERVER=, an override)"
  elif addr=$(step4_server_addr "$port"); then
    echo "solve server: $addr (the address serve_px4cl.sh's server listens on, read from /proc/net/tcp)"
  else
    echo "REFUSED: nothing listens on port $port on this board (read from /proc/net/tcp): start the W8 server"
    echo "         (sudo bash ~/x500_hil/serve_px4cl.sh overlay-px4cl-w8; for step 4 BIND=127.0.0.1 may be given)"
    return 1
  fi
  if ! step4_check_server "$addr" "$1"; then
    echo "REFUSED: the server listening on $addr is not the W8 one (expected model=$1; banner above)"
    return 1
  fi
  STEP4_SERVER=$addr
}

# The dry-mode start check (defence in depth on top of the missing publisher): starts CMD... in the background with its
# output in LOG and waits up to WAIT_S (default 5) s for the startup line that x500_node prints where it skips the
# command publisher. If it does not appear (or the node exits first), the node is stopped and 1 is returned.
# On success STEP4_NODE_PID is the node's PID (the caller waits for it).
STEP4_DRY_LINE="DRY MODE (step 4): no vehicle_command publisher is created"
step4_start_dry_node() {   # LOG CMD...
  local log=$1; shift
  local wait_s=${STEP4_DRY_WAIT_S:-5} i
  "$@" > "$log" 2>&1 &
  STEP4_NODE_PID=$!
  for i in $(seq $((wait_s * 10))); do
    grep -qF "$STEP4_DRY_LINE" "$log" && { echo "    dry mode confirmed by the node's startup line after $((i / 10)).$((i % 10)) s"; return 0; }
    kill -0 "$STEP4_NODE_PID" 2>/dev/null || break
    sleep 0.1
  done
  kill -INT "$STEP4_NODE_PID" 2>/dev/null; sleep 1; kill -KILL "$STEP4_NODE_PID" 2>/dev/null; wait "$STEP4_NODE_PID" 2>/dev/null
  echo "STOPPED: the node did not confirm dry mode within $wait_s s (no \"$STEP4_DRY_LINE\" in $log); it was stopped"
  tail -5 "$log"
  return 1
}

# The agent's DDS sockets (go-step4-lab 2.3): MicroXRCEAgent v2.4.3 logs "participant created" but not its interfaces,
# so the evidence is the UDP sockets the agent's process holds, read with `ss -uanp` (no sudo: the agent runs as this
# user). With PX4's UXRCE_DDS_PTCFG = 1 (Localhost-only) they are bound to 127.0.0.1 (plus the discovery multicast
# group 239.255.0.1; Cube Orange+ session, 2026-12-11); with PTCFG = 0, to 0.0.0.0 and every interface, even with
# fastdds_localhost.xml given to the agent: PX4 creates the agent's participant from its own XML, which does not take
# that default profile (go-cube-ptcfg). The profile restricts the node only.
# Prints one verdict line; returns 0 (PASS), 1 (FAIL: bound beyond loopback) or 2 (INFO: no socket readable).
step4_agent_sockets() {   # [PGREP_PATTERN] (default: the agent)
  python3 - "${1:-[M]icroXRCEAgent|[m]icro-xrce-dds-agent}" <<'PY'
import subprocess, sys
pids = subprocess.run(["pgrep", "-f", sys.argv[1]], capture_output=True, text=True).stdout.split()
ss = subprocess.run(["ss", "-uanp"], capture_output=True, text=True).stdout.splitlines()
addrs = sorted({ln.split()[3].rsplit(":", 1)[0].strip("[]") for ln in ss for p in pids if f"pid={p}," in ln})
if not addrs:
    print(f"    INFO the agent's UDP sockets: none readable (agent pids {pids or 'none'}); the node receiving PX4's "
          "topics while localhost-only is the evidence"); sys.exit(2)
bad = [a for a in addrs if not (a.startswith("127.") or a.startswith("239.") or a == "::1")]
print(f"    {'FAIL' if bad else 'PASS'} the agent's UDP sockets: {addrs}"
      + (f" (bound beyond loopback: {bad}; the Fast DDS profile did not apply to the agent)" if bad else
         " (loopback and the discovery multicast group only)"))
sys.exit(1 if bad else 0)
PY
}

# (go-session0-fixes 2.4) The I/O evidence of a run: once per second, without sudo, PSI io (/proc/pressure/io: some
# and full avg10, %; empty if the kernel has no PSI) and /proc/vmstat nr_dirty, nr_writeback (pages) into CSV (kept in
# /dev/shm during the run: the sampler itself must not load the SD card). Start: step4_io_start CSV; stop:
# step4_io_stop (then copy the CSV into the run folder as io.csv).
step4_io_start() {   # CSV
  python3 - "$1" <<'PY' &
import os, sys, time
out = open(sys.argv[1], "w", buffering=1)
out.write("t,psi_some_avg10,psi_full_avg10,nr_dirty,nr_writeback,dirty_plus_writeback\n")
psi = os.path.exists("/proc/pressure/io")
while True:
    some = full = ""
    if psi:
        try:
            for ln in open("/proc/pressure/io"):
                f = dict(kv.split("=") for kv in ln.split()[1:])
                if ln.startswith("some"):
                    some = f["avg10"]
                elif ln.startswith("full"):
                    full = f["avg10"]
        except OSError:
            pass
    vm = {}
    for ln in open("/proc/vmstat"):
        k, v = ln.split()
        if k in ("nr_dirty", "nr_writeback"):
            vm[k] = int(v)
    d, w = vm.get("nr_dirty", 0), vm.get("nr_writeback", 0)
    out.write(f"{time.time():.3f},{some},{full},{d},{w},{d + w}\n")
    time.sleep(1.0)
PY
  STEP4_IO_PID=$!
  [ -e /proc/pressure/io ] && echo "    I/O sampler: PSI io + vmstat -> $1" || echo "    I/O sampler: no PSI on this kernel (/proc/pressure/io absent): vmstat nr_dirty/nr_writeback only -> $1"
}
step4_io_stop() { [ -n "${STEP4_IO_PID:-}" ] && kill "$STEP4_IO_PID" 2>/dev/null; wait "$STEP4_IO_PID" 2>/dev/null; STEP4_IO_PID=; }

# Dirty pages out before a run (no sudo): `sync`, then a wait (the writeback of session A's archive was the likely
# trigger of the 2026-12-10 stall).
step4_sync() {   # [WAIT_S]
  local t0=$SECONDS
  sync
  echo "    sync: $((SECONDS - t0)) s; waiting ${1:-0} s"
  sleep "${1:-0}"
}

# The server's per-solve CSV (serve_px4cl.sh writes it to /dev/shm since go-session0-fixes 2.4; root-owned, mode
# 0644): the newest one is copied into the run folder after each run.
step4_copy_server_csv() {   # DEST_DIR
  local f
  f=$(ls -t /dev/shm/x500_serve_*.csv 2>/dev/null | head -1)
  if [ -n "$f" ] && cp "$f" "$1/server_solves.csv" 2>/dev/null; then echo "    server CSV: $f -> $1/server_solves.csv"
  else echo "    server CSV: none in /dev/shm (an older serve_px4cl.sh?)"; fi
}

# (go-session0-logging 3.2) /dev/shm must hold the run's live files (the node's console: < 1 MiB per run; the server's
# CSV: about 3 MiB per hour; the I/O sampler: < 1 MiB per hour; the agent's and the scripts' consoles: a few MiB; ROS 2's
# log files: < 1 MiB). Refuses below LIMIT_MIB (default 64: a margin of about 5 over a long session).
step4_shm_check() {   # [LIMIT_MIB]
  local lim=${1:-64} free
  free=$(df --output=avail -m /dev/shm | tail -1 | tr -d ' ')
  if [ "$free" -lt "$lim" ]; then
    echo "REFUSED: /dev/shm has $free MiB free, below $lim MiB (the live consoles and logs go there): free it first"
    return 1
  fi
  echo "    /dev/shm: $free MiB free (>= $lim)"
}

# The node's open files at mid-run (go-session0-logging 3.2): after DELAY_S, each /proc/PID/fd target with the mount it
# is on; "SD <path>" for a regular file on the SD card (the root file system or an mmcblk device) other than the run's
# raw/ chunk logs (the deliberate exception), "OK <kind> <path>" for the rest. Runs in the background.
step4_fd_snapshot() {   # PID DELAY_S OUT RAW_DIR
  ( sleep "$2"; python3 - "$1" "$3" "$4" <<'PY'
import os, sys
pid, out, raw = sys.argv[1], sys.argv[2], os.path.realpath(sys.argv[3])
mounts = []
for ln in open("/proc/mounts"):
    src, mnt, fs = ln.split()[:3]
    mounts.append((mnt.replace("\\040", " "), src, fs))
mounts.sort(key=lambda m: -len(m[0]))
lines = []
try:
    fds = os.listdir(f"/proc/{pid}/fd")
except OSError as e:
    fds = []
    lines.append(f"OK none (the node had ended: {e})")
for fd in sorted(fds, key=int):
    try:
        t = os.readlink(f"/proc/{pid}/fd/{fd}")
    except OSError:
        continue
    if not t.startswith("/"):
        lines.append(f"OK other {t}")
        continue
    mnt, src, fs = next((m for m in mounts if t == m[0] or t.startswith(m[0].rstrip("/") + "/")), ("?", "?", "?"))
    on_sd = src.startswith("/dev/mmcblk") or (mnt == "/" and fs in ("ext4", "ext3", "f2fs", "btrfs", "xfs"))
    if on_sd and os.path.realpath(t).startswith(raw + "/"):
        lines.append(f"OK raw {t} ({src} on {mnt})")
    elif on_sd and fs not in ("proc", "sysfs", "devtmpfs", "tmpfs") and not t.startswith(("/dev/", "/proc/", "/sys/")):
        lines.append(f"SD {t} ({src} on {mnt}, {fs})")
    else:
        lines.append(f"OK {fs} {t}")
open(out, "w").write("\n".join(lines) + "\n")
PY
  ) &
}

# Swap at a point of the run (go-session0-logging 3.2): /proc/swaps and the swap lines of /proc/meminfo.
# The board and the agent around a run (go-step4-lab-session 5: the board's CPU and memory with the agent running; the
# agent's process without root: it runs as this user). Writes OUT: uptime, clk_tck, the /proc/stat cpu line, loadavg,
# MemAvailable, and for the newest MicroXRCEAgent process its pid, /proc/PID/stat after the comm field, and VmRSS.
# Read-only; analyze_step4.py reads proc_before.txt and proc_after.txt.
step4_proc_snapshot() {   # OUT
  local pid
  { echo "uptime $(cat /proc/uptime)"; echo "clk_tck $(getconf CLK_TCK)"; grep '^cpu ' /proc/stat;
    echo "loadavg $(cat /proc/loadavg)"; echo "memavailable_kb $(awk '/^MemAvailable:/ {print $2}' /proc/meminfo)"
    pid=$(pgrep -n -f '[M]icroXRCEAgent|[m]icro-xrce-dds-agent')
    if [ -n "$pid" ] && [ -r "/proc/$pid/stat" ]; then
      echo "agent_pid $pid"
      echo "agent_stat $(sed 's/^.*) //' "/proc/$pid/stat")"
      echo "agent_rss_kb $(awk '/^VmRSS:/ {print $2}' "/proc/$pid/status")"
    fi; } > "$1" 2>/dev/null
}

step4_swaps() {   # OUT LABEL
  { echo "== $2 $(date +%H:%M:%S)"; cat /proc/swaps; grep -E '^Swap(Total|Free|Cached):' /proc/meminfo; } >> "$1"
}
