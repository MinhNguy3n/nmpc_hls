#!/bin/bash
# Step-4 rehearsal, "session 0" (go-step4-lab 2.2), ON THE KV260 WITHOUT the Pixhawk, run by the user WITHOUT sudo
# once the W8 server runs (the server is the only sudo line, as always):
#   bash ~/x500_hil/hilk/app/kria-pynq/board_px4cl/step4_rehearsal.sh
# In order, stopping at the first failure:
#   1. cpp_session_a.sh: the read-only check, the build from the staged sources, the vectors, the link test, identity
#      on the board against the PATH Python (19 cases, pert_sysid2 included), and the binary's source stamp;
#   2. the stamp checked as step4_board.sh checks it; then `sync` and a 10 s wait (go-session0-fixes 2.4);
#   3. run A: a 120 s dry run of x500_node with step 4's flags against the live W8 server, its PX4 topics from
#      bench_pub.py (a recorded HIL W8 flight, R1 seed 6, looped; vehicle_status with system ID 2; a synthetic
#      timesync_status at 10 Hz; no mocap), both restricted to this board (ROS_LOCALHOST_ONLY=1 and
#      fastdds_localhost.xml); the node must confirm dry mode within 5 s; its console, bench_pub's log and a 1 Hz I/O
#      sampler (PSI io, nr_dirty, nr_writeback) in /dev/shm, copied into the run folder after it;
#   4. run B: the same with an SD write stress: `dd` of 1 GiB of zeros, conv=fsync, into ~/x500_hil/step4_stress.bin
#      from 10 s into the run (refused unless 3 GiB are free; the file is deleted after the run);
#   5. per run: step4_check.py --mode rehearsal (complete; vehicle_commands 0; no solver-thread error; missed ticks
#      <= 1 %; every subscription receives; dds_decode_errors 0; system ID 2; 50 Hz +-1 %; fixed-hover ticks 0 in the
#      bench odometry's window; the 12-08 gates over ALL ticks, unsolved = late: ready p99 <= 42 ms, late <= 1 %,
#      < 3 consecutive, d_node p99 <= 12 ms; the largest callback wall time <= 20 ms; the I/O maxima reported) and
#      the inputs-on-time rule (odometry >= 98 Hz, late p99 <= 5 ms), else INVALID;
#   6. run B is valid only if its stress showed: max(nr_dirty + nr_writeback) >= 10 x run A's and >= 25600 pages.
# Refuses if a uXRCE-DDS agent runs (the 6C must be unplugged), or a node, runner or bench_pub runs.
# Output: ~/x500_hil/step4_rehearsal_<time>/ (A/, B/, the session A archive) and its .tar.gz (one file to copy).
[ -f /opt/ros/humble/setup.bash ] && source /opt/ros/humble/setup.bash
[ -f ~/px4_ws/install/setup.bash ] && source ~/px4_ws/install/setup.bash
set -uo pipefail
H=${STEP4_HOME:-$HOME/x500_hil}
A=${APP:-$H/hilk/app/x500}
K=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
BIN=${CPP_BIN:-$H/cpp_build/x500_node}
MODEL=${STEP4_MODEL-px4cl_x500_est_h0_W8_axis}      # (STEP4_MODEL= empty: the PC test against the C model only)
SECS=${STEP4_REHEARSAL_S:-120}
source "$K/step4_lib.sh"
T=step4_rehearsal_$(date +%Y%m%d_%H%M%S)
O=$H/$T
mkdir -p "$O"
# (go-session0-logging 3.2) this script's own console in /dev/shm while it runs (a tee on the SD card can block),
# copied into the archive at the end
CON=/dev/shm/$T.console.txt
exec > >(tee -a "$CON") 2>&1
finish() {
  sleep 0.5; cp "$CON" "$O/console.txt" 2>/dev/null
  [ -n "${ROS_LOG_DIR:-}" ] && cp -r "$ROS_LOG_DIR" "$O/ros_log" 2>/dev/null
  tar -C "$H" -czf "$H/$T.tar.gz" "$T"; echo "results: $H/$T.tar.gz"; exit "$1"
}
step() { echo "=== $(date +%H:%M:%S) $*"; }

step "0. refusals"
if pgrep -af '[M]icroXRCEAgent|[m]icro-xrce-dds-agent|[m]icroxrce' >/dev/null; then
  echo "REFUSED: a uXRCE-DDS agent runs: the rehearsal is without the Pixhawk (unplug TELEM2, stop the agent)"; finish 1
fi
if pgrep -af '[b]ench_pub.py|[h]ilk_runner.py|[a]rena_node.py|[x]500_node' >/dev/null; then
  echo "REFUSED: bench_pub, hilk_runner, arena_node or an x500_node runs: stop it first"; finish 1
fi
step4_find_server "$MODEL" || finish 1
step4_shm_check 64 || finish 1

if [ "${STEP4_SKIP_SESSION_A:-0}" != 1 ]; then       # (the PC test of this script only)
  step "1. cpp_session_a.sh (build, identity: 19 cases, the source stamp; 15-30 min)"
  bash "$K/cpp_session_a.sh" 2>&1 | tee "$O/session_a.txt"
  RC=${PIPESTATUS[0]}
  SA=$(grep -o 'results: [^ ]*\.tar\.gz' "$O/session_a.txt" | tail -1 | cut -d' ' -f2)
  [ -n "$SA" ] && [ -f "$SA" ] && cp "$SA" "$O/"
  [ "$RC" = 0 ] || { echo "STOPPED: cpp_session_a.sh failed (exit $RC; its archive is included)"; finish 2; }
fi

step "2. the binary's source stamp"
step4_check_stamp "$BIN" "$A" || finish 3

step "3. sync and wait 10 s (session A's writes out of the page cache before the dry runs)"
step4_sync 10
export ROS_DOMAIN_ID=${STEP4_DOMAIN:-0} RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=1
export FASTRTPS_DEFAULT_PROFILES_FILE=$K/fastdds_localhost.xml
export ROS_LOG_DIR=/dev/shm/x500_roslog_$$          # ROS 2's own log files (rclcpp, rclpy) off the SD card
echo "ROS_DOMAIN_ID $ROS_DOMAIN_ID ROS_LOCALHOST_ONLY $ROS_LOCALHOST_ONLY profile $FASTRTPS_DEFAULT_PROFILES_FILE" \
  "server $STEP4_SERVER binary $BIN stamp $(cat "$BIN.src_sha256")" > "$O/env.txt"
IN=$A/params/bench/bench_hilw8_c3n_R1_seed6.npz
RM=(); [ -n "$MODEL" ] && RM=(--remote-model "$MODEL")      # (empty only in the PC test: the C model has none)
STRESS=$H/step4_stress.bin
SHM=/dev/shm/x500_step4_$$

# One 120 s dry run against bench_pub.py (go-session0-fixes 3): the node's console and the I/O sampler in /dev/shm
# (copied into the run folder after it), the server's CSV copied; STRESS=1: a background writer on the SD card, `dd` of
# 1 GiB of zeros with conv=fsync into $STRESS, started 10 s into the run, deleted after it. Sets RUN_RC.
dry_run() {   # NAME STRESS
  local name=$1 stress=$2 D=$O/$1 pub rc dd_pid=
  mkdir -p "$D" "$SHM"
  step4_sync 2
  python3 -u "$A/sitl/bench_pub.py" "$IN" --out "$D" --ready-file "$D/.ready" --sysid 2 --no-mocap --timesync 10 \
    --loop 3 > "$SHM/$name.bench_pub.log" 2>&1 &
  pub=$!
  for _ in $(seq 1800); do [ -f "$D/.ready" ] && break; kill -0 $pub 2>/dev/null || break; sleep 0.1; done
  if [ ! -f "$D/.ready" ]; then
    wait $pub; cp "$SHM/$name.bench_pub.log" "$D/bench_pub.log"; tail -3 "$D/bench_pub.log"
    echo "STOPPED: bench_pub refused or failed (log above)"; RUN_RC=4; return
  fi
  step4_io_start "$SHM/$name.io.csv"
  step4_swaps "$D/swaps.txt" "before"
  step4_start_dry_node "$SHM/$name.arena.log" "$BIN" --points-dir "$A/params/px4cl_points" --mode px4cl --ref R1 \
    --yaw-mode tangent --seed 6 --weights 8 --px4cl-point x500_est_h0 --gt-off --remote "$STEP4_SERVER" \
    "${RM[@]}" --ref-start --state-est n2b --charge-fixed 0.042 --system-time --dry \
    --dry-duration "$SECS" --out "$D" || { kill -INT $pub; wait $pub; step4_io_stop; cp "$SHM/$name.arena.log" "$D/arena.log"; RUN_RC=5; return; }
  step4_fd_snapshot "$STEP4_NODE_PID" "$((SECS / 2))" "$D/fd_midrun.txt" "$D/raw"
  if [ "$stress" = 1 ]; then  # (go-session0-logging 4) dd's own status, bytes, monotonic times, device and free space
    ( sleep 10
      free0=$(df --output=avail -B1 "$H" | tail -1 | tr -d ' ')
      dev=$(df --output=source,target "$H" | tail -1)
      m0=$(python3 -c 'import time; print(time.monotonic())')
      echo "    $(date +%H:%M:%S) SD write stress: dd 1 GiB, conv=fsync -> $STRESS ($dev)"
      dd if=/dev/zero of="$STRESS" bs=1M count=1024 conv=fsync 2> "$SHM/$name.dd.txt"; ddrc=$?
      m1=$(python3 -c 'import time; print(time.monotonic())')
      bytes=$(grep -o '^[0-9]* bytes' "$SHM/$name.dd.txt" | cut -d' ' -f1)
      tail -1 "$SHM/$name.dd.txt"
      printf '{"rc": %s, "bytes": %s, "mono_start": %s, "mono_end": %s, "device_mount": "%s", "free_before_bytes": %s}\n' \
        "$ddrc" "${bytes:-0}" "$m0" "$m1" "$dev" "$free0" > "$D/dd.json" ) &
    dd_pid=$!
  fi
  wait "$STEP4_NODE_PID"; rc=$?
  kill -INT $pub 2>/dev/null; wait $pub
  [ -n "$dd_pid" ] && { wait "$dd_pid"; rm -f "$STRESS"; echo "    stress file deleted"; }
  step4_io_stop
  step4_swaps "$D/swaps.txt" "after"
  cp "$SHM/$name.arena.log" "$D/arena.log"; cp "$SHM/$name.bench_pub.log" "$D/bench_pub.log"; cp "$SHM/$name.io.csv" "$D/io.csv"
  step4_copy_server_csv "$D"
  echo "    node exit $rc ($(grep -o 'done: [a-z]*.*' "$D/arena.log" | tail -1 | cut -c1-80))"
  tail -1 "$D/bench_pub.log"
  python3 -B "$A/sitl/cpp_arena.py" "$D" >> "$D/arena.log" 2>&1 || echo "    cpp_arena.py failed"
  python3 - "$D/bench_pub.json" <<'PY' | tee "$D/inputs_check.txt"
import json, sys
try:
    od = json.load(open(sys.argv[1]))["sent"]["odom"]
except (OSError, KeyError, ValueError) as e:
    print(f"    FAIL inputs on time: no bench_pub.json ({e})"); sys.exit(1)
ok = od["rate_hz"] >= 98.0 and (od.get("late_ms_p99") or 1e9) <= 5.0
print(f"    {'PASS' if ok else 'FAIL'} inputs on time: odometry {od['rate_hz']:.1f} Hz, late p99 {od['late_ms_p99']:.2f} ms"
      + ("" if ok else " -> INVALID RUN (the inputs, not the node)"))
sys.exit(0 if ok else 1)
PY
  local in_ok=${PIPESTATUS[0]}
  python3 -B "$A/sitl/step4_check.py" "$D" --mode rehearsal --node-exit "$rc" --expect-sysid 2 --charge-ms 42 \
    --json "$D/step4_check.json"
  local ck=$?
  if [ "$in_ok" != 0 ]; then RUN_RC=8; elif [ "$ck" != 0 ]; then RUN_RC=9; else RUN_RC=0; fi
}

step "4. run A: $SECS s dry run against bench_pub.py (system ID 2, timesync 10 Hz, no mocap; localhost-only)"
dry_run A 0
case $RUN_RC in
  0) ;;
  8) echo "REHEARSAL INVALID: run A's inputs did not run on time"; finish 8 ;;
  *) echo "REHEARSAL FAILED in run A (send the archive)"; finish "$RUN_RC" ;;
esac

step "5. run B: the same, with an SD write stress (dd 1 GiB, conv=fsync, from 10 s)"
FREE=$(df --output=avail -B1 "$H" | tail -1)
if [ "$FREE" -lt $((3 * 1024 * 1024 * 1024)) ]; then
  echo "REFUSED: run B needs 3 GiB free on the card ($H has $((FREE / 1024 / 1024)) MiB)"; finish 10
fi
dry_run B 1
B_RC=$RUN_RC
# Run B's validity (fixed before any data, go-session0-fixes 3): the stress must show: B's maximum of
# nr_dirty + nr_writeback >= 10 x run A's maximum and >= 25600 pages (100 MiB at 4 KiB pages). Else INVALID.
python3 - "$O/A/io.csv" "$O/B/io.csv" "$O/B/dd.json" "$O/B/stages.npz" <<'PY' | tee "$O/stress_validity.txt"
import csv, json, sys
import numpy as np
def mx(f):
    try:
        return max(float(r["dirty_plus_writeback"]) for r in csv.DictReader(open(f)))
    except (OSError, ValueError, KeyError):
        return None
a, b = mx(sys.argv[1]), mx(sys.argv[2])
ok1 = a is not None and b is not None and b >= 10 * a and b >= 25600
print(f"    {'PASS' if ok1 else 'FAIL'} run B's stress took effect: max nr_dirty+nr_writeback A {a}, B {b} pages "
      "(B >= 10 x A and >= 25600)")
try:                                   # (go-session0-logging 4) the dd itself: its status, its bytes, its overlap
    d = json.load(open(sys.argv[3]))
    st = np.load(sys.argv[4])["a"]
    s0, s1 = float(st[0, 1]), float(st[-1, 1])                 # the scored interval: the first and last tick
    ov = min(s1, d["mono_end"]) - max(s0, d["mono_start"])
    ok2 = d["rc"] == 0 and d["bytes"] >= 1 << 30 and ov > 0
    print(f"    {'PASS' if ok2 else 'FAIL'} the dd: exit {d['rc']}, {d['bytes']} bytes (>= {1 << 30}), "
          f"{d['mono_end'] - d['mono_start']:.1f} s, overlap with the run's ticks {ov:.1f} s; {d['device_mount']}, "
          f"{d['free_before_bytes'] / 2**30:.1f} GiB free before")
except Exception as e:                 # noqa: BLE001
    ok2 = False
    print(f"    FAIL the dd: its record is missing or unreadable ({e})")
sys.exit(0 if ok1 and ok2 else 1)
PY
STRESS_OK=${PIPESTATUS[0]}
rm -rf "${SHM:?}"
if [ "$B_RC" = 8 ]; then echo "REHEARSAL INVALID: run B's inputs did not run on time"; finish 8; fi
if [ "$STRESS_OK" != 0 ]; then echo "REHEARSAL INVALID: run B's stress did not take effect (not passed)"; finish 11; fi
if [ "$B_RC" != 0 ]; then echo "REHEARSAL FAILED in run B (run A passed): STOP with the stall report"; finish 12; fi
echo "REHEARSAL PASSED: build, identity, stamp, localhost-only DDS for the node, dry mode, the solve chain, runs A and B"
finish 0
