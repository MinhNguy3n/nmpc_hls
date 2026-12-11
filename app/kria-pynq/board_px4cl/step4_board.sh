#!/bin/bash
# Real-link step 4 (props-off bench on TELEM2; docs/x500/step4_procedure.md), ON THE KV260, run by the user WITHOUT sudo
# once the agent (MicroXRCEAgent on the TELEM2 adapter) and the W8 server run:
#   bash ~/x500_hil/hilk/app/kria-pynq/board_px4cl/step4_board.sh smoke          one 60 s dry run, first (go-step4-lab 2.3)
#   bash ~/x500_hil/hilk/app/kria-pynq/board_px4cl/step4_board.sh runs [N] [S]   N dry runs of S s (default 3 of 300)
# Each run: x500_node --dry (the C++ node: NO vehicle_command publisher exists in dry mode; no arming, no Offboard
# request; setpoints stream at 50 Hz with timestamp 0 and a sequence number), on system time, against the W8 server,
# the C3N-F2 flags; then cpp_arena.py and step4_check.py. ROS 2 is restricted to this board (ROS_LOCALHOST_ONLY=1 and
# the localhost-only Fast DDS profile, given to the agent as well): no PC participant joins the vehicle's domain.
# Refuses unless: an agent runs; no bench_pub.py, hilk_runner.py, arena_node.py or other x500_node runs; the node
# binary's source stamp equals the staged sources (cpp_session_a.sh writes it); a W8 server listens (its address is
# read from the socket it listens on: one place, serve_px4cl.sh's BIND).
# Each node must print its dry-mode startup line within 5 s, or it is stopped (defence in depth).
# STOPS AT ONCE (no further run) on: a node exit other than 0, a vehicle_command count other than 0, a DDS decode
# error, PX4 armed or in Offboard, the vehicle's ID other than STEP4_SYSID (default 2), a PX4 topic received 0 times,
# or (smoke) the agent's UDP sockets bound beyond loopback. Send the output as it stands; no retries with changed
# settings.
# Output: ~/x500_hil/step4_runs/<mode>_<time>/run<N>/ and the folder's .tar.gz (copy it to the PC).
[ -f /opt/ros/humble/setup.bash ] && source /opt/ros/humble/setup.bash
[ -f ~/px4_ws/install/setup.bash ] && source ~/px4_ws/install/setup.bash
set -uo pipefail
MODE=${1:-}
case "$MODE" in
  smoke) RUNS=1; SECS=60; CHECK=smoke ;;
  runs)  RUNS=${2:-3}; SECS=${3:-300}; CHECK=run ;;
  *) echo "usage: step4_board.sh smoke | runs [N] [SECONDS]"; exit 1 ;;
esac
H=${STEP4_HOME:-$HOME/x500_hil}
A=${APP:-$H/hilk/app/x500}
K=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
BIN=${CPP_BIN:-$H/cpp_build/x500_node}
MODEL=${STEP4_MODEL-px4cl_x500_est_h0_W8_axis}      # (STEP4_MODEL= empty: the PC test against the C model only)
SYSID=${STEP4_SYSID:-2}
source "$K/step4_lib.sh"
export ROS_DOMAIN_ID=${STEP4_DOMAIN:-0} RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=1
export FASTRTPS_DEFAULT_PROFILES_FILE=$K/fastdds_localhost.xml
export ROS_LOG_DIR=/dev/shm/x500_roslog_$$          # (go-session0-logging 3.2) ROS 2's own log files off the SD card
[ -x "$BIN" ] || { echo "REFUSED: $BIN missing (build the C++ node: cpp_session_a.sh)"; exit 1; }
step4_check_stamp "$BIN" "$A" || exit 1
if [ "${STEP4_NO_AGENT_CHECK:-0}" != 1 ]; then       # (the PC test of this script only)
  pgrep -af '[M]icroXRCEAgent|[m]icro-xrce-dds-agent' >/dev/null \
    || { echo "REFUSED: no uXRCE-DDS agent runs (step 4 needs it on TELEM2)"; exit 1; }
fi
BUSY='[b]ench_pub.py|[h]ilk_runner.py|[a]rena_node.py|[x]500_node'
[ "${STEP4_NO_AGENT_CHECK:-0}" = 1 ] && BUSY='[h]ilk_runner.py|[a]rena_node.py|[x]500_node'   # (the PC test: bench_pub is PX4)
if pgrep -af "$BUSY" >/dev/null; then
  echo "REFUSED: bench_pub, hilk_runner, arena_node or another x500_node runs: stop it first"; exit 1
fi
step4_find_server "$MODEL" || exit 1
step4_shm_check 64 || exit 1
T=${MODE}_$(date +%Y%m%d_%H%M%S)
OUT=$H/step4_runs/$T
mkdir -p "$OUT"
{ uname -a; echo "mode $MODE runs $RUNS secs $SECS server $STEP4_SERVER expect sysid $SYSID";
  echo "ROS_DOMAIN_ID $ROS_DOMAIN_ID ROS_LOCALHOST_ONLY $ROS_LOCALHOST_ONLY profile $FASTRTPS_DEFAULT_PROFILES_FILE";
  echo "binary $BIN stamp $(cat "$BIN.src_sha256")"; pgrep -af '[M]icroXRCEAgent'; ss -uanp; } > "$OUT/env.txt" 2>&1
finish() {
  local ag; ag=$(ls -t /dev/shm/step4_agent_*.log 2>/dev/null | head -1)   # the agent's console so far (procedure)
  [ -n "$ag" ] && cp "$ag" "$OUT/" 2>/dev/null
  cp -r "$ROS_LOG_DIR" "$OUT/ros_log" 2>/dev/null
  rm -rf "${SHM:-/nonexistent}"; tar -C "$H/step4_runs" -czf "$H/step4_runs/$T.tar.gz" "$T"; echo "results: $H/step4_runs/$T.tar.gz"; exit "$1"; }
SHM=/dev/shm/x500_step4_$$
for i in $(seq 1 "$RUNS"); do
  D=$OUT/run$i
  mkdir -p "$D" "$SHM"
  echo "=== $(date +%H:%M:%S) $MODE: run $i of $RUNS, x500_node --dry for $SECS s"
  step4_sync 2                                  # (go-session0-fixes 2.4) dirty pages out before each run
  step4_io_start "$SHM/run$i.io.csv"
  step4_swaps "$D/swaps.txt" "before"
  step4_proc_snapshot "$D/proc_before.txt"     # (go-step4-lab-session 5) the board's CPU, the agent's CPU and RSS
  RM=(); [ -n "$MODEL" ] && RM=(--remote-model "$MODEL")
  # the node's console in /dev/shm during the run (copied into the run folder after it): no SD write on its paths
  step4_start_dry_node "$SHM/run$i.arena.log" "$BIN" --points-dir "$A/params/px4cl_points" --mode px4cl --ref R1 \
    --yaw-mode tangent --seed $((5 + i)) --weights 8 --px4cl-point x500_est_h0 --gt-off --remote "$STEP4_SERVER" \
    "${RM[@]}" --ref-start --state-est n2b --charge-fixed 0.042 --system-time --dry \
    --dry-duration "$SECS" --out "$D" || { step4_io_stop; cp "$SHM/run$i.arena.log" "$D/arena.log";
                                           echo "STOPPED (run $i): dry mode not confirmed"; finish 6; }
  step4_fd_snapshot "$STEP4_NODE_PID" "$((SECS / 2))" "$D/fd_midrun.txt" "$D/raw"
  wait "$STEP4_NODE_PID"; RC=$?
  step4_io_stop
  step4_proc_snapshot "$D/proc_after.txt"
  step4_swaps "$D/swaps.txt" "after"
  cp "$SHM/run$i.arena.log" "$D/arena.log"; cp "$SHM/run$i.io.csv" "$D/io.csv"
  step4_copy_server_csv "$D"
  echo "    node exit $RC ($(grep -o 'done: [a-z]*.*' "$D/arena.log" | tail -1 | cut -c1-80))"
  python3 -B "$A/sitl/cpp_arena.py" "$D" >> "$D/arena.log" 2>&1 || echo "    cpp_arena.py failed"
  python3 -B "$A/sitl/step4_check.py" "$D" --mode "$CHECK" --node-exit "$RC" --expect-sysid "$SYSID" \
    --json "$D/step4_check.json" | tee "$D/step4_check.txt"
  CK=${PIPESTATUS[0]}
  if [ "$MODE" = smoke ] && [ "${STEP4_NO_AGENT_CHECK:-0}" != 1 ]; then  # the agent on loopback only (go-step4-lab 2.3)
    step4_agent_sockets | tee -a "$D/step4_check.txt"
    [ "${PIPESTATUS[0]}" = 1 ] && CK=1
  fi
  if [ "$CK" != 0 ]; then
    echo "STOPPED at once (run $i of $RUNS): a check above failed. Send this output and the archive; no retries" \
         "with changed settings."
    finish 7
  fi
done
if [ "$MODE" = smoke ]; then
  echo "SMOKE RUN PASSED: go on with 'step4_board.sh runs' (procedure)"
else
  echo "ALL $RUNS RUNS PASSED their checks (now: the PX4 shell's 'uxrce_dds_client status' figures and the ULog)"
fi
finish 0
