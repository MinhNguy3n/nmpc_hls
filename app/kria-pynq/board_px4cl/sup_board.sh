#!/bin/bash
# Supervisor and failsafe desk test (go-cube-supervisor-desk, 2026-12-11; docs/x500/step4_procedure.md, "Supervisor and
# failsafe desk test"), ON THE KV260, run by the user WITHOUT sudo, ONE TEST PER CALL, once the agent (TELEM2) and the
# W8 server run:
#   bash ~/x500_hil/hilk/app/kria-pynq/board_px4cl/sup_board.sh T0|T1|T2|T3|T4
# Label: bench, CubePilot Cube Orange+ on the desk, no motors or ESCs, PX4 v1.17.0: supervisor and failsafe desk test.
# THE NODE ARMS THE CUBE in this script (its normal mode, no --dry; the same code path that will fly). Nothing may be
# connected to the Cube's MAIN or AUX outputs. The abort: QGroundControl's disarm (MAVLink console: commander disarm -f)
# or unplugging the Cube's power.
# Each test: desk_mocap.py (the fixed external-vision pose, the only position source) starts first and runs 10 s, then
# the node (the step-4 flags without --dry), then the injection, all outside the node:
#   T0  pose desk (z = 0, the takeoff never settles): no injection; the node's takeoff failure after 30 s
#   T1  pose start (5 cm below the start point): no injection; the baseline, 40 s of active, land, complete
#   T2  pose start; desk_mocap cuts both topics for 3 s, 10 s into active (the anchor: the node's "phase active")
#   T3  pose start; the node is SIGKILLed 10 s into active (PX4's own offboard-loss failsafe)
#   T4  pose start; 10 s into active the script asks the user to force-disarm in the MAVLink console
# After the node: desk_mocap keeps the pose until PX4 reports disarmed (at most 60 s), then 3 s more, and stops.
# Refuses unless: an agent runs; no other node, bench_pub, hilk_runner or desk_mocap runs; the node binary's stamp
# equals the staged sources; a W8 server listens; PX4 is DISARMED with a valid local position after desk_mocap's 10 s.
# STOPS (exit 7) if the sequence check (sup_check.py) fails, or PX4 is still armed 60 s after the node ended: then
# force-disarm (commander disarm -f) and send the output; no retries with changed settings.
# Output: ~/x500_hil/sup_runs/<test>_<time>/ and its .tar.gz (copy it to the PC).
[ -f /opt/ros/humble/setup.bash ] && source /opt/ros/humble/setup.bash
[ -f ~/px4_ws/install/setup.bash ] && source ~/px4_ws/install/setup.bash
set -uo pipefail
TEST=${1:-}
case "$TEST" in
  T0) POSE=desk ;;
  T1|T2|T3|T4) POSE=start ;;
  *) echo "usage: sup_board.sh T0|T1|T2|T3|T4 (one test per call)"; exit 1 ;;
esac
H=${SUP_HOME:-$HOME/x500_hil}
A=${APP:-$H/hilk/app/x500}
K=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
BIN=${CPP_BIN:-$H/cpp_build/x500_node}
MODEL=${STEP4_MODEL-px4cl_x500_est_h0_W8_axis}
AFTER_ACTIVE_S=${SUP_AFTER_ACTIVE_S:-10}          # the injection, this many s after the node's "phase active"
source "$K/step4_lib.sh"
export ROS_DOMAIN_ID=${STEP4_DOMAIN:-0} RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=1
export FASTRTPS_DEFAULT_PROFILES_FILE=$K/fastdds_localhost.xml
export ROS_LOG_DIR=/dev/shm/x500_roslog_sup_$$
[ -x "$BIN" ] || { echo "REFUSED: $BIN missing"; exit 1; }
step4_check_stamp "$BIN" "$A" || exit 1
if [ "${SUP_NO_AGENT_CHECK:-0}" != 1 ]; then          # (the PC test of this script only)
  pgrep -af '[M]icroXRCEAgent|[m]icro-xrce-dds-agent' >/dev/null \
    || { echo "REFUSED: no uXRCE-DDS agent runs (the test needs it on TELEM2)"; exit 1; }
fi
if pgrep -af '[b]ench_pub.py|[h]ilk_runner.py|[a]rena_node.py|[x]500_node|[d]esk_mocap.py' >/dev/null; then
  echo "REFUSED: bench_pub, hilk_runner, arena_node, desk_mocap or another x500_node runs: stop it first"; exit 1
fi
step4_find_server "$MODEL" || exit 1
step4_shm_check 64 || exit 1
T=${TEST}_$(date +%Y%m%d_%H%M%S)
OUT=$H/sup_runs/$T
D=$OUT/run1
SHM=/dev/shm/x500_sup_$$
mkdir -p "$D/mocap" "$SHM"
STATE=$SHM/desk_mocap.state
mark() { echo "$(date +%s.%N) $*" >> "$D/sup_events.txt"; echo "    $(date +%H:%M:%S) $*"; }
{ uname -a; echo "test $TEST pose $POSE server $STEP4_SERVER after_active_s $AFTER_ACTIVE_S"
  echo "ROS_DOMAIN_ID $ROS_DOMAIN_ID ROS_LOCALHOST_ONLY $ROS_LOCALHOST_ONLY profile $FASTRTPS_DEFAULT_PROFILES_FILE"
  echo "binary $BIN stamp $(cat "$BIN.src_sha256")"; pgrep -af '[M]icroXRCEAgent'; ss -uanp; } > "$OUT/env.txt" 2>&1
MPID=; NPID=
finish() {
  [ -n "$NPID" ] && kill -INT "$NPID" 2>/dev/null
  [ -n "$MPID" ] && { kill -TERM "$MPID" 2>/dev/null; wait "$MPID" 2>/dev/null; }
  cp "$SHM/node.log" "$D/arena.log" 2>/dev/null; cp "$SHM/desk_mocap.log" "$D/mocap/desk_mocap.log" 2>/dev/null
  local ag; ag=$(ls -t /dev/shm/step4_agent_*.log 2>/dev/null | head -1); [ -n "$ag" ] && cp "$ag" "$OUT/"
  cp -r "$ROS_LOG_DIR" "$OUT/ros_log" 2>/dev/null
  rm -rf "$SHM"; mkdir -p "$H/sup_runs"; tar -C "$H/sup_runs" -czf "$H/sup_runs/$T.tar.gz" "$T"
  echo "results: $H/sup_runs/$T.tar.gz"; exit "$1"; }
trap 'echo "STOPPED: interrupted"; finish 8' INT TERM
state() { cat "$STATE" 2>/dev/null; }

# 1. the pose source first: PX4's EKF needs it before the node arms anything
CUT=(); [ "$TEST" = T2 ] && CUT=(--cut "$AFTER_ACTIVE_S:3")
PDESC=$([ "$POSE" = start ] && echo "5 cm below the start point" || echo "on the desk, z = 0")
echo "=== $(date +%H:%M:%S) $TEST: desk_mocap, pose $POSE ($PDESC), 50 Hz"
python3 -u -B "$A/desk_mocap.py" --pose "$POSE" --rate 50 --anchor signal "${CUT[@]}" --out "$D/mocap" \
  --state-file "$STATE" --max-s 600 > "$SHM/desk_mocap.log" 2>&1 &
MPID=$!
mark "desk_mocap started (pid $MPID)"
sleep 10
kill -0 "$MPID" 2>/dev/null || { echo "STOPPED: desk_mocap exited"; tail -5 "$SHM/desk_mocap.log"; finish 6; }
S=$(state); echo "    PX4 before the node: ${S:-no status received}"
case "$S" in
  *"arming 1 "*"lpos_invalid 0 "*) ;;
  *) echo "REFUSED: PX4 must be disarmed (arming 1) with a valid local position (lpos_invalid 0) after desk_mocap's" \
          "10 s; state: ${S:-none}. Nothing was armed; check EKF2_EV_CTRL / EKF2_HGT_REF (procedure)"; finish 1 ;;
esac
# 2. the node, in its normal mode (it requests Offboard and arms)
echo "=== $(date +%H:%M:%S) $TEST: x500_node (normal mode: Offboard, ARM, takeoff ... land)"
mark "node start"
"$BIN" --points-dir "$A/params/px4cl_points" --mode px4cl --ref R1 --yaw-mode tangent --seed 6 --weights 8 \
  --px4cl-point x500_est_h0 --gt-off --remote "$STEP4_SERVER" ${MODEL:+--remote-model "$MODEL"} --ref-start \
  --state-est n2b --charge-fixed 0.042 --system-time --out "$D" > "$SHM/node.log" 2>&1 &
NPID=$!
# 3. the anchor and the injection
ACTIVE=0
while kill -0 "$NPID" 2>/dev/null; do
  if [ "$ACTIVE" = 0 ] && grep -q "phase active" "$SHM/node.log"; then
    ACTIVE=1; kill -USR1 "$MPID"; mark "node phase active seen; desk_mocap anchored"
    if [ "$TEST" = T3 ] || [ "$TEST" = T4 ]; then
      sleep "$AFTER_ACTIVE_S"
      if [ "$TEST" = T3 ]; then kill -KILL "$NPID" 2>/dev/null; mark "node killed (SIGKILL)"; fi
      if [ "$TEST" = T4 ]; then
        mark "disarm prompted"
        echo "    >>> NOW, in QGroundControl's MAVLink console:   commander disarm -f   <<<"
      fi
    fi
  fi
  sleep 0.1
done
wait "$NPID" 2>/dev/null; RC=$?; NPID=
mark "node exit $RC"
echo "    node: $(grep -o 'done: [a-z]*.*' "$SHM/node.log" | tail -1 | cut -c1-120)"
# 4. PX4's side: the pose stays until PX4 reports disarmed
for _ in $(seq 600); do case "$(state)" in *"arming 1 "*) break ;; esac; sleep 0.1; done
S=$(state); mark "PX4 after the node: $S"
case "$S" in
  *"arming 1 "*) sleep 3 ;;
  *) echo "STOPPED: PX4 still armed 60 s after the node ended ($S). Force-disarm now (MAVLink console: commander" \
          "disarm -f), then send this output; no retries with changed settings."; finish 7 ;;
esac
kill -TERM "$MPID" 2>/dev/null; wait "$MPID" 2>/dev/null; MPID=
cp "$SHM/node.log" "$D/arena.log"; cp "$SHM/desk_mocap.log" "$D/mocap/desk_mocap.log"
[ -f "$D/node_summary.json" ] && { python3 -B "$A/sitl/cpp_arena.py" "$D" >> "$D/arena.log" 2>&1 || echo "    cpp_arena.py failed"; }
python3 -B "$A/sitl/sup_check.py" "$D" --test "$TEST" --json "$D/sup_check.json" | tee "$D/sup_check.txt"
CK=${PIPESTATUS[0]}
if [ "$CK" != 0 ]; then
  echo "STOPPED: $TEST's sequence differs from the expectation. End the session; send this output and the archive;" \
       "no retries with changed settings."
  finish 7
fi
echo "$TEST PASSED its sequence (next: the next test of the sheet, or the copies and the ULog)"
finish 0
