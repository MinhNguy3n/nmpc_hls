#!/bin/bash
# The supervisor and failsafe desk test's SITL rehearsal (go-cube-supervisor-desk 2.8, 2026-12-11), ON THE PC, one
# Gazebo session per test, one at a time (the capped container of run_px4.sh; the RTF is the world file's, 0.5).
# Label: SIL (Gazebo SITL, x500_est_mocap, emulated mocap): the desk test's sequences with the moving simulated
# vehicle, the C++ node (the Jazzy build, the step-4 flags without --dry) against the PC's W8 C-model server.
#   bash app/x500/sitl/sup_sil.sh [T1 T2 T3 T4]
# Per test: arena_session.sh with SUP_TEST (sitl/sup_inject.py injects outside the node and holds the session until
# PX4 disarms; sitl/sup_check.py checks the sequence). Output: ~/nmpc_sim/logs/x500_sitl/supsil_<T>_<time>/.
# Not run while Vivado, xsim or another container runs (run_px4.sh refuses too); no offline job alongside.
set -uo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
RUN=$HERE/../docker/run_px4.sh
LOGS=$HOME/nmpc_sim/logs/x500_sitl
TESTS=("$@"); [ ${#TESTS[@]} = 0 ] && TESTS=(T1 T2 T3 T4)
[ -x "$HOME/nmpc_sim/x500_cpp/build_jazzy/x500_node" ] || { echo "build x500_node for Jazzy first"; exit 1; }
for T in "${TESTS[@]}"; do
  case "$T" in T1|T2|T3|T4) ;; *) echo "unknown test $T"; exit 1 ;; esac
  if docker ps --format '{{.Names}}' | grep -qx nmpc-px4 || pgrep -f '[v]ivado|[v]itis|[x]sim|[c]sim' >/dev/null; then
    echo "REFUSED: a container or an HLS/Vivado job runs; start this after it ends"; exit 1
  fi
  echo "=== $(date +%H:%M:%S) supsil $T"
  STAGE=supsil TAG=$T MODE=px4cl REF=R1 SEED=6 WEIGHTS=8 MODEL=x500_est_mocap PX4CL_POINT=x500_est_h0 REF_START=1 \
    STATE_EST=n2b NODE_ARGS="--charge-fixed 0.042" NODE_IMPL=cpp CPP_SOLVER=8 SUP_TEST=$T \
    timeout 1500 "$RUN" arena < /dev/null 2>&1 | grep -E "phase|supervisor|done:|exit code|SUP CHECK|already running|job is running|not found" | cut -c1-200
  D=$(ls -dt "$LOGS"/supsil_"$T"_* 2>/dev/null | head -1)
  [ -n "$D" ] && { echo "    $D"; grep -E "PASS|FAIL" "$D/sup_check.txt" 2>/dev/null | sed 's/^/    /'; }
done
echo "supsil done $(date +%H:%M:%S)"
