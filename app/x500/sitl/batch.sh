#!/bin/bash
# Run arena sessions one after another (host side). SITL only.
#   app/x500/sitl/batch.sh SPEC_FILE
# SPEC_FILE: one run per line: STAGE TAG MODE REF SEED LEAD_S [WEIGHTS [REFSTART [STATEEST]]]   (# comments allowed;
# REFSTART 1 = arena_node --ref-start, (c) C3/C4; STATEEST node|n2b = --state-est, N1; 2026-12-05)
# 10th column EXTRA (2026-12-06, delay-stress SIL): the name of an args file sitl/specs/args/EXTRA.args whose flags are
# appended to arena_node (NODE_ARGS; '#' comments allowed); "-" or empty = none. The file is copied into the run log.
# MODEL (env, 2026-12-02): the arena model for every run of the batch; default x500_sniff_mocap (the mockup).
# PX4CL_POINT (env, 2026-12-04): the PX4CL model point for px4cl runs; default mockup_s5a (S5b/S6).
# REMOTE (env, 2026-12-05, H2): HOST:PORT of px4cl_server.py on the KV260; px4cl runs then solve on the board (HIL).
# NODE_IMPL=cpp CPP_SOLVER=W (env, 2026-12-09, go-cpp-node 2.3): the C++ node with a PC-side link server (arena_session.sh).
# Before each run: wait until (1) no container named nmpc-px4 exists at all (also one still being removed) and
# (2) no Vivado/Vitis/xsim/csim process runs (bracketed patterns: they cannot match this script or pgrep itself).
# A run whose folder already holds arena.json is skipped (resume) -- only with RESUME=1; without it the batch refuses
# to start when any of its stage/tag names has runs already (2026-12-10). A run that produced no arena.json (refused before
# start) is retried after the wait, up to 3 times; every attempt is logged.
set -uo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
RUN=$HERE/../docker/run_px4.sh
LOGS=$HOME/nmpc_sim/logs/x500_sitl
SPEC=${1:?spec file}

wait_clear() {
  local n=0
  while true; do
    if docker ps -a --format '{{.Names}}' | grep -qx nmpc-px4; then n=0
    elif pgrep -f '[v]ivado|[v]itis|[x]sim|[c]sim' >/dev/null; then n=0
    else n=$((n + 1)); fi
    [ "$n" -ge 2 ] && return 0
    sleep 15
  done
}

# (2026-12-10, go-step4-readiness 1) a stage name in use: refuse the whole batch unless RESUME=1 (then the runs with an
# arena.json are skipped, as before). The 12-07 diagnostic "hilkC" made a later block skip its R1 seed 6 silently.
if [ "${RESUME:-0}" != 1 ]; then
  USED=$(grep -vE '^\s*(#|$)' "$SPEC" | while read -r ST TG _; do ls -d "$LOGS/${ST}_${TG}"_*/arena.json 2>/dev/null; done)
  if [ -n "$USED" ]; then
    echo "REFUSED: runs of these stage/tag names exist already (pick an unused stage name, or RESUME=1 to continue):"
    echo "$USED" | sed 's|/arena.json||' | head -20
    exit 5
  fi
fi
# 2026-12-26 (NMPC 2027 RTF check): WORLD (env, default arena_7x8 = RTF 0.5) selects the arena world at launch; the
# per-run timeout (1500 s at RTF 0.5) scales with 0.5 / RTF, since a slower world stretches the run in wall time.
WORLD=${WORLD:-arena_7x8}
case "$WORLD" in
  arena_7x8) RUN_TIMEOUT=1500 ;; arena_7x8_rtf0p25) RUN_TIMEOUT=3000 ;;
  arena_7x8_rtf0p1) RUN_TIMEOUT=7500 ;; arena_7x8_rtf0p05) RUN_TIMEOUT=15000 ;;
  *) echo "WORLD=$WORLD: not an arena world"; exit 2 ;;
esac
grep -vE '^\s*(#|$)' "$SPEC" | while read -r STAGE TAG MODE REF SEED LEAD WEIGHTS REFSTART STATEEST EXTRA; do
  WEIGHTS=${WEIGHTS:-1}
  NODE_ARGS=""
  if [ -n "${EXTRA:-}" ] && [ "$EXTRA" != "-" ]; then
    AF="$HERE/specs/args/$EXTRA.args"
    [ -f "$AF" ] || { echo "missing $AF: skipping $TAG"; continue; }
    NODE_ARGS=$(grep -vE '^\s*(#|$)' "$AF" | tr '\n' ' ')
    echo "    args $EXTRA: $NODE_ARGS"
  fi
  if ls -d "$LOGS/${STAGE}_${TAG}"_*/arena.json >/dev/null 2>&1; then
    echo "skip $STAGE $TAG (done)"; continue
  fi
  for attempt in 1 2 3; do
    wait_clear
    # HIL-K (2026-12-07, go-rtt-diagnostic-session 3.4): the board's runner must be visible before Gazebo starts
    if [ "${HILK:-0}" = 1 ] && ! "$HERE/hilk_visible.sh" 12; then
      echo "=== $(date +%H:%M:%S) RUNNER NOT VISIBLE: no /hilk/status publisher or /hilk/run_cmd subscriber from the"
      echo "    board (start hilk_start.sh on the KV260; check the PC's firewall rule for 10.42.0.0/24). Batch stopped"
      echo "    before $STAGE $TAG; no Gazebo started."
      exit 4
    fi
    echo "=== $(date +%H:%M:%S) $STAGE $TAG mode $MODE ref $REF seed $SEED lead $LEAD (attempt $attempt)"
    STAGE=$STAGE TAG=$TAG MODE=$MODE REF=$REF SEED=$SEED LEAD=$LEAD WEIGHTS=$WEIGHTS MODEL=${MODEL:-x500_sniff_mocap} PX4CL_POINT=${PX4CL_POINT:-mockup_s5a} REMOTE=${REMOTE:-} REMOTE_MODEL=${REMOTE_MODEL:-} REF_START=${REFSTART:-0} STATE_EST=${STATEEST:-node} NODE_ARGS="$NODE_ARGS" HILK=${HILK:-0} HILK_CHECK=${HILK_CHECK:-0} GT_OFF=${GT_OFF:-0} CLOCK_RELAY=${CLOCK_RELAY:-0} NODE_IMPL=${NODE_IMPL:-python} CPP_SOLVER=${CPP_SOLVER:-} RECORD_CAMS=${RECORD_CAMS:-0} GPU=${GPU:-0} PX4_SYSID=${PX4_SYSID:-} CPP_NODE_BIN=${CPP_NODE_BIN:-} WORLD=$WORLD timeout "$RUN_TIMEOUT" "$RUN" arena < /dev/null 2>&1 \
      | grep -E "done:|exit code|already running|job is running|not found" | cut -c1-240
    if ls -d "$LOGS/${STAGE}_${TAG}"_*/arena.json >/dev/null 2>&1; then break; fi
    echo "    no arena.json: not started or aborted; retrying after the wait"
  done
done
echo "batch done $(date +%H:%M:%S)"
