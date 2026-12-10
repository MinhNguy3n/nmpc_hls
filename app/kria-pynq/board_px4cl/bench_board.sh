#!/bin/bash
# The vehicle-rate bench (2026-12-07, go-callbacks-vehicle-bench section 3), run by the user ON THE BOARD:
#   bash ~/x500_hil/hilk/app/kria-pynq/board_px4cl/bench_board.sh baseline|opt2|one REF SEED [NODE_ARGS]
#     baseline   the current node (no --lean-callbacks): R1 seed 6, R2 seed 6 (gates reported, not used to stop)
#     opt2       the option-2 node (--lean-callbacks): R1 seed 6, R2 seed 6, R1 seed 7 (each must pass every gate)
#     val42      the charge validation (go-charge46-hilk 3.1): --lean-callbacks, --charge-fixed 0.042, R2 seed 7, R1 seed 8,
#                R2 seed 8 (inputs not used to set the value); gates at 42 ms; each must pass
#     one        one run: REF SEED, with NODE_ARGS added (CHARGE=s overrides the 0.037 solve charge)
#     cpp        (go-cpp-board 3.3) the C++ node (x500_node, built in ~/x500_hil/cpp_build; CPP_BIN overrides) with the
#                same flags, --charge-fixed 0.042, all six inputs (R1, R2 x seeds 6-8); then cpp_arena.py (the Python
#                node's layout); gates at 42 ms; each must pass. cppone REF SEED: one C++ run
# The node (arena_node.py) runs under real rclpy on system time (--system-time, no /clock), live against the W8
# server (serve_px4cl.sh overlay-px4cl-w8 must be running), with the HIL-K arguments and the fixed charge. Its inputs:
# bench_pub.py on this board (odometry 100 Hz, local position 50 Hz, status, failsafe, land detected; a recorded HIL
# W8 flight played at RTF 1, re-stamped to this clock) and the PC's bench_mocap.py (mocap pose 100 Hz over the cable).
# Its setpoints go to /fmu/in/* where only bench_pub.py's sink counts them: no PX4, no plant, nothing flies.
# Refuses if a uXRCE-DDS agent, Gazebo, an arena_node or hilk_runner runs, or the server is not the W8 one;
# bench_pub.py also refuses if any /fmu/in/* subscriber is visible on the network.
# Results: ~/x500_hil/bench_runs/<mode>_<time>/ and <mode>_<time>.tar.gz. About 1.5 min per run.
# (PC dry run: APP=<repo>/app/x500 SERVER=127.0.0.1:PORT EXPECT_MODEL= OUTROOT=<dir> bash bench_board.sh ...)
# (2026-12-07, after board session 1) the ROS environment as hilk_start.sh sets it: Humble + px4_ws, ROS_DOMAIN_ID 42
# (the PC's bench_mocap.sh), Fast DDS, not localhost-only; BENCH_DOMAIN / BENCH_LOCALHOST for the PC dry run
[ -f /opt/ros/humble/setup.bash ] && source /opt/ros/humble/setup.bash
[ -f ~/px4_ws/install/setup.bash ] && source ~/px4_ws/install/setup.bash
export ROS_DOMAIN_ID=${BENCH_DOMAIN:-42} RMW_IMPLEMENTATION=rmw_fastrtps_cpp
if [ "${BENCH_LOCALHOST:-0}" = 1 ]; then export ROS_LOCALHOST_ONLY=1; else unset ROS_LOCALHOST_ONLY; fi
set -uo pipefail
MODE=${1:-}
case "$MODE" in
  baseline) RUNS=("R1 6" "R2 6"); EXTRA=""; CHARGE=0.037 ;;
  opt2)     RUNS=("R1 6" "R2 6" "R1 7"); EXTRA="--lean-callbacks"; CHARGE=0.037 ;;
  val42)    RUNS=("R2 7" "R1 8" "R2 8"); EXTRA="--lean-callbacks"; CHARGE=0.042 ;;   # (go-charge46-hilk 3.1)
  one)      RUNS=("${2:?REF} ${3:?SEED}"); EXTRA="${4:-}"; CHARGE=${CHARGE:-0.037} ;;
  cpp)      RUNS=("R1 6" "R2 6" "R1 7" "R2 7" "R1 8" "R2 8"); EXTRA="--lean-callbacks"; CHARGE=0.042 ;;  # go-cpp-board 3.3
  cppone)   RUNS=("${2:?REF} ${3:?SEED}"); EXTRA="--lean-callbacks ${4:-}"; CHARGE=${CHARGE:-0.042} ;;
  *) echo "usage: bench_board.sh baseline|opt2|val42|one|cpp|cppone REF SEED [NODE_ARGS]"; exit 1 ;;
esac
NODE_IMPL=python; case "$MODE" in cpp|cppone) NODE_IMPL=cpp ;; esac
CPP_BIN=${CPP_BIN:-$HOME/x500_hil/cpp_build/x500_node}
APP=${APP:-$HOME/x500_hil/hilk/app/x500}
SERVER=${SERVER:-10.42.0.29:5760}
EXPECT_MODEL=${EXPECT_MODEL-px4cl_x500_est_h0_W8_axis}
OUTROOT=${OUTROOT:-$HOME/x500_hil/bench_runs}
[ -f "$APP/sitl/bench_pub.py" ] || { echo "missing $APP/sitl/bench_pub.py: stage first (stage_hilk.sh)"; exit 1; }
if [ "$NODE_IMPL" = cpp ] && [ ! -x "$CPP_BIN" ]; then echo "missing $CPP_BIN: build the C++ node first"; exit 1; fi
if pgrep -af '[M]icroXRCEAgent|[m]icro-xrce-dds-agent|[m]icroxrce' >/dev/null; then
  echo "REFUSED: a uXRCE-DDS agent runs (the 6C must be off or TELEM2 unplugged)"; exit 1
fi
if pgrep -af '[g]z sim|[a]rena_node.py|[h]ilk_runner.py|[b]ench_pub.py|[x]500_node' >/dev/null; then
  echo "REFUSED: Gazebo, an arena_node or x500_node, hilk_runner or bench_pub runs; stop it first"; exit 1
fi
python3 - "$SERVER" "$EXPECT_MODEL" <<'EOF' || { echo "REFUSED: no W8 solve server on $SERVER (start serve_px4cl.sh overlay-px4cl-w8)"; exit 1; }
import socket, sys
h, p = sys.argv[1].rsplit(":", 1)
s = socket.create_connection((h, int(p)), timeout=3); l = s.makefile().readline(); s.close()
print("server:", l.strip()); sys.exit(0 if (not sys.argv[2] or f"model={sys.argv[2]}" in l) else 1)
EOF
T=${MODE}_$(date +%Y%m%d_%H%M%S)
OUT=$OUTROOT/$T
mkdir -p "$OUT"
{ uname -a; nproc; python3 -c "import numpy, sys; print(sys.version); print('numpy', numpy.__version__)";
  echo "mode $MODE extra '$EXTRA' server $SERVER ROS_DOMAIN_ID $ROS_DOMAIN_ID"; } > "$OUT/env.txt" 2>&1
RM=""; [ -n "$EXPECT_MODEL" ] && RM="--remote-model $EXPECT_MODEL"
for RS in "${RUNS[@]}"; do
  read -r REF SEED <<< "$RS"
  TAG=c3n_${REF}_seed${SEED}
  IN=$APP/params/bench/bench_hilw8_c3n_${REF}_seed${SEED}.npz
  [ -f "$IN" ] || { echo "missing $IN"; exit 1; }
  D=$OUT/$TAG
  mkdir -p "$D"
  echo "=== $(date +%H:%M:%S) $TAG ($MODE)"
  rm -f "$D/.ready"
  python3 -u "$APP/sitl/bench_pub.py" "$IN" --out "$D" --ready-file "$D/.ready" > "$D/bench_pub.log" 2>&1 &
  PUB=$!
  for _ in $(seq 1800); do [ -f "$D/.ready" ] && break; kill -0 $PUB 2>/dev/null || break; sleep 0.1; done
  if [ ! -f "$D/.ready" ]; then
    wait $PUB; tail -3 "$D/bench_pub.log"; echo "STOPPED: bench_pub refused or failed (log above)"; exit 1
  fi
  NODE_FLAGS=(--mode px4cl --ref "$REF" --yaw-mode tangent --seed "$SEED" --solver float \
    --charge-mode board_distribution --duration 60 --stall-at 0 --stall-s 1.0 --lead 0.0 --weights 8 \
    --px4cl-point x500_est_h0 --gt-topic /model/x500_est_mocap_0/odometry_gt --gt-off --remote "$SERVER" $RM \
    --ref-start --state-est n2b --charge-fixed "$CHARGE" --gc-pause-active --system-time $EXTRA --out "$D")
  if [ "$NODE_IMPL" = cpp ]; then
    "$CPP_BIN" --points-dir "$APP/params/px4cl_points" "${NODE_FLAGS[@]}" > "$D/arena.log" 2>&1
    NODE_RC=$?
    python3 -B "$APP/sitl/cpp_arena.py" "$D" >> "$D/arena.log" 2>&1 || echo "    cpp_arena.py failed (see $D/arena.log)"
  else
    PROF=(); [ -n "${NODE_PROFILE:-}" ] && PROF=(-m cProfile -o "$D/node.prof")   # (PC dry runs: profile the node)
    python3 -u -B "${PROF[@]}" "$APP/sitl/arena_node.py" "${NODE_FLAGS[@]}" > "$D/arena.log" 2>&1
    NODE_RC=$?
  fi
  echo "    node exit $NODE_RC ($(grep -o 'done: [a-z]*' "$D/arena.log" | tail -1))"
  kill -INT $PUB 2>/dev/null; wait $PUB
  tail -1 "$D/bench_pub.log"
done
python3 - "$OUT" "$MODE" "$CHARGE" <<'PY'
import json, sys, glob, os
import numpy as np
fails = []
C = 1e3 * float(sys.argv[3])                                 # the solve charge (ms): the late threshold and ready gate
for d in sorted(glob.glob(f"{sys.argv[1]}/c3n_*")):
    tag = os.path.basename(d)
    try:
        st = np.load(f"{d}/stages.npz")["a"]; a = json.load(open(f"{d}/arena.json"))
    except OSError as e:
        print(f"{tag}: no node results ({e})"); fails.append(tag); continue
    rdy = 1e3 * (st[:, 7] - st[:, 1]); dn = 1e3 * ((st[:, 5] - st[:, 1]) + (st[:, 7] - st[:, 6]))
    late = rdy > C; run = best = 0
    for x in late:
        run = run + 1 if x else 0; best = max(best, run)
    ok = (a["result"]["outcome"] == "complete" and len(st) >= 800 and np.percentile(rdy, 99) <= C
          and late.sum() <= 8 and best < 3 and np.percentile(dn, 99) <= 12)
    bp = json.load(open(f"{d}/bench_pub.json")) if os.path.exists(f"{d}/bench_pub.json") else {}
    rates = {k: round(v["rate_hz"], 1) for k, v in bp.get("sent", {}).items()}
    od = bp.get("sent", {}).get("odom", {})                 # the inputs must have run on time, or the run is invalid
    inputs_ok = bool(od) and od["rate_hz"] >= 98.0 and (od.get("late_ms_p99") or 1e9) <= 5.0
    if not inputs_ok:
        print(f"{tag}: INVALID RUN: the inputs did not run on time (odometry {od.get('rate_hz')} Hz, late p99 "
              f"{od.get('late_ms_p99')} ms)")
        fails.append(tag)
        continue
    print(f"{tag}: {a['result']['outcome']}, ticks {len(st)}, ready p99 {np.percentile(rdy, 99):.2f} ms, late "
          f"{int(late.sum())} (consecutive {best}), d_node p99 {np.percentile(dn, 99):.2f} / max {dn.max():.2f} ms "
          f"-> {'PASS' if ok else 'FAIL'}; inputs sent (Hz) {rates}")
    if not ok:
        fails.append(tag)
print(("ALL RUNS PASS" if not fails else f"NOT PASSED: {fails}") + f" ({sys.argv[2]}; gates: complete, >= 800 ticks, "
      f"ready p99 <= {C:.0f} ms, late (> {C:.0f} ms) <= 8, < 3 consecutive, d_node p99 <= 12 ms)")
PY
tar -C "$OUTROOT" -czf "$OUTROOT/$T.tar.gz" "$T"
echo "done: $OUTROOT/$T.tar.gz"
