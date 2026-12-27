#!/bin/bash
# One S2 arena session INSIDE the nmpc-jazzy-px4 container (run_px4.sh arena). SITL only.
#   1. Micro-XRCE-DDS-Agent; 2. PX4 SITL: x500_sniff_mocap in arena_7x8 (RTF in the world file), spawned under
#   the start point; 3. ros_gz_bridge: /clock, ground-truth odometry; 4. mocap_node.py (emulated OptiTrack ->
#   PX4 external vision, seed $SEED); 5. arena_node.py --mode $MODE.
# Output: ~/logs/x500_sitl/s2_<TAG>_<time>/ (px4.log, agent.log, bridge.log, mocap.log, arena.log, *.npz,
# arena.json, mocap_stats.json, params_effective.txt, the .ulg).
source /opt/ros/jazzy/setup.bash
source ~/px4_ws/install/setup.bash
set -uo pipefail
MODEL=${MODEL:-x500_sniff_mocap}     # 2026-12-02: overridable (x500_est_mocap etc.); default = the mockup
WORLD=${WORLD:-arena_7x8}             # 2026-12-26 (NMPC 2027 RTF check): arena_7x8 (RTF 0.5, the standard) or one of its
case "$WORLD" in                      # copies arena_7x8_rtf0p25/0p1/0p05 (nmpc27/make_rtf_worlds.py); chosen at launch only
  arena_7x8|arena_7x8_rtf0p25|arena_7x8_rtf0p1|arena_7x8_rtf0p05) ;;
  *) echo "WORLD=$WORLD: not an arena world"; exit 2 ;;
esac
if [ "$WORLD" != arena_7x8 ] && [ "${RECORD_CAMS:-0}" = 1 ]; then echo "RECORD_CAMS needs WORLD=arena_7x8"; exit 2; fi
MODE=${MODE:?MODE}
REF=${REF:-R1}
YAW_MODE=${YAW_MODE:-tangent}
SEED=${SEED:-1}
SOLVER=${SOLVER:-float}
CHARGE=${CHARGE:-board_distribution}
DURATION=${DURATION:-60}
STALL_AT=${STALL_AT:-0}
STALL_S=${STALL_S:-1.0}
LEAD=${LEAD:-0.0}
WEIGHTS=${WEIGHTS:-1}
PX4CL_POINT=${PX4CL_POINT:-mockup_s5a}   # H0 (2026-12-04): the PX4CL model point (params/px4cl_points)
REF_START=${REF_START:-0}                # (c) 2026-12-05: 1 = --ref-start (C3/C4)
STATE_EST=${STATE_EST:-node}             # N1 2026-12-05: node | n2b (px4cl mode)
REMOTE=${REMOTE:-}                       # H2 (2026-12-05): HOST:PORT of the KV260 solve server (px4cl mode = HIL)
# W8 HIL (2026-12-05): REMOTE is passed to px4cl runs only (B1 anchors in a HIL block stay local); REMOTE_MODEL (e.g.
# px4cl_x500_est_h0_W8_axis) makes the node refuse a server that reports another model.
# NMPC 2027 (plan Task 4): MODE=sqp exists only in the C++ node (x500_node built with -DX500_SQP=ON) and runs at the
# a_sat model point; every nmpc27* stage (B1 included) gets the 9 deg PX4 profile, so a block cannot run without it.
if [ "$MODE" = sqp ]; then
  NODE_IMPL=cpp
  CPP_NODE_BIN=${CPP_NODE_BIN:-$HOME/x500_cpp/build_jazzy_sqp/x500_node}   # the -DX500_SQP=ON build (nmpc27/build_node_jazzy.sh)
  [ "$PX4CL_POINT" = x500_est_h0_sat9 ] || { echo "MODE=sqp needs PX4CL_POINT=x500_est_h0_sat9 (got $PX4CL_POINT)"; exit 2; }
fi
# R3 flies with constant yaw (pi / 2, the start heading; references.py "constant"), B1 and SQP alike (deviation
# 2026-12-25, user: tangent yaw would spin the vehicle at 1.744 rad/s with no yaw-rate feedforward); R1, R2 keep tangent.
case "${STAGE:-}" in nmpc27*) PX4_PROFILE=nmpc27; [ "$REF" = R3 ] && YAW_MODE=constant ;; esac
TAG=${TAG:-${MODE}_${REF}_seed${SEED}}
OUT=~/logs/x500_sitl/${STAGE:-s2}_${TAG}_$(date +%Y%m%d_%H%M%S)
mkdir -p "$OUT"
[ -n "${NODE_ARGS:-}" ] && echo "$NODE_ARGS" > "$OUT/node_args.txt"   # 2026-12-06: the extra arena_node flags
PX4_DIR=~/px4/PX4-Autopilot
B=$PX4_DIR/build/px4_sitl_default
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
PIDS=()
cleanup() {
  for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done
  sleep 3
  for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done
  pkill -f "gz sim" 2>/dev/null; pkill -f "bin/px4" 2>/dev/null; pkill -f parameter_bridge 2>/dev/null
  wait 2>/dev/null
}
trap cleanup EXIT

# spawn pose under the start point (arena ENU), yaw = the start yaw
POSE=$(python3 -B -c "
import sys; sys.path.insert(0, '$HERE'); import arena_node as A
p, y = A.start_pose('$MODE', '$REF', '$YAW_MODE'); print(f'{p[0]},{p[1]},0.25,0,0,{y}')")
echo "s2 session $TAG: mode $MODE ref $REF yaw $YAW_MODE seed $SEED solver $SOLVER spawn $POSE -> $OUT"
git -C "$PX4_DIR" describe --tags --exact-match > "$OUT/px4_version.txt"
sha256sum "$B/etc/init.d-posix/airframes/"*"_gz_$MODEL" "$PX4_DIR/Tools/simulation/gz/models/$MODEL/model.sdf" \
  "$PX4_DIR/Tools/simulation/gz/worlds/$WORLD.sdf" > "$OUT/installed_sha256.txt" 2>&1
echo "world $WORLD real_time_factor $(grep -o '<real_time_factor>[^<]*' "$PX4_DIR/Tools/simulation/gz/worlds/$WORLD.sdf" | cut -d'>' -f2)" \
  > "$OUT/world.txt"
rm -f "$B"/rootfs/parameters*.bson "$B"/rootfs/dataman
touch "$OUT/.start"

# RECORD_CAMS=1 (2026-12-09, recordings): the gz server renders headless on the GPU (run_px4.sh GPU=1; PX4 appends
# PX4_GZ_SIM_RENDER_ENGINE to its gz sim command), and record_cams.py adds the reference beads and the cameras
[ "${RECORD_CAMS:-0}" = 1 ] && export PX4_GZ_SIM_RENDER_ENGINE="ogre2 --headless-rendering"
MicroXRCEAgent udp4 -p 8888 > "$OUT/agent.log" 2>&1 &
PIDS+=($!)
HEADLESS=1 PX4_SIM_MODEL="gz_$MODEL" PX4_GZ_WORLD="$WORLD" PX4_GZ_MODEL_POSE="$POSE" "$B/bin/px4" -d > "$OUT/px4.log" 2>&1 &
PIDS+=($!)
for _ in $(seq 240); do grep -q "Startup script returned" "$OUT/px4.log" && break; sleep 0.5; done
grep -q "Startup script returned" "$OUT/px4.log" || { echo "PX4 did not start"; tail -30 "$OUT/px4.log"; exit 3; }
# (2026-12-10, go-step4-readiness 3.1) PX4_SYSID=N: PX4's MAV_SYS_ID set to N before the node starts (the 6C runs 2)
# Commander reads MAV_SYS_ID only when it starts (Commander::Commander, PX4 v1.17.0): it is restarted here, disarmed,
# before the node exists; vehicle_status.system_id is then read back as the proof
if [ -n "${PX4_SYSID:-}" ]; then
  ( cd "$B/rootfs" && "$B/bin/px4-param" set MAV_SYS_ID "$PX4_SYSID" && "$B/bin/px4-commander" stop && sleep 2 &&
    "$B/bin/px4-commander" start && sleep 3 && "$B/bin/px4-listener" vehicle_status -n 1 | grep -E "system_id|component_id|arming_state|nav_state" ) \
    > "$OUT/px4_sysid.txt" 2>&1
fi
# (NMPC 2027, plan Task 4) PX4_PROFILE=nmpc27: MPC_TILTMAX_AIR = 9 deg in every new run (B1 included), set before the
# node starts; read back with MPC_TILTMAX_LND (PX4 forces it <= the air value) and SYS_VEHICLE_RESP, which must be
# < 0: otherwise PX4 rewrites the tilt limit to >= 45 deg (MulticopterPositionControl.cpp:137-142). 9 deg is below the
# parameter's documented minimum of 20 (off-label on purpose; the firmware clamps only the high side). Any failed
# check stops the session before the node exists. Evidence: $OUT/px4_profile.txt.
if [ "${PX4_PROFILE:-}" = nmpc27 ]; then
  pval() { grep -E "(^|[[:space:]])$1 \[" "$OUT/px4_profile.txt" | grep -oE ':[[:space:]]*-?[0-9.]+' | tail -1 | tr -d ': \t'; }
  ( cd "$B/rootfs" && "$B/bin/px4-param" set MPC_TILTMAX_AIR 9 ) > "$OUT/px4_profile.txt" 2>&1
  # PX4's position controller commits MPC_TILTMAX_LND <= the air value on its next parameter update (it took > 1 s in
  # the first tuning batch, 2026-12-25): poll up to 20 s for PX4's own clamp; the check below still decides
  for _ in $(seq 20); do
    sleep 1
    ( cd "$B/rootfs" && "$B/bin/px4-param" show MPC_TILTMAX_LND ) >> "$OUT/px4_profile.txt" 2>&1
    python3 -c "import sys; sys.exit(0 if float(sys.argv[1]) <= 9.0 else 1)" "$(pval MPC_TILTMAX_LND)" 2>/dev/null && break
  done
  ( cd "$B/rootfs" && "$B/bin/px4-param" show MPC_TILTMAX_AIR && "$B/bin/px4-param" show MPC_TILTMAX_LND &&
    "$B/bin/px4-param" show SYS_VEHICLE_RESP ) >> "$OUT/px4_profile.txt" 2>&1
  TA=$(pval MPC_TILTMAX_AIR); TL=$(pval MPC_TILTMAX_LND); VR=$(pval SYS_VEHICLE_RESP)
  echo "nmpc27 profile: MPC_TILTMAX_AIR=$TA MPC_TILTMAX_LND=$TL SYS_VEHICLE_RESP=$VR" | tee -a "$OUT/px4_profile.txt"
  python3 -c "import sys; a, l, r = map(float, sys.argv[1:4]); sys.exit(0 if a == 9.0 and l <= 9.0 and r < 0 else 1)" \
    "${TA:-nan}" "${TL:-nan}" "${VR:-nan}" || { echo "nmpc27 profile check FAILED (see px4_profile.txt): stopping"; exit 4; }
fi
gz topic -l > "$OUT/gz_topics.txt" 2>&1
GT=/model/${MODEL}_0/odometry_gt
ros2 run ros_gz_bridge parameter_bridge "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock" \
  "$GT@nav_msgs/msg/Odometry[gz.msgs.Odometry" > "$OUT/bridge.log" 2>&1 &
PIDS+=($!)
( cd "$B/rootfs" && for n in EKF2_EV_CTRL EKF2_HGT_REF EKF2_GPS_CTRL EKF2_MAG_TYPE EKF2_EV_DELAY UXRCE_DDS_SYNCT \
    MC_ROLL_P MPC_XY_P MPC_XY_VEL_P_ACC NAV_DLL_ACT NAV_RCL_ACT CA_ROTOR0_CT SIM_GZ_EC_MIN1; do
    "$B/bin/px4-param" show -q "$n" | tr '\n' ' '; echo " $n"; done ) > "$OUT/params_effective.txt" 2>&1

CAM_PID=
if [ "${RECORD_CAMS:-0}" = 1 ]; then
  python3 -u -B "$HERE/record_cams.py" --ref "$REF" --out "$OUT" > "$OUT/record_cams.log" 2>&1 &
  CAM_PID=$!
  PIDS+=($CAM_PID)
  for _ in $(seq 60); do grep -q "spawned" "$OUT/record_cams.log" 2>/dev/null && [ "$(grep -c spawned "$OUT/record_cams.log")" -ge 4 ] && break; sleep 0.5; done
fi
python3 -u -B "$HERE/mocap_node.py" --seed "$SEED" --gt-topic "$GT" --out "$OUT" > "$OUT/mocap.log" 2>&1 &
MOCAP_PID=$!
PIDS+=($MOCAP_PID)
# HIL-K (2026-12-06): HILK=1 runs the node on the KV260 through hilk_client.py (the board's hilk_runner.py), with the
# same arguments; the board returns the run folder into $OUT. Otherwise the node runs here.
# HIL-K retry (go-dstress-hilk-retry 3.2 steps 3-4): with HILK=1 the PC recorder (hilk_recorder.py) runs for the
# whole run; switches: HILK_CHECK=S (a decode check of S s on the board before the run), GT_OFF=1 (no ground-truth
# subscription on the board; truth from the PC recording), CLOCK_RELAY=1 (the board's node takes /clock_thin).
REC_PID=
if [ "${HILK:-0}" = 1 ]; then
  CLOCK_T=/clock
  if [ "${CLOCK_RELAY:-0}" = 1 ]; then
    python3 -u -B "$HERE/clock_relay.py" > "$OUT/clock_relay.log" 2>&1 &
    PIDS+=($!)
    CLOCK_T=/clock_thin; NODE_ARGS="${NODE_ARGS:-} --clock-topic /clock_thin"
  fi
  [ "${GT_OFF:-0}" = 1 ] && NODE_ARGS="${NODE_ARGS:-} --gt-off"
  [ -n "${NODE_ARGS:-}" ] && echo "$NODE_ARGS" > "$OUT/node_args.txt"
  python3 -u -B "$HERE/hilk_recorder.py" --gt-topic "$GT" --clock-topic "$CLOCK_T" --out "$OUT" > "$OUT/recorder.log" 2>&1 &
  REC_PID=$!
  PIDS+=($REC_PID)
  LAUNCH=(python3 -u -B "$HERE/hilk_client.py" --run-id "$TAG" --out "$OUT" --check-first "${HILK_CHECK:-0}" \
          --expect-node-impl "${NODE_IMPL:-python}" --)   # (go-cpp-board 4: the board's runner must run this node)
  LOGF="$OUT/hilk_client.log"
elif [ "${NODE_IMPL:-python}" = cpp ]; then
  # go-cpp-node 2.3 (2026-12-09): the C++ node (x500_node, built for Jazzy in ~/x500_cpp/build_jazzy, mounted by
  # run_px4.sh) instead of arena_node.py; px4cl mode only. CPP_SOLVER=W: a PC-side link server first
  # (app/kria-pynq/px4cl_server.py --backend cmodel: the C model serve binary the Python SIL node runs in-process,
  # W$CPP_SOLVER at $PX4CL_POINT; sitl/cmodel_server_check.py shows its replies equal the in-process solver's) on
  # 127.0.0.1:5760, and the node talks to it. After the node: cpp_arena.py builds arena.json and the .npz logs.
  if [ -n "${CPP_SOLVER:-}" ]; then
    SBIN=$(python3 -B -c "import sys; sys.path.insert(0, '$HERE/..'); import planner_cl as PC; PC.use_point('$PX4CL_POINT'); print(PC.solver_binary(int('$CPP_SOLVER')))")
    python3 -u -B "$HERE/../../kria-pynq/px4cl_server.py" --backend cmodel --binary "$SBIN" --bind 127.0.0.1 \
      --port 5760 --log "$OUT/server_solves.csv" > "$OUT/server.log" 2>&1 &
    PIDS+=($!)
    for _ in $(seq 40); do grep -q listening "$OUT/server.log" && break; sleep 0.25; done
    REMOTE=127.0.0.1:5760
  fi
  # CPP_NODE_BIN (2026-12-10): another build of the node (e.g. a committed one, for a before/after check)
  LAUNCH=("${CPP_NODE_BIN:-$HOME/x500_cpp/build_jazzy/x500_node}" --points-dir "$HERE/../params/px4cl_points"); LOGF="$OUT/arena.log"
else LAUNCH=(python3 -u -B "$HERE/arena_node.py"); LOGF="$OUT/arena.log"; fi
# go-cube-supervisor-desk 2.8 (2026-12-11): SUP_TEST=T1..T4, the desk test's SITL rehearsal: sup_inject.py monitors PX4,
# injects outside the node (mocap cut, SIGKILL, commander disarm -f) and holds the session until PX4 disarms
INJ_PID=
if [ -n "${SUP_TEST:-}" ]; then
  python3 -u -B "$HERE/sup_inject.py" --test "$SUP_TEST" --node-log "$LOGF" --out "$OUT" --px4-bin "$B/bin" \
    > "$OUT/sup_inject.log" 2>&1 &
  INJ_PID=$!
  PIDS+=($INJ_PID)
fi
"${LAUNCH[@]}" --mode "$MODE" --ref "$REF" --yaw-mode "$YAW_MODE" --seed "$SEED" \
  --solver "$SOLVER" --charge-mode "$CHARGE" --duration "$DURATION" --stall-at "$STALL_AT" --stall-s "$STALL_S" --lead "$LEAD" --weights "$WEIGHTS" --px4cl-point "$PX4CL_POINT" \
  --gt-topic "$GT" --out "$OUT" $([ -n "$REMOTE" ] && [ "$MODE" = px4cl ] && echo --remote "$REMOTE") $([ -n "${REMOTE_MODEL:-}" ] && [ -n "$REMOTE" ] && [ "$MODE" = px4cl ] && echo --remote-model "$REMOTE_MODEL") $([ "${REF_START:-0}" = 1 ] && echo --ref-start) --state-est "${STATE_EST:-node}" ${NODE_ARGS:-} 2>&1 | tee "$LOGF" \
  | grep -E "phase|supervisor|done|axis|cut|HIL|\{\"result"
rc=${PIPESTATUS[0]}
if [ "${NODE_IMPL:-python}" = cpp ] && [ "${HILK:-0}" != 1 ]; then   # the Python node's layout (arena.json, *.npz)
  python3 -B "$HERE/cpp_arena.py" "$OUT" >> "$LOGF" 2>&1 || echo "cpp_arena.py failed (see $LOGF)"
fi
if [ -n "$INJ_PID" ]; then                 # (SUP_TEST) PX4's own reaction runs to its end, then the sequence check
  for _ in $(seq 480); do kill -0 $INJ_PID 2>/dev/null || break; sleep 0.5; done
  python3 -B "$HERE/sup_check.py" "$OUT" --test "$SUP_TEST" --json "$OUT/sup_check.json" > "$OUT/sup_check.txt" 2>&1
  tail -1 "$OUT/sup_check.txt"
fi
kill -INT $MOCAP_PID 2>/dev/null; sleep 2
if [ -n "$CAM_PID" ]; then kill -INT $CAM_PID 2>/dev/null; for _ in $(seq 20); do kill -0 $CAM_PID 2>/dev/null || break; sleep 0.5; done; fi
if [ -n "$REC_PID" ]; then                 # stop the recorder (it writes on SIGINT), then the truth substitution
  kill -INT $REC_PID 2>/dev/null
  for _ in $(seq 40); do kill -0 $REC_PID 2>/dev/null || break; sleep 0.5; done
  python3 -B "$HERE/hilk_client.py" --run-id "$TAG" --out "$OUT" --substitute-only >> "$LOGF" 2>&1
fi
echo "arena_node exit code: $rc (exit codes: 0 = complete, 2 = failed or incomplete, 3 = HIL-K not accepted)"
find "$B/rootfs/log" -name '*.ulg' -newer "$OUT/.start" -exec cp {} "$OUT/" \; 2>/dev/null
# NMPC 2027: the realised tilt setpoint and the tilt parameters from the ULog (recorded, not a stop; Task 5 decides)
[ "${PX4_PROFILE:-}" = nmpc27 ] && python3 -B "$HERE/../nmpc27/tilt_check.py" "$OUT" > "$OUT/tilt_check.log" 2>&1
grep -E "WARN|ERROR" "$OUT/px4.log" | head -40 > "$OUT/px4_warnings.txt"
exit $rc
