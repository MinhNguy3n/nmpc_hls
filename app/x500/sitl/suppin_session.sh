#!/bin/bash
# The desk test's PC check with a PINNED SITL vehicle (go-cube-supervisor-H1 §2.2, 2026-12-11), INSIDE the
# nmpc-jazzy-px4 container (run_px4.sh suppin, SUP_TEST=T1|T0|T2). SITL only.
# Label: SIL, pinned SITL vehicle (x500_est_mocap_pin: x500_est_mocap fixed to the world; UXRCE_DDS_PTCFG 1): not the
# desk's figures. What runs is the desk's own chain: desk_mocap.py (the fixed EV pose, the only position source) and
# sup_board.sh (the node in its normal mode, the injection, sup_check.py), here on Jazzy, with PX4 SITL at the world
# file's RTF (0.5) instead of the Cube, and the PC's W8 C-model server instead of the KV260's PL.
#   1. the agent (udp 8888); 2. PX4 SITL, x500_est_mocap_pin spawned AT the height desk_mocap claims (T1/T2: the start
#   point - 5 cm = 1.45 m; T0: the resting height 0.24 m, desk_mocap's z 0: a constant 0.24 m baro offset, which EKF2
#   takes as baro bias with EKF2_HGT_REF 3); 3. the C-model server; 4. sup_board.sh $SUP_TEST.
# sup_board.sh's environment here (no switch of its own beyond the go's): SUP_NO_AGENT_CHECK=1; SUP_HOME (the output);
# APP (this worktree's app/x500); CPP_BIN (a copy of the Jazzy build with its .src_sha256 written from the sources,
# as cpp_session_a.sh does on the board; the build is newer than every node source); STEP4_MODEL= (the C model only,
# as step 4's PC test); STEP4_DOMAIN=$ROS_DOMAIN_ID (PX4 SITL takes its DDS domain from ROS_DOMAIN_ID, rcS:310-315).
# Output: ~/logs/x500_sitl/suppin_<T>_<time>/ (px4.log, agent.log, server.log, the .ulg, sup_runs/<T>_*/).
source /opt/ros/jazzy/setup.bash
source ~/px4_ws/install/setup.bash
set -uo pipefail
T=${SUP_TEST:?SUP_TEST}
case "$T" in T1|T2) Z=1.45 ;; T0) Z=0.24 ;; *) echo "SUP_TEST T1|T0|T2"; exit 1 ;; esac
MODEL=x500_est_mocap_pin
WORLD=arena_7x8
OUT=~/logs/x500_sitl/suppin_${T}_$(date +%Y%m%d_%H%M%S)
mkdir -p "$OUT/bin"
PX4_DIR=~/px4/PX4-Autopilot
B=$PX4_DIR/build/px4_sitl_default
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
APP=$(cd "$HERE/.." && pwd)
K=$APP/../kria-pynq/board_px4cl
PIDS=()
cleanup() {
  for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done
  sleep 3
  for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done
  pkill -f "gz sim" 2>/dev/null; pkill -f "bin/px4" 2>/dev/null
  wait 2>/dev/null
}
trap cleanup EXIT
# the start pose: x, y and yaw of the reference start (as desk_mocap's FixedSource), z as above
POSE=$(python3 -B -c "
import sys; sys.path.insert(0, '$APP'); import references as R
r = R.ref_at('R1', 0.0, 'tangent'); print(f'{r.p[0]},{r.p[1]},$Z,0,0,{r.yaw}')")
echo "suppin $T: $MODEL pinned at $POSE -> $OUT"
rm -f "$B"/rootfs/parameters*.bson "$B"/rootfs/dataman
touch "$OUT/.start"
MicroXRCEAgent udp4 -p 8888 > "$OUT/agent.log" 2>&1 &
PIDS+=($!)
HEADLESS=1 PX4_SIM_MODEL="gz_$MODEL" PX4_GZ_WORLD="$WORLD" PX4_GZ_MODEL_POSE="$POSE" "$B/bin/px4" -d > "$OUT/px4.log" 2>&1 &
PIDS+=($!)
for _ in $(seq 240); do grep -q "Startup script returned" "$OUT/px4.log" && break; sleep 0.5; done
grep -q "Startup script returned" "$OUT/px4.log" || { echo "PX4 did not start"; tail -30 "$OUT/px4.log"; exit 3; }
( cd "$B/rootfs" && for n in UXRCE_DDS_PTCFG UXRCE_DDS_DOM_ID UXRCE_DDS_SYNCT EKF2_EV_CTRL EKF2_HGT_REF EKF2_MAG_TYPE \
    COM_OF_LOSS_T COM_OBL_RC_ACT NAV_RCL_ACT NAV_DLL_ACT COM_DISARM_LAND COM_DISARM_PRFLT COM_SPOOLUP_TIME COM_RC_IN_MODE \
    MPC_USE_HTE MPC_THR_HOVER MPC_THR_MIN; do "$B/bin/px4-param" show -q "$n" | tr '\n' ' '; echo " $n"; done ) \
  > "$OUT/params_effective.txt" 2>&1
# the W8 C-model server (as arena_session.sh's CPP_SOLVER=8)
SBIN=$(python3 -B -c "import sys; sys.path.insert(0, '$APP'); import planner_cl as PC; PC.use_point('x500_est_h0'); print(PC.solver_binary(8))")
python3 -u -B "$APP/../kria-pynq/px4cl_server.py" --backend cmodel --binary "$SBIN" --bind 127.0.0.1 --port 5760 \
  --log "$OUT/server_solves.csv" > "$OUT/server.log" 2>&1 &
PIDS+=($!)
for _ in $(seq 40); do grep -q listening "$OUT/server.log" && break; sleep 0.25; done
# the node binary with its stamp (the board's layout: BIN and BIN.src_sha256)
cp ~/x500_cpp/build_jazzy/x500_node "$OUT/bin/x500_node"
source "$K/step4_lib.sh"
step4_src_hash "$APP" > "$OUT/bin/x500_node.src_sha256"
sleep 5                                       # PX4's EKF and the agent settle (desk_mocap then runs 10 s on its own)
SUP_NO_AGENT_CHECK=1 SUP_HOME="$OUT" APP="$APP" CPP_BIN="$OUT/bin/x500_node" STEP4_MODEL= STEP4_DOMAIN="$ROS_DOMAIN_ID" \
  bash "$K/sup_board.sh" "$T" 2>&1 | tee "$OUT/sup_board.out"
rc=${PIPESTATUS[0]}
sleep 2
find "$B/rootfs/log" -name '*.ulg' -newer "$OUT/.start" -exec cp {} "$OUT/" \; 2>/dev/null
grep -E "WARN|ERROR" "$OUT/px4.log" | head -40 > "$OUT/px4_warnings.txt"
echo "suppin $T: sup_board.sh exit $rc"
exit $rc
