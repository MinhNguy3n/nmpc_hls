#!/bin/bash
# Run the PX4 SITL container (nmpc-jazzy-px4:2026-11) with a memory cap. RUN BY THE USER, in tmux.
#
#   app/x500/docker/run_px4.sh build     # make px4_sitl, 2 jobs, headless; output persists in ~/nmpc_sim/px4
#   app/x500/docker/run_px4.sh shell     # interactive shell (GUI=1 for an X display, GPU=1 for NVIDIA GL)
#   app/x500/docker/run_px4.sh stock-check   # S0 item 5: stock gz_x500 hover (Gazebo, headless)
#
# Mounts: ~/nmpc_sim/px4 -> ~/px4 (PX4 clone, build/, ccache), ~/nmpc_sim/logs -> ~/logs,
#         this worktree -> ~/nmpc_hls (read-only).
# Same network settings as nmpc-jazzy-sim: host network, GZ_IP=127.0.0.1 (gz-transport discovery on this PC),
# ROS_DOMAIN_ID=42, Fast DDS.
# MEM (default 6g) caps RAM and swap together; one container at a time (13 GB PC).
set -euo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
# shellcheck source=pins.env
source "$HERE/pins.env"
REPO=$(cd "$HERE/../../.." && pwd)
MEM=${MEM:-6g}
NAME=${NAME:-nmpc-px4}

docker image inspect "$IMAGE" >/dev/null 2>&1 || { echo "image $IMAGE not found: run 'setup_px4.sh image' first (and check its log)"; exit 1; }
docker ps --format '{{.Names}}' | grep -qx "$NAME" && { echo "container $NAME is already running"; exit 1; }
if pgrep -af '[v]ivado|[v]itis|[x]sim|[c]sim' >/dev/null; then
  echo "an HLS/Vivado/xsim job is running; start this after it ends"; exit 1
fi
mkdir -p "$PX4_HOST_DIR/ccache" "$HOME/nmpc_sim/logs"

ARGS=(--rm --pull never --name "$NAME" --memory="$MEM" --memory-swap="$MEM"
      --network host --ipc host
      -e ROS_DOMAIN_ID=42 -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp
      -e GZ_IP=127.0.0.1 -e XDG_RUNTIME_DIR=/tmp/runtime-ubuntu
      -e CCACHE_DIR=/home/ubuntu/px4/ccache -e CCACHE_MAXSIZE=2G
      -v "$PX4_HOST_DIR":/home/ubuntu/px4
      -v "$HOME/nmpc_sim/logs":/home/ubuntu/logs
      -v "$REPO":/home/ubuntu/nmpc_hls:ro)
# go-cpp-node 2.3: the C++ node's builds (NODE_IMPL=cpp), read-only
[ -d "$HOME/nmpc_sim/x500_cpp" ] && ARGS+=(-v "$HOME/nmpc_sim/x500_cpp":/home/ubuntu/x500_cpp:ro)
if [ "${GUI:-0}" = 1 ]; then
  : "${DISPLAY:?GUI=1 needs DISPLAY}"
  xhost +SI:localuser:"$(id -un)" >/dev/null
  ARGS+=(-e DISPLAY="$DISPLAY" -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix:ro)
fi
if [ "${GPU:-0}" = 1 ]; then
  ARGS+=(--device nvidia.com/gpu=all -e NVIDIA_DRIVER_CAPABILITIES=all)
fi

case "${1:-}" in
build)
  LOG="$HOME/nmpc_sim/logs/px4_sitl_build_$(date +%Y%m%d_%H%M%S).log"
  docker run "${ARGS[@]}" "$IMAGE" bash -c '
      set -e; cd ~/px4/PX4-Autopilot
      git describe --tags --exact-match
      t0=$(date +%s); make px4_sitl j=2; echo "build time: $(( $(date +%s) - t0 )) s"
      ls -la build/px4_sitl_default/bin/px4; du -sh build/px4_sitl_default' 2>&1 | tee "$LOG"
  ;;
shell)
  docker run -it "${ARGS[@]}" "$IMAGE" bash
  ;;
session)
  # S1+: one SITL session (session.sh). Env passed through: MODEL, WORLD, PLAN, TAG, PX4_PARAMS.
  docker run "${ARGS[@]}" -e MODEL="${MODEL:-x500_sniff}" -e WORLD="${WORLD:-x500_sniff_test}" \
    -e PLAN="${PLAN:-hover}" -e TAG="${TAG:-}" -e PX4_PARAMS="${PX4_PARAMS:-}" \
    "$IMAGE" bash /home/ubuntu/nmpc_hls/app/x500/sitl/session.sh
  ;;
arena)
  # S2: one arena session (arena_session.sh). Env passed through: MODE, REF, YAW_MODE, SEED, SOLVER, CHARGE,
  # DURATION, STALL_AT, STALL_S, TAG, LEAD, STAGE, WEIGHTS, MODEL, PX4CL_POINT, REMOTE (HIL: KV260 HOST:PORT).
  # NMPC 2027: PX4_PROFILE=nmpc27 (MPC_TILTMAX_AIR = 9, SYS_VEHICLE_RESP < 0 checked; arena_session.sh).
  docker run "${ARGS[@]}" -e MODE="${MODE:?MODE}" -e REF="${REF:-R1}" -e YAW_MODE="${YAW_MODE:-tangent}" \
    -e SEED="${SEED:-1}" -e SOLVER="${SOLVER:-float}" -e CHARGE="${CHARGE:-board_distribution}" \
    -e DURATION="${DURATION:-60}" -e STALL_AT="${STALL_AT:-0}" -e STALL_S="${STALL_S:-1.0}" -e TAG="${TAG:-}" \
    -e LEAD="${LEAD:-0.0}" -e STAGE="${STAGE:-s2}" -e WEIGHTS="${WEIGHTS:-1}" -e MODEL="${MODEL:-x500_sniff_mocap}" \
    -e PX4CL_POINT="${PX4CL_POINT:-mockup_s5a}" -e REMOTE="${REMOTE:-}" -e REMOTE_MODEL="${REMOTE_MODEL:-}" -e NODE_ARGS="${NODE_ARGS:-}" -e HILK="${HILK:-0}" -e HILK_CHECK="${HILK_CHECK:-0}" -e GT_OFF="${GT_OFF:-0}" -e CLOCK_RELAY="${CLOCK_RELAY:-0}" -e REF_START="${REF_START:-0}" -e STATE_EST="${STATE_EST:-node}" \
    -e NODE_IMPL="${NODE_IMPL:-python}" -e CPP_SOLVER="${CPP_SOLVER:-}" -e RECORD_CAMS="${RECORD_CAMS:-0}" -e PX4_SYSID="${PX4_SYSID:-}" -e CPP_NODE_BIN="${CPP_NODE_BIN:-}" -e SUP_TEST="${SUP_TEST:-}" \
    -e PX4_PROFILE="${PX4_PROFILE:-}" -e WORLD="${WORLD:-arena_7x8}" \
    "$IMAGE" bash /home/ubuntu/nmpc_hls/app/x500/sitl/arena_session.sh
  ;;
suppin)
  # go-cube-supervisor-H1 2.2 (2026-12-11): the desk test's PC check, the pinned vehicle (sitl/suppin_session.sh)
  docker run "${ARGS[@]}" -e SUP_TEST="${SUP_TEST:?SUP_TEST}" "$IMAGE" bash /home/ubuntu/nmpc_hls/app/x500/sitl/suppin_session.sh
  ;;
stock-check)
  # S0 item 5: stock gz_x500, headless; results in ~/nmpc_sim/logs/x500_sitl/stock_check_<time>/
  docker run "${ARGS[@]}" "$IMAGE" bash /home/ubuntu/nmpc_hls/app/x500/sitl/stock_check.sh
  ;;
*)
  sed -n '2,11p' "$0"; exit 2 ;;
esac
