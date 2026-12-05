#!/bin/bash
# S0 set-up for the PX4 SITL work (X500 / sniff mockup). RUN BY THE USER, in tmux; it downloads.
#
#   app/x500/docker/setup_px4.sh clone    # shallow recursive clone of PX4 at the pinned tag (~1-1.5 GB download)
#   app/x500/docker/setup_px4.sh image    # assemble the build context, docker build nmpc-jazzy-px4:2026-11
#
# Then build PX4 SITL in a memory-capped container:  app/x500/docker/run_px4.sh build
#
# Everything lands outside the repositories: ~/nmpc_sim/px4 (clone, build, ccache), ~/nmpc_sim/docker_px4
# (build context), ~/nmpc_sim/logs (build logs). Nothing here needs sudo.
set -euo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
# shellcheck source=pins.env
source "$HERE/pins.env"
SRC="$PX4_HOST_DIR/PX4-Autopilot"
LOGS="$HOME/nmpc_sim/logs"
STAMP=$(date +%Y%m%d_%H%M%S)

need_free_gb() {  # need_free_gb <GB>
  local free; free=$(df -BG --output=avail "$HOME" | tail -1 | tr -dc 0-9)
  if [ "$free" -lt "$1" ]; then echo "only ${free} GB free on \$HOME's disk; need >= $1 GB. Stopping."; exit 1; fi
  echo "disk: ${free} GB free (need >= $1 GB)"
}
no_heavy_jobs() {
  if pgrep -af '[v]ivado|[v]itis|[x]sim|[c]sim' >/dev/null; then
    echo "an HLS/Vivado/xsim job is running; start this after it ends:"; pgrep -af '[v]ivado|[v]itis|[x]sim|[c]sim'; exit 1
  fi
}

case "${1:-}" in
clone)
  need_free_gb 8
  mkdir -p "$PX4_HOST_DIR" "$PX4_HOST_DIR/ccache" "$LOGS"
  if [ -e "$SRC" ]; then echo "$SRC exists; not touching it."; else
    # Shallow, all submodules at the commits the tag records (same tree as a full --recursive clone).
    git clone --depth 1 --branch "$PX4_TAG" --recurse-submodules --shallow-submodules -j2 \
      https://github.com/PX4/PX4-Autopilot.git "$SRC" 2>&1 | tee "$LOGS/px4_clone_$STAMP.log"
  fi
  got=$(git -C "$SRC" rev-parse HEAD)
  [ "$got" = "$PX4_COMMIT" ] || { echo "PX4 HEAD $got != pinned $PX4_COMMIT"; exit 1; }
  echo "PX4 HEAD $got = pinned $PX4_TAG; describe: $(git -C "$SRC" describe --tags --exact-match)"
  bad=$(git -C "$SRC" submodule status --recursive | grep -c '^[-+U]' || true)
  [ "$bad" -eq 0 ] || { echo "$bad submodule(s) not at the recorded commit:"; git -C "$SRC" submodule status --recursive | grep '^[-+U]'; exit 1; }
  echo "submodules: all at the commits recorded by $PX4_TAG"
  du -sh "$SRC"; df -h "$HOME" | tail -1
  ;;
image)
  no_heavy_jobs
  need_free_gb 8
  [ "$(git -C "$SRC" rev-parse HEAD)" = "$PX4_COMMIT" ] || { echo "run '$0 clone' first"; exit 1; }
  docker image inspect "$BASE_IMAGE" >/dev/null
  rm -rf "$CONTEXT_DIR"; mkdir -p "$CONTEXT_DIR/px4_setup" "$LOGS"
  cp "$HERE/Dockerfile" "$HERE/check_px4_msgs.py" "$CONTEXT_DIR/"
  cp "$SRC/Tools/setup/ubuntu.sh" "$SRC/Tools/setup/requirements.txt" "$CONTEXT_DIR/px4_setup/"
  cp -r "$SRC/msg" "$CONTEXT_DIR/px4_msg"
  cp -r "$SRC/srv" "$CONTEXT_DIR/px4_srv"
  # Pre-check px4_msgs against this clone is done inside the build (step 4); it stops the build on a mismatch.
  docker build --progress=plain -t "$IMAGE" \
    --build-arg PX4_TAG="$PX4_TAG" --build-arg PX4_COMMIT="$PX4_COMMIT" \
    --build-arg PX4_MSGS_BRANCH="$PX4_MSGS_BRANCH" --build-arg PX4_MSGS_COMMIT="$PX4_MSGS_COMMIT" \
    --build-arg XRCE_AGENT_TAG="$XRCE_AGENT_TAG" --build-arg XRCE_AGENT_COMMIT="$XRCE_AGENT_COMMIT" \
    --build-arg JOBS=2 \
    "$CONTEXT_DIR" 2>&1 | tee "$LOGS/px4_image_build_$STAMP.log"
  docker image ls "$IMAGE"; df -h "$HOME" | tail -1
  ;;
*)
  sed -n '2,10p' "$0"; exit 2 ;;
esac
