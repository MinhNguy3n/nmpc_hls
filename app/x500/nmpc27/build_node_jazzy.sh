#!/bin/bash
# NMPC 2027 (plan Task 4): build x500_node with the SQP backend (-DX500_SQP=ON) for the SITL container
# (nmpc-jazzy-px4, ROS 2 Jazzy, GCC 13) into ~/nmpc_sim/x500_cpp/build_jazzy_sqp, which run_px4.sh mounts read-only
# as ~/x500_cpp/build_jazzy_sqp (arena_session.sh's default node for MODE=sqp). acados (env.sh's pinned build in
# ~/opt/acados) is mounted read-only for the headers; its three shared libraries are copied next to the binary
# (rpath $ORIGIN), so the SITL container needs no acados mount. Needs the generated solvers (ocp_px4cl.py --export-node).
# One build at a time, memory-capped; not during a Gazebo run.
set -euo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "$HERE/../docker/pins.env"
REPO=$(cd "$HERE/../../.." && pwd)
OUT=${OUT:-$HOME/nmpc_sim/x500_cpp/build_jazzy_sqp}
ACADOS=${ACADOS_SOURCE_DIR:-$HOME/opt/acados}
[ -f "$REPO/app/x500/nmpc27/c_generated/nmpc27_gen.hpp" ] || { echo "run ocp_px4cl.py --export-node first"; exit 1; }
if pgrep -af '[v]ivado|[v]itis|[x]sim|[a]iesim|[g]z sim' >/dev/null; then echo "a heavy job is running"; exit 1; fi
mkdir -p "$OUT"
docker run --rm --pull never --name x500-sqp-build --memory 3g --memory-swap 3g \
  -v "$REPO":/home/ubuntu/nmpc_hls:ro -v "$ACADOS":/opt/acados:ro -v "$OUT":/home/ubuntu/build \
  "$IMAGE" bash -c '
    set -e; source /opt/ros/jazzy/setup.bash; source ~/px4_ws/install/setup.bash
    cmake -S ~/nmpc_hls/app/x500/cpp -B ~/build -DCMAKE_BUILD_TYPE=Release -DX500_SQP=ON -DACADOS_SOURCE_DIR=/opt/acados \
      > ~/build/cmake.log 2>&1 || { tail -30 ~/build/cmake.log; exit 1; }
    make -C ~/build -j3 x500_node x500_core_tests x500_sqp_replay 2>&1 | tee ~/build/make.log | grep -E "error|warning|Built target" || true
    cp -a /opt/acados/lib/libacados.so /opt/acados/lib/libhpipm.so /opt/acados/lib/libblasfeo.so* ~/build/
    ~/build/x500_core_tests | tail -1
    ldd ~/build/x500_node | grep -E "acados|hpipm|blasfeo|not found"'
git -C "$REPO" rev-parse HEAD > "$OUT/source_commit.txt"
git -C "$REPO" status --short app/x500 > "$OUT/source_status.txt"
echo "built $OUT/x500_node"
