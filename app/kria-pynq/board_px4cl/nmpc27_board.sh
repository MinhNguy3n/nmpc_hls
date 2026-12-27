#!/bin/bash
# NMPC 2027 (plan Task 7), ON THE KV260, run by the user. Staged by stage_nmpc27.sh into ~/x500_hil/nmpc27.
#   bash ~/x500_hil/nmpc27/tools/nmpc27_board.sh check            read-only: CPUs, memory, disk, compiler, governor, isolcpus
#   bash ~/x500_hil/nmpc27/tools/nmpc27_board.sh build-acados     acados v0.6.2 for the A53 -> ~/x500_hil/nmpc27/acados
#   bash ~/x500_hil/nmpc27/tools/nmpc27_board.sh build-replay     x500_sqp_replay + x500_core_tests (no ROS)
#   bash ~/x500_hil/nmpc27/tools/nmpc27_board.sh replay [CPU]     the 19-case replay pinned to CPU (default 3), compared with
#                                                                 the PC to <= 1e-6 m/s, plus the timing distribution
#   bash ~/x500_hil/nmpc27/tools/nmpc27_board.sh replay-r3 [CPU]  exploratory (deviations log 2026-12-27): the HIL block's
#        R3 request sequences (cases_r3/) replayed with the BALANCE (build_sqp) and SPEED (build_sqp_speed) builds, paced
#        at 100 ms, pinned to CPU (default 3), and SCHED_FIFO from the helper started first in another terminal:
#        sudo python3 ~/x500_hil/nmpc27/tools/nmpc27_sched.py --process x500_sqp_replay --thread x500_sqp_replay
#        Then the reproduction check (BALANCE vs the HIL logs) and the SPEED comparison with the go/no-go. ~28 min.
#   NMPC27_GEN=speed before build-replay / build-hil-node / hil-runner: the SPEED solver (app/x500/nmpc27/
#        c_generated_speed) into build_sqp_speed / build_sqp_ros_speed; without it, everything is as before
#   bash ~/x500_hil/nmpc27/tools/nmpc27_board.sh build-hil-node   x500_node with --mode sqp against ROS 2 Humble + px4_msgs
#   bash ~/x500_hil/nmpc27/tools/nmpc27_board.sh hil-runner [ARGS] the HIL runner (hilk_runner.py) for the SQP node: no
#        solve server, node on CPUs 0-2, needs the scheduling helper running first in another terminal:
#        sudo python3 ~/x500_hil/nmpc27/tools/nmpc27_sched.py   (x500_solver -> CPU 3, SCHED_FIFO 80; governor
#        performance, restored at Ctrl-C). Runs go to ~/x500_hil/nmpc27/hil_runs; stop the runner with Ctrl-C.
# No sudo inside; the scheduling settings (governor, real-time policy) are the user's, from the hand-over block, and are
# recorded by `check`, by every `replay` and, in HIL, by the runner and the helper in each run folder. Compiler flags (plan): acados -O3 (CMake Release) -mcpu=cortex-a53 with
# BLASFEO_TARGET=ARMV8A_ARM_CORTEX_A53 and HPIPM_TARGET=GENERIC; the SQP targets (generated C, backend, replay)
# -O3 -mcpu=cortex-a53 (X500_SQP_OPT); the node core keeps its identity flags (X500_FP_FLAGS), as in the earlier board
# builds. Builds use make -j2 (4 GB board). Nothing here starts PX4, the link or any flight process.
set -euo pipefail
ROOT=${NMPC27_ROOT:-$HOME/x500_hil/nmpc27}
ACADOS=$ROOT/acados
LOGS=$ROOT/logs
mkdir -p "$LOGS"
A53=${NMPC27_CPU_FLAG:--mcpu=cortex-a53}   # override only for a dry run off the board
cmd=${1:-}

sched_info() {  # the settings in force, for the paper's setup section
  local cpu=${1:-}
  echo "date=$(date -Is)"
  echo "kernel=$(uname -r)"
  echo "nproc=$(nproc)"
  echo "cmdline_isolcpus=$(tr ' ' '\n' < /proc/cmdline | grep -E '^(isolcpus|nohz_full|rcu_nocbs)=' | tr '\n' ' ')"
  for c in /sys/devices/system/cpu/cpu[0-9]*; do
    n=${c##*cpu}
    g=$(cat "$c/cpufreq/scaling_governor" 2>/dev/null || echo n/a)
    f=$(cat "$c/cpufreq/scaling_cur_freq" 2>/dev/null || echo n/a)
    echo "cpu${n}_governor=$g cpu${n}_cur_khz=$f"
  done
  echo "shell_policy=$(chrt -p $$ 2>/dev/null | tr '\n' ' ')"
  [ -n "$cpu" ] && echo "replay_cpu=$cpu"
  echo "sched_rt_runtime_us=$(cat /proc/sys/kernel/sched_rt_runtime_us 2>/dev/null || echo n/a)"
}

XC=(${NMPC27_CMAKE_EXTRA:-})   # extra CMake arguments, only for a cross-compiled dry run off the board
SUF=${NMPC27_GEN:+_$NMPC27_GEN}   # NMPC27_GEN=speed: the SPEED solver, separate build folders (exploratory, 2026-12-27)
GENF=(); [ -n "${NMPC27_GEN:-}" ] && GENF=(-DNMPC27_GEN_DIR="$ROOT/app/x500/nmpc27/c_generated_$NMPC27_GEN")
[ -z "${NMPC27_GEN:-}" ] || [ -f "$ROOT/app/x500/nmpc27/c_generated_$NMPC27_GEN/nmpc27_gen.hpp" ] || {
  echo "NMPC27_GEN=$NMPC27_GEN: $ROOT/app/x500/nmpc27/c_generated_$NMPC27_GEN missing (restage)"; exit 1; }

case "$cmd" in
check)
  exec > >(tee "$LOGS/check.txt") 2>&1
  echo "== system"; sched_info
  echo "mem: $(grep -m1 MemTotal /proc/meminfo) / $(grep -m1 MemAvailable /proc/meminfo)"
  echo "disk in \$HOME: $(df -h "$HOME" | awk 'NR==2 {print $4 " free of " $2}')"
  for t in gcc g++ cmake make git python3 taskset chrt; do
    if command -v "$t" >/dev/null; then echo "OK      $t: $("$t" --version 2>/dev/null | head -1)"; else echo "MISSING $t"; fi
  done
  python3 -c 'import numpy; print("OK      numpy", numpy.__version__)' 2>/dev/null || echo "MISSING numpy (needed by the replay comparison)"
  [ -f /opt/ros/humble/setup.bash ] && echo "OK      ROS 2 Humble" || echo "INFO    no /opt/ros/humble (only build-hil-node needs it)"
  echo "== staged"; (cd "$ROOT" && sha256sum -c --quiet MANIFEST.sha256 && echo "MANIFEST ok: $(wc -l < MANIFEST.sha256) files")
  cat "$ROOT/STAGE_INFO.txt"
  ;;
build-acados)
  [ "$(uname -m)" = aarch64 ] || [ -n "${NMPC27_CMAKE_EXTRA:-}" ] || { echo "not aarch64"; exit 1; }
  rm -rf "$ROOT/acados-src/build"
  cmake -S "$ROOT/acados-src" -B "$ROOT/acados-src/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_FLAGS="$A53" \
    -DBLASFEO_TARGET=ARMV8A_ARM_CORTEX_A53 -DHPIPM_TARGET=GENERIC -DBLASFEO_EXAMPLES=OFF \
    -DACADOS_WITH_QPOASES=OFF -DCMAKE_INSTALL_PREFIX="$ACADOS" "${XC[@]}" 2>&1 | tee "$LOGS/acados_cmake.log" | tail -5
  # BLASFEO 0a3df86 writes the generated blasfeo_target.h into the build tree (CMakeLists.txt:470), but its ARMv8
  # kernel kernel/armv8a/kernel_dgetrf_pivot_lib4.c includes it as "../../include/blasfeo_target.h" from the source
  # tree (x86 targets never compile that file). Copy the generated header there; it is a gitignored, generated file.
  cp "$ROOT/acados-src/build/external/blasfeo/include/blasfeo_target.h" "$ROOT/acados-src/external/blasfeo/include/"
  make -C "$ROOT/acados-src/build" -j2 install 2>&1 | tee "$LOGS/acados_make.log" | grep -E "error|Error|Install the project" | tail -5
  ls -la "$ACADOS/lib"
  grep -E "^(BLASFEO_TARGET|HPIPM_TARGET|CMAKE_BUILD_TYPE|CMAKE_C_FLAGS):" "$ROOT/acados-src/build/CMakeCache.txt" | tee "$LOGS/acados_flags.txt"
  echo "acados built into $ACADOS"
  ;;
build-replay)
  [ -f "$ACADOS/include/acados_c/ocp_nlp_interface.h" ] || { echo "run build-acados first"; exit 1; }
  B=$ROOT/build_sqp$SUF
  rm -rf "$B"
  # core, harnesses and tests only: ROS lookup disabled, since a ROS sourced in .bashrc is still found through PATH
  # (/opt/ros/humble/bin) and fails half-configured (rosidl_typesupport_c: no typesupport; board run 2, 2026-12-26)
  NOROS=(); for p in ament_cmake rclcpp px4_msgs geometry_msgs nav_msgs; do NOROS+=("-DCMAKE_DISABLE_FIND_PACKAGE_$p=ON"); done
  if ! env -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH cmake -S "$ROOT/app/x500/cpp" -B "$B" -DCMAKE_BUILD_TYPE=Release \
      -DX500_SQP=ON -DACADOS_SOURCE_DIR="$ACADOS" -DX500_SQP_OPT="-O3;$A53" "${NOROS[@]}" "${GENF[@]}" "${XC[@]}" \
      > "$LOGS/replay_cmake$SUF.log" 2>&1; then
    grep -A6 "CMake Error" "$LOGS/replay_cmake$SUF.log" | head -30; echo "cmake failed: full log $LOGS/replay_cmake$SUF.log"; exit 1
  fi
  tail -3 "$LOGS/replay_cmake$SUF.log"
  make -C "$B" -j2 x500_sqp_replay x500_core_tests 2>&1 | tee "$LOGS/replay_make$SUF.log" | grep -E "error|warning|Built target" || true
  [ -x "$B/x500_sqp_replay" ] && [ -x "$B/x500_core_tests" ] || { echo "make failed: full log $LOGS/replay_make$SUF.log"; exit 1; }
  ${NMPC27_RUN_PREFIX:-} "$B/x500_core_tests" | tail -1
  grep -h -o '"qp_hpipm_mode", "[A-Z_]*"' "$(grep -E '^NMPC27_GEN_DIR' "$B/CMakeCache.txt" | cut -d= -f2)"/px4cl_B_rti/acados_solver_px4cl_B_rti.c | tee "$LOGS/replay_hpipm_mode$SUF.txt"
  sha256sum "$B/x500_sqp_replay" "$ACADOS"/lib/lib{acados,hpipm,blasfeo}.so | tee "$LOGS/replay_binary_sha256$SUF.txt"
  ;;
replay)
  CPU=${2:-3}
  B=$ROOT/build_sqp
  [ -x "$B/x500_sqp_replay" ] || { echo "run build-replay first"; exit 1; }
  OUT=$ROOT/replay_$(date +%Y%m%d_%H%M%S)_cpu$CPU
  mkdir -p "$OUT/board"
  sched_info "$CPU" > "$OUT/sched_before.txt"
  for d in "$ROOT"/cases/*/; do
    c=$(basename "$d")
    LD_LIBRARY_PATH="$ACADOS/lib" taskset -c "$CPU" ${NMPC27_RUN_PREFIX:-} "$B/x500_sqp_replay" "$d/requests.txt" "$OUT/board/$c.txt" \
      --variant B --weights W8m > /dev/null
  done
  sched_info "$CPU" > "$OUT/sched_after.txt"
  gov=$(cat /sys/devices/system/cpu/cpu"$CPU"/cpufreq/scaling_governor 2>/dev/null || echo n/a)
  pol=$(chrt -p $$ 2>/dev/null | head -1 | sed 's/.*: //')
  python3 "$ROOT/tools/nmpc27_replay_cmp.py" "$OUT/board" "$ROOT/ref_pc" "$OUT/replay_check.json" \
    host=kv260 cpu="$CPU" governor="$gov" policy="$pol" arm="SQP-B RTI W8m" | tee "$OUT/replay_check.txt"
  echo "results in $OUT (send replay_check.json, replay_check.txt and sched_*.txt back)"
  ;;
replay-r3)
  CPU=${2:-3}
  for v in "" _speed; do
    [ -x "$ROOT/build_sqp$v/x500_sqp_replay" ] || { echo "missing build_sqp$v: run build-replay and NMPC27_GEN=speed build-replay"; exit 1; }
  done
  [ -f "$ROOT/cases_r3/cases.json" ] || { echo "missing $ROOT/cases_r3 (restage)"; exit 1; }
  FIFOF=(--require-fifo); [ "${NMPC27_REQUIRE_FIFO:-1}" = 0 ] && FIFOF=()   # 0 only for a dry run off the board
  OUT=$ROOT/r3replay_$(date +%Y%m%d_%H%M%S)_cpu$CPU
  mkdir -p "$OUT/balance" "$OUT/speed"
  sched_info "$CPU" > "$OUT/sched_before.txt"
  for d in $(ls -d "$ROOT"/cases_r3/seed* | sort -V); do
    c=$(basename "$d")
    for v in balance speed; do
      B=$ROOT/build_sqp; [ "$v" = speed ] && B=${B}_speed
      echo "$(date +%T) $c $v"
      echo "== $c" >> "$OUT/$v/stderr.txt"
      LD_LIBRARY_PATH="$ACADOS/lib" taskset -c "$CPU" ${NMPC27_RUN_PREFIX:-} "$B/x500_sqp_replay" "$d/requests.txt" "$OUT/$v/$c.txt" \
        --variant B --weights W8m --pace-ms "${NMPC27_PACE_MS:-100}" --start-delay-s 2 "${FIFOF[@]}" 2>> "$OUT/$v/stderr.txt" || {
        echo "replay failed ($c $v; $OUT/$v/stderr.txt). Is the helper running with --process x500_sqp_replay --thread x500_sqp_replay?"; exit 1; }
    done
  done
  sched_info "$CPU" > "$OUT/sched_after.txt"
  cp "$LOGS"/replay_binary_sha256.txt "$LOGS"/replay_binary_sha256_speed.txt "$LOGS"/replay_hpipm_mode*.txt "$OUT/" 2>/dev/null || true
  if python3 "$ROOT/tools/r3_replay.py" check "$ROOT/cases_r3" "$OUT/balance" > "$OUT/r3_check.json"; then
    echo "BALANCE replay reproduces the HIL logs (r3_check.json)"
  else
    echo "BALANCE replay does NOT reproduce the HIL logs (r3_check.json): stop, send the folder back"
  fi
  python3 "$ROOT/tools/r3_replay.py" compare "$ROOT/cases_r3" "$OUT/balance" "$OUT/speed" > "$OUT/r3_compare.json"
  python3 "$ROOT/tools/r3_replay.py" summary "$OUT/r3_compare.json" | tee "$OUT/r3_summary.txt"
  echo "results in $OUT (fetch the whole folder)"
  ;;
build-hil-node)
  [ -f "$ACADOS/include/acados_c/ocp_nlp_interface.h" ] || { echo "run build-acados first"; exit 1; }
  set +u; source "${NMPC27_ROS_SETUP:-/opt/ros/humble/setup.bash}"
  PX4WS=${NMPC27_PX4_WS:-$HOME/px4_ws}; [ -f "$PX4WS/install/setup.bash" ] && source "$PX4WS/install/setup.bash"; set -u
  B=$ROOT/build_sqp_ros$SUF
  rm -rf "$B"
  if ! cmake -S "$ROOT/app/x500/cpp" -B "$B" -DCMAKE_BUILD_TYPE=Release -DX500_SQP=ON -DACADOS_SOURCE_DIR="$ACADOS" \
      -DX500_SQP_OPT="-O3;$A53" "${GENF[@]}" "${XC[@]}" > "$LOGS/node_cmake$SUF.log" 2>&1; then
    grep -A6 "CMake Error" "$LOGS/node_cmake$SUF.log" | head -30; echo "cmake failed: full log $LOGS/node_cmake$SUF.log"; exit 1
  fi
  if grep -q "ROS 2 (ament_cmake, rclcpp, px4_msgs) not found" "$LOGS/node_cmake$SUF.log"; then
    echo "ROS 2 Humble or px4_msgs ($PX4WS) not found: no x500_node target (log $LOGS/node_cmake.log)"; exit 1
  fi
  tail -3 "$LOGS/node_cmake.log"
  make -C "$B" -j2 x500_node 2>&1 | tee "$LOGS/node_make$SUF.log" | grep -E "error|warning|Built target" || true
  [ -x "$B/x500_node" ] || { echo "make failed: full log $LOGS/node_make$SUF.log"; exit 1; }
  ldd "$B/x500_node" | grep -E "acados|hpipm|blasfeo|not found" | tee "$LOGS/node_ldd$SUF.txt"
  ! grep -q "not found" "$LOGS/node_ldd$SUF.txt" || { echo "unresolved libraries (above)"; exit 1; }
  sha256sum "$B/x500_node" | tee "$LOGS/node_binary_sha256$SUF.txt"
  ;;
hil-runner)
  shift
  BIN=${NMPC27_NODE_BIN:-$ROOT/build_sqp_ros$SUF/x500_node}
  [ -x "$BIN" ] || { echo "run build-hil-node first ($BIN missing)"; exit 1; }
  # ROS's setup scripts read unset variables: source them before nounset is back on (hilk_start.sh)
  set +u; source "${NMPC27_ROS_SETUP:-/opt/ros/humble/setup.bash}"
  PX4WS=${NMPC27_PX4_WS:-$HOME/px4_ws}; [ -f "$PX4WS/install/setup.bash" ] && source "$PX4WS/install/setup.bash"; set -u
  # HIL-K's receive buffers (go-node-speed-hilk 1); they do not persist across reboots
  if [ -z "${NMPC27_SKIP_RMEM:-}" ]; then
    for k in net.core.rmem_max net.core.rmem_default; do
      v=$(sysctl -n "$k")
      [ "$v" -ge 26214400 ] || { echo "REFUSED: $k = $v < 26214400; first: sudo sysctl -w net.core.rmem_max=26214400 net.core.rmem_default=26214400"; exit 1; }
    done
  fi
  export ROS_DOMAIN_ID=${NMPC27_DOMAIN:-42} RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  [ -n "${NMPC27_LOCALHOST:-}" ] && export ROS_LOCALHOST_ONLY=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST || unset ROS_LOCALHOST_ONLY
  mkdir -p "$ROOT/hil_runs" "$ROOT/sched_logs"
  sched_info > "$ROOT/hil_runs/runner_start_sched_$(date +%Y%m%d_%H%M%S).txt"
  python3 -u "$ROOT/app/kria-pynq/board_px4cl/hilk_runner.py" --root "$ROOT" --runs "$ROOT/hil_runs" --node-impl cpp \
    --server none --cpp-bin "$BIN" --cpus "${NMPC27_NODE_CPUS:-0-2}" --sched-log "$ROOT/sched_logs" --require-sched "$@" \
    2>&1 | tee "$ROOT/hil_runs/runner_$(date +%Y%m%d_%H%M%S).log"
  ;;
*)
  sed -n '2,8p' "$0"; exit 2 ;;
esac
