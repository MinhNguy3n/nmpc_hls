#!/bin/bash
# Board session A, part 1 (go-cpp-board 3.1-3.2), ON THE KV260, run by the user WITHOUT sudo:
#   bash ~/x500_hil/hilk/app/kria-pynq/board_px4cl/cpp_session_a.sh
# In order, stopping at the first failure: the read-only check (cpp_board_check.sh); the C++ node's build (cmake +
# make -j2 into ~/x500_hil/cpp_build; time and peak memory recorded); identity on the board with the board's own Python
# as the reference: the vectors (cpp_vectors.py -> x500_core_tests), the link test, then cpp_identity_all.py --perturbed
# (the slice incl. the committed reference, hilw8 R1/R2 default and flying, the six bench inputs as whole flights, the
# seven perturbed tapes incl. pert_sysid2: 19 cases). Talks to nothing outside the board; starts no server, no node, no
# runner; touches no PX4.
# (go-step4-lab 2.1) After a good build it writes the source stamp x500_node.src_sha256 next to the binary: the hash of
# the staged C++ sources it was built from (step4_lib.sh). step4_board.sh refuses a binary whose stamp differs.
# Output: ~/x500_hil/cpp_session_a_<time>/ and its .tar.gz (copy the .tar.gz to the PC).
[ -f /opt/ros/humble/setup.bash ] && source /opt/ros/humble/setup.bash
[ -f ~/px4_ws/install/setup.bash ] && source ~/px4_ws/install/setup.bash
set -uo pipefail
H=${STEP4_HOME:-$HOME/x500_hil}
A=${APP:-$H/hilk/app/x500}
K=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
B=${CPP_BUILD:-$H/cpp_build}
source "$K/step4_lib.sh"
T=cpp_session_a_$(date +%Y%m%d_%H%M%S)
O=$H/$T
mkdir -p "$O"
# Two Pythons (go-cpp-board 3.2, found in the first session A): the BUILD uses the system Python (ament needs
# catkin_pkg); the identity REFERENCE is the Python that runs the node: `python3` on this terminal's PATH, as
# hilk_start.sh and bench_board.sh call it (on the KV260: the PYNQ venv, numpy 1.26.4)
PYB=${PYB:-/usr/bin/python3}
[ -x "$PYB" ] || PYB=$(command -v python3)
PY=${PY:-$(command -v python3)}
finish() { tar -C "$H" --exclude=vectors.bin -czf "$H/$T.tar.gz" "$T"; echo "results: $H/$T.tar.gz (vectors.bin kept in $O)"; exit "$1"; }
step() { echo "=== $(date +%H:%M:%S) $*" | tee -a "$O/steps.txt"; }

step "1. check (read-only)"
bash "$K/cpp_board_check.sh" > "$O/check.txt" 2>&1
cat "$O/check.txt"
if grep -q '^MISSING' "$O/check.txt"; then
  if grep '^MISSING' "$O/check.txt" | grep -qv 'px4_msgs'; then
    echo "STOPPED: the check reports a missing build tool or ROS package (above): see the plan doc section 5"; finish 2
  fi
  echo "STOPPED: px4_msgs has no C++ type support in ~/px4_ws: rebuild it first (no sudo; may take long):"
  echo "  cd ~/px4_ws && source /opt/ros/humble/setup.bash && MAKEFLAGS=-j1 /usr/bin/time -v colcon build --packages-select px4_msgs --parallel-workers 1 2>&1 | tee ~/x500_hil/px4_msgs_rebuild.log"
  finish 2
fi

step "2. build (cmake, make -j2)"
SRC_HASH=$(step4_src_hash "$A")                     # the sources this build reads (the stamp is written after it)
rm -f "$B/x500_node.src_sha256"
TIMEV=(); [ -x /usr/bin/time ] && TIMEV=(/usr/bin/time -v)
cmake -S "$A/cpp" -B "$B" -DCMAKE_BUILD_TYPE=Release -DX500_POINTS_DIR="$A/params/px4cl_points" \
  -DPython3_EXECUTABLE="$PYB" > "$O/cmake.log" 2>&1 \
  || { tail -20 "$O/cmake.log"; echo "STOPPED: cmake failed"; finish 3; }
grep -q "ROS 2 (ament_cmake, rclcpp, px4_msgs) not found" "$O/cmake.log" && { echo "STOPPED: cmake did not find ROS 2 / px4_msgs"; finish 3; }
"${TIMEV[@]}" make -C "$B" -j2 > "$O/build.log" 2>&1 || { grep -E "error" "$O/build.log" | head -20; echo "STOPPED: the build failed"; finish 3; }
grep -E "Elapsed \(wall|Maximum resident" "$O/build.log" | tee "$O/build_time_memory.txt"
echo "warnings: $(grep -c 'warning:' "$O/build.log")" | tee -a "$O/build_time_memory.txt"
[ "$(step4_src_hash "$A")" = "$SRC_HASH" ] || { echo "STOPPED: the staged sources changed during the build"; finish 3; }
echo "$SRC_HASH" > "$B/x500_node.src_sha256"
echo "source stamp: ${SRC_HASH:0:12} -> $B/x500_node.src_sha256" | tee -a "$O/build_time_memory.txt"

step "3. vectors (the node's Python: $PY) -> x500_core_tests"
"$PY" -c 'import sys, numpy; print("identity reference:", sys.executable, "numpy", numpy.__version__, numpy.__file__)' \
  | tee "$O/reference_python.txt"
"$PY" -s "$A/sitl/cpp_vectors.py" "$O/vectors.bin" | tee "$O/vectors.txt"
"$B/x500_core_tests" "$O/vectors.bin" > "$O/core_tests.txt" 2>&1; rc=$?
tail -14 "$O/core_tests.txt"
[ $rc = 0 ] || { echo "STOPPED: a vector differs on the board (core_tests.txt names the function)"; finish 4; }

step "4. the link test"
"$B/x500_link_test" | tee "$O/link_test.txt"; [ "${PIPESTATUS[0]}" = 0 ] || { echo "STOPPED: link test failed"; finish 4; }

step "5. identity: 12 cases + 7 perturbed tapes, pert_sysid2 included (about 10-20 min on the A53)"
"$PY" -s "$A/sitl/cpp_identity_all.py" "$O/identity" --replay "$B/x500_replay" --perturbed 2>&1 | cut -c1-200 | tee "$O/identity.txt"
grep -q "ALL IDENTICAL" "$O/identity.txt" || { echo "STOPPED: identity differs on the board (identity/*/identity.json)"; finish 5; }
find "$O/identity" -name '*.npy' -o -name '*.f64' -o -name 'tape.bin' | xargs rm -f      # keep the comparisons, not the bulk
step "PART 1 PASSED: build, vectors, link test and identity on the board"
finish 0
