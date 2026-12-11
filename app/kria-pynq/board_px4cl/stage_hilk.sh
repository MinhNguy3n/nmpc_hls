#!/bin/bash
# HIL-K (2026-12-06), ON THE PC, run by the user (asks for the board's password once):
#   bash app/kria-pynq/board_px4cl/stage_hilk.sh [user@host]      (default ubuntu@10.42.0.29)
# Copies the board-side node (app/x500/sitl/arena_node.py and the modules it imports, the x500_est_h0 point, the charge
# sample files), quadrotor.py, hil_link.py and the HIL-K runner scripts to ~/x500_hil/hilk/app on the KV260; since
# 2026-12-09 also the C++ node's sources (app/x500/cpp), its identity tools and cpp_board_check.sh (go-cpp-node 2.4). The solve
# server and overlays (~/x500_hil, stage_px4cl.sh) are not touched. Since 2026-12-10 also step4_board.sh and
# fastdds_localhost.xml (go-step4-readiness; docs/x500/step4_procedure.md), and since go-step4-lab step4_lib.sh,
# step4_rehearsal.sh and sitl/step4_check.py; since go-cube-supervisor-desk desk_mocap.py, sitl/sup_check.py and
# sup_board.sh. Starts nothing on the board.
set -euo pipefail
K=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
X=$(cd "$K/../x500" && pwd)
HOST=${1:-ubuntu@10.42.0.48}
FILES_X="sitl/arena_node.py sitl/px4_iface.py build_px4cl.py charged_delay.py hil_link.py link_stress.py planner.py
 planner_cl.py px4cl_model.py px4cl_fast.py references.py rigid_body.py state_bridge.py state_est.py supervisor.py
 params/px4cl_points/x500_est_h0.json params/px4cl_points/mockup_s5a.json params/board_solve_times_20261121T025444Z.csv
 params/hil_w8_rtt_20261206.csv params/link_down_odom_20261127.csv params/link_down_lpos_20261127.csv
 sitl/node_replay.py sitl/fake_ros.py params/replay/hilw8_R1_seed6.npz params/replay/hilw8_R2_seed6.npz
 params/replay/slice_R1_seed6_60.npz params/replay/slice_R1_seed6_60_identity_ref.npz
 sitl/bench_pub.py sitl/lean_check.py params/bench/bench_hilw8_c3n_R1_seed6.npz params/bench/bench_hilw8_c3n_R2_seed6.npz
 params/bench/bench_hilw8_c3n_R1_seed7.npz params/bench/bench_hilw8_c3n_R2_seed7.npz params/bench/bench_hilw8_c3n_R1_seed8.npz
 params/bench/bench_hilw8_c3n_R2_seed8.npz
 sitl/cpp_tape.py sitl/cpp_identity.py sitl/cpp_identity_all.py sitl/cpp_vectors.py sitl/cpp_arena.py sitl/step4_check.py
 desk_mocap.py sitl/sup_check.py
 params/bench/bench_replies_hilw8_c3n_R1_seed6.npz params/bench/bench_replies_hilw8_c3n_R2_seed6.npz
 params/bench/bench_replies_hilw8_c3n_R1_seed7.npz params/bench/bench_replies_hilw8_c3n_R2_seed7.npz
 params/bench/bench_replies_hilw8_c3n_R1_seed8.npz params/bench/bench_replies_hilw8_c3n_R2_seed8.npz"
for f in $FILES_X; do [ -f "$X/$f" ] || { echo "missing $X/$f"; exit 1; }; done
T=$(mktemp -d)
mkdir -p "$T/app/x500/sitl" "$T/app/x500/params/px4cl_points" "$T/app/x500/params/replay" "$T/app/x500/params/bench" \
  "$T/app/kria-pynq/board_px4cl"
for f in $FILES_X; do cp "$X/$f" "$T/app/x500/$f"; done
cp "$K/quadrotor.py" "$T/app/kria-pynq/"
cp "$K/board_px4cl/hilk_runner.py" "$K/board_px4cl/hilk_start.sh" "$K/board_px4cl/hilk_check.sh" \
   "$K/board_px4cl/replay_board.sh" "$K/board_px4cl/bench_board.sh" "$K/board_px4cl/cpp_board_check.sh" "$K/board_px4cl/cpp_session_a.sh" \
   "$K/board_px4cl/step4_board.sh" "$K/board_px4cl/fastdds_localhost.xml" "$K/board_px4cl/step4_lib.sh" \
   "$K/board_px4cl/step4_rehearsal.sh" "$K/board_px4cl/sup_board.sh" \
   "$T/app/kria-pynq/board_px4cl/"
# (go-cpp-node 2.4) the C++ node's sources, for the next go's board build (nothing is built or started here)
(cd "$X" && find cpp -type f \( -name '*.hpp' -o -name '*.cpp' -o -name CMakeLists.txt -o -name package.xml \)) |
  while read -r f; do mkdir -p "$T/app/x500/$(dirname "$f")"; cp "$X/$f" "$T/app/x500/$f"; done
(cd "$T" && find app -type f | sort | xargs sha256sum) > "$T/MANIFEST.sha256"
tar -C "$T" -cf - app MANIFEST.sha256 | ssh "$HOST" 'set -e; mkdir -p ~/x500_hil/hilk && tar -C ~/x500_hil/hilk -xf - &&
  cd ~/x500_hil/hilk && sha256sum -c --quiet MANIFEST.sha256 && echo "staged and verified: $(wc -l < MANIFEST.sha256) files in ~/x500_hil/hilk"'
rm -rf "$T"
