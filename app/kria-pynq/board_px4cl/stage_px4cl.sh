#!/bin/bash
# X500 HIL H2 (2026-12-05), ON THE PC, run by the user (asks for the board's password once):
#   bash app/kria-pynq/board_px4cl/stage_px4cl.sh [user@host]      (default ubuntu@10.42.0.29)
# Copies the PX4CL server, its driver and overlay-px4cl to ~/x500_hil/ on the KV260 and checks the overlay's
# sha256 there. ~/nmpc_fsmfix (the promoted fix6 setup) is not touched. Starts nothing on the board.
set -euo pipefail
K=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
HOST=${1:-ubuntu@10.42.0.29}
[ -f "$K/overlay-px4cl/manifest.json" ] || { echo "missing $K/overlay-px4cl (package it first)"; exit 1; }
OVS=$(cd "$K" && ls -d overlay-px4cl overlay-px4cl-w8 2>/dev/null)
tar -C "$K" -cf - nmpc_overlay.py px4cl_server.py $OVS -C "$K/board_px4cl" prep_px4cl.sh serve_px4cl.sh diag_px4cl.py diag_px4cl.sh diag_record.json \
     g3b_bench.py g3b_bench.sh g3b_records.json \
  | ssh "$HOST" 'set -e; mkdir -p ~/x500_hil && tar -C ~/x500_hil -xf - && for o in ~/x500_hil/overlay-px4cl*; do echo "== $o"; (cd "$o" &&
       sha256sum design_nmpc_solver.bit design_nmpc_solver.hwh design_nmpc_solver.bda manifest.json); done && ls -la ~/x500_hil'
echo "staged on $HOST:~/x500_hil; compare the sha256 lines with the H1 reply (section 9)"
