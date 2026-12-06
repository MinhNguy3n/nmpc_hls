#!/bin/bash
# Node profiling replay on the KV260 (2026-12-06, go-node-speed-hilk section 3.1), run by the user ON THE BOARD:
#   bash ~/x500_hil/hilk/app/kria-pynq/board_px4cl/replay_board.sh [profile|final|session3] [SERVER]
#   (default: profile, SERVER 10.42.0.29:5760)
# No Gazebo, no DDS, no ROS: the node (arena_node.py) runs on fake_ros.py with the recorded HIL W8 inputs
# (params/replay/hilw8_R{1,2}_seed6.npz), paced at RTF 1 (a 50 ms tick in wall time). Per reference:
#   stub         the server replaced by the recorded replies (the node's own work)
#   stub_nolog   the same with the per-tick solves/ticks/tickx rows off
#   live         the W8 server on this board (serve_px4cl.sh overlay-px4cl-w8 must be running), real RTT
# plus R1 stub under cProfile. About 6 min. Results: ~/x500_hil/replay_runs/<time>/ and <time>.tar.gz next to it.
# final (board session 2, the sped-up node, 3.3): per reference stub, live, and live with the switch interval at
# 0.5 ms (live_si); the live ready times (d_node + RTT) of R1 + R2 are pooled into the charge-sample files
# params/hilk_charge_board_si0.csv and _si0005.csv (for HIL-K if ready p99 > 30.4 ms; copies in the results). ~5 min.
# session3 (go-fixed-charge-hilk 3.4): R1 + R2 live with the HIL-K node options (--charge-fixed 0.037
# --gc-pause-active); prints d_node (median/p99/max), ready p99, the late fraction against 37 ms, the RTT overhead,
# and the GC log (collections, full ones, the longest). ~2 min.
# Refuses if a uXRCE-DDS agent runs (the 6C must be off or TELEM2 unplugged) or the server is not answering.
set -uo pipefail
MODE=${1:-profile}
SERVER=${2:-10.42.0.29:5760}
case "$MODE" in profile|final|session3) ;; *) echo "usage: replay_board.sh [profile|final|session3] [SERVER]"; exit 1 ;; esac
APP=~/x500_hil/hilk/app/x500
[ -f "$APP/sitl/node_replay.py" ] || { echo "missing $APP/sitl/node_replay.py: stage first (stage_hilk.sh)"; exit 1; }
if pgrep -af '[M]icroXRCEAgent|[m]icro-xrce-dds-agent|[m]icroxrce' >/dev/null; then
  echo "REFUSED: a uXRCE-DDS agent runs on the board (the 6C must be off or TELEM2 unplugged)"; exit 1
fi
if pgrep -af '[g]z sim|[a]rena_node.py|[h]ilk_runner.py' >/dev/null; then
  echo "REFUSED: a Gazebo, arena_node or hilk_runner process runs; stop it first"; exit 1
fi
python3 - "$SERVER" <<'EOF' || { echo "REFUSED: no solve server on $SERVER (start serve_px4cl.sh overlay-px4cl-w8)"; exit 1; }
import socket, sys
h, p = sys.argv[1].rsplit(":", 1)
s = socket.create_connection((h, int(p)), timeout=3); l = s.makefile().readline(); s.close()
print("server:", l.strip()); sys.exit(0 if "model=px4cl_x500_est_h0_W8_axis" in l else 1)
EOF
T=${MODE}_$(date +%Y%m%d_%H%M%S)
OUT=~/x500_hil/replay_runs/$T
mkdir -p "$OUT"
{ uname -a; nproc; python3 -c "import numpy, sys; print(sys.version); print('numpy', numpy.__version__)"; } > "$OUT/env.txt" 2>&1
run() {   # name inputs args...
  local n=$1 inp=$2; shift 2
  echo "=== $(date +%H:%M:%S) $n"
  python3 -u "$APP/sitl/node_replay.py" "$APP/params/replay/$inp" "$OUT/$n" "$@" > "$OUT/$n.log" 2>&1
  local rc=$?
  echo "    exit $rc ($(grep -o '"ticks": [0-9]*' "$OUT/$n/replay_summary.json" 2>/dev/null | head -1))"
  if [ $rc -ne 0 ] || [ ! -f "$OUT/$n/replay_summary.json" ]; then   # stop at the first failure (no charge files)
    tail -5 "$OUT/$n.log"
    tar -C ~/x500_hil/replay_runs -czf ~/x500_hil/replay_runs/$T.tar.gz "$T"
    echo "STOPPED: $n failed; log above; results so far: ~/x500_hil/replay_runs/$T.tar.gz"
    exit 1
  fi
}
LIVE=(--clock paced --solver "$SERVER" --remote-model px4cl_x500_est_h0_W8_axis)
if [ "$MODE" = profile ]; then
  for R in R1 R2; do
    I=hilw8_${R}_seed6.npz
    run "${R}_stub" "$I" --clock paced
    run "${R}_stub_nolog" "$I" --clock paced --no-tick-logs
    run "${R}_live" "$I" "${LIVE[@]}"
  done
  run R1_stub_profile hilw8_R1_seed6.npz --clock paced --profile
elif [ "$MODE" = session3 ]; then
  for R in R1 R2; do
    run "${R}_live_f" "hilw8_${R}_seed6.npz" "${LIVE[@]}" --gc-log --node-args="--charge-fixed 0.037 --gc-pause-active"
  done
  python3 - "$OUT" <<'PY'
import json, sys, numpy as np
for r in ("R1", "R2"):
    st = np.load(f"{sys.argv[1]}/{r}_live_f/stages.npz")["a"]
    dn = 1e3 * ((st[:, 5] - st[:, 1]) + (st[:, 7] - st[:, 6])); rdy = 1e3 * (st[:, 7] - st[:, 1])
    ov = 1e3 * (st[:, 6] - st[:, 5] - st[:, 9])
    print(f"{r}: ticks {len(st)}  d_node {np.median(dn):.1f}/{np.percentile(dn, 99):.1f}/{dn.max():.1f} ms  "
          f"ready p99 {np.percentile(rdy, 99):.1f} ms  late (>37 ms) {int((rdy > 37).sum())}  "
          f"RTT overhead p99 {np.percentile(ov, 99):.1f} ms")
    g = np.load(f"{sys.argv[1]}/{r}_live_f/gc_log.npz")["a"]
    print(f"    GC: {len(g)} collections, full (gen 2) {int((g[:, 2] == 2).sum())}, longest "
          f"{1e3 * (g[:, 1] - g[:, 0]).max() if len(g) else 0:.1f} ms")
PY
else
  for R in R1 R2; do
    I=hilw8_${R}_seed6.npz
    run "${R}_stub" "$I" --clock paced
    run "${R}_live" "$I" "${LIVE[@]}" --write-ready-csv "$OUT/${R}_live_ready.csv"
    run "${R}_live_si" "$I" "${LIVE[@]}" --node-args="--switch-interval 0.0005" --write-ready-csv "$OUT/${R}_live_si_ready.csv"
  done
  for v in "live:si0" "live_si:si0005"; do                  # pooled R1 + R2 charge samples (one header)
    n=${v%%:*}; tag=${v##*:}
    { grep '^#' "$OUT/R1_${n}_ready.csv"; grep '^#' "$OUT/R2_${n}_ready.csv"; echo solve_call_seconds;
      grep -h '^[0-9]' "$OUT/R1_${n}_ready.csv" "$OUT/R2_${n}_ready.csv"; } > "$OUT/hilk_charge_board_${tag}.csv"
    cp "$OUT/hilk_charge_board_${tag}.csv" "$APP/params/hilk_charge_board_${tag}.csv"
  done
fi
tar -C ~/x500_hil/replay_runs -czf ~/x500_hil/replay_runs/$T.tar.gz "$T"
echo "done: ~/x500_hil/replay_runs/$T.tar.gz"
