#!/bin/bash
# Real-link step 4 (props-off bench on TELEM2; docs/x500/step4_procedure.md), ON THE KV260, run by the user WITHOUT sudo
# once the agent (MicroXRCEAgent on the TELEM2 adapter) and the W8 server run:
#   bash ~/x500_hil/hilk/app/kria-pynq/board_px4cl/step4_board.sh [RUNS] [SECONDS]     (default 3 runs of 300 s)
# Each run: x500_node --dry (the C++ node: NO vehicle_command publisher exists in dry mode; no arming, no Offboard
# request; setpoints stream at 50 Hz with timestamp 0 and a sequence number), on system time, against the W8 server,
# the C3N-F2 flags; then cpp_arena.py. ROS 2 is restricted to this board (ROS_LOCALHOST_ONLY=1 and the localhost-only
# Fast DDS profile, given to the agent as well; procedure step 6): no PC participant joins the vehicle's domain.
# Refuses unless: an agent runs; no bench_pub.py, hilk_runner.py, arena_node.py or other x500_node runs; the W8 server
# answers with the W8 model; the node binary exists.
# Output: ~/x500_hil/step4_runs/<time>/run<N>/ and the folder's .tar.gz (copy it to the PC).
[ -f /opt/ros/humble/setup.bash ] && source /opt/ros/humble/setup.bash
[ -f ~/px4_ws/install/setup.bash ] && source ~/px4_ws/install/setup.bash
set -uo pipefail
RUNS=${1:-3}
SECS=${2:-300}
H=$HOME/x500_hil
A=$H/hilk/app/x500
K=$H/hilk/app/kria-pynq/board_px4cl
BIN=${CPP_BIN:-$H/cpp_build/x500_node}
SERVER=${SERVER:-10.42.0.29:5760}
export ROS_DOMAIN_ID=${STEP4_DOMAIN:-0} RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=1
export FASTRTPS_DEFAULT_PROFILES_FILE=$K/fastdds_localhost.xml
[ -x "$BIN" ] || { echo "REFUSED: $BIN missing (build the C++ node: cpp_session_a.sh)"; exit 1; }
pgrep -af '[M]icroXRCEAgent|[m]icro-xrce-dds-agent' >/dev/null || { echo "REFUSED: no uXRCE-DDS agent runs (step 4 needs it on TELEM2)"; exit 1; }
if pgrep -af '[b]ench_pub.py|[h]ilk_runner.py|[a]rena_node.py|[x]500_node' >/dev/null; then
  echo "REFUSED: bench_pub, hilk_runner, arena_node or another x500_node runs: stop it first"; exit 1
fi
python3 - "$SERVER" <<'EOF' || { echo "REFUSED: no W8 solve server on $SERVER (serve_px4cl.sh overlay-px4cl-w8)"; exit 1; }
import socket, sys
h, p = sys.argv[1].rsplit(":", 1)
s = socket.create_connection((h, int(p)), timeout=3); l = s.makefile().readline(); s.close()
print("server:", l.strip()); sys.exit(0 if "model=px4cl_x500_est_h0_W8_axis" in l else 1)
EOF
T=$(date +%Y%m%d_%H%M%S)
OUT=$H/step4_runs/$T
mkdir -p "$OUT"
{ uname -a; echo "ROS_DOMAIN_ID $ROS_DOMAIN_ID ROS_LOCALHOST_ONLY $ROS_LOCALHOST_ONLY profile $FASTRTPS_DEFAULT_PROFILES_FILE";
  pgrep -af '[M]icroXRCEAgent'; } > "$OUT/env.txt" 2>&1
for i in $(seq 1 "$RUNS"); do
  D=$OUT/run$i
  echo "=== $(date +%H:%M:%S) run $i of $RUNS: x500_node --dry for $SECS s"
  "$BIN" --points-dir "$A/params/px4cl_points" --mode px4cl --ref R1 --yaw-mode tangent --seed $((5 + i)) --weights 8 \
    --px4cl-point x500_est_h0 --gt-off --remote "$SERVER" --remote-model px4cl_x500_est_h0_W8_axis --ref-start \
    --state-est n2b --charge-fixed 0.042 --system-time --dry --dry-duration "$SECS" --out "$D" > "$D.log" 2>&1
  echo "    node exit $? ($(grep -o 'done: [a-z]*.*' "$D.log" | tail -1 | cut -c1-80))"
  mv "$D.log" "$D/arena.log" 2>/dev/null
  python3 -B "$A/sitl/cpp_arena.py" "$D" >> "$D/arena.log" 2>&1 || echo "    cpp_arena.py failed"
  python3 - "$D/raw/counts.csv" <<'PY'
import csv, sys
rows = list(csv.reader(open(sys.argv[1])))
h, last = rows[0], rows[-1]
c = {k: v for k, v in zip(h, last)}
print(f"    published: setpoints {c.get('out trajectory_setpoint')}, offboard modes {c.get('out offboard_control_mode')}, "
      f"vehicle_commands {c.get('out vehicle_command')} (must be 0)")
PY
done
tar -C "$H/step4_runs" -czf "$H/step4_runs/$T.tar.gz" "$T"
echo "done: $H/step4_runs/$T.tar.gz (now: the PX4 shell's 'uxrce_dds_client status' figures and the ULog, procedure steps 8-9)"
