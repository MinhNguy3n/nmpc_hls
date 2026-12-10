#!/bin/bash
# X500 HIL H2 (2026-12-05), ON THE KV260, run by the user after prep_px4cl.sh:  sudo bash ~/x500_hil/serve_px4cl.sh
# Starts px4cl_server.py with the overlay backend on the wired address (BIND, default 10.42.0.29), port 5760. It only
# computes: it answers solve requests from the PC and talks to no Pixhawk. Ctrl-C stops it.
# Refuses if a uXRCE-DDS agent runs. Per-solve times (wall, n, t_compute_us, t_hw_us): written to
# /dev/shm/x500_serve_<time>.csv while the server runs (go-session0-fixes 2.4: a line per solve on the SD card made the
# server late when the card stalled), mode 0644 so the step-4 scripts (user ubuntu) can copy it; copied to
# ~/x500_hil/logs/serve_<time>.csv when the server stops. Console: /dev/shm/x500_serve_<time>.txt while it runs
# (go-session0-logging 3.2: no live process writes to the SD card), copied to ~/x500_hil/logs/ when it stops.
set -uo pipefail
D=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ARG=${1:-overlay-px4cl}            # the overlay prep_px4cl.sh programmed (W8: overlay-px4cl-w8)
case "$ARG" in /*) OV=$ARG ;; *) OV=$D/$ARG ;; esac
BIND=${BIND:-10.42.0.29}
PORT=${PORT:-5760}
mkdir -p "$D/logs"
T=$(date +%Y%m%d_%H%M%S)
[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
if pgrep -af '[M]icroXRCEAgent|[m]icro_ros_agent|[m]icro-xrce-dds-agent' ; then
  echo "REFUSED: a uXRCE-DDS agent is running on the board (HIL rule: it must not run). Stop it first."; exit 1
fi
if pgrep -af '[p]x4cl_server.py|[d]iag_px4cl.py|[g]3b_bench.py'; then
  echo "REFUSED: a px4cl_server.py or diag_px4cl.py already runs (two drivers on one PL clobber its registers)"; exit 1
fi
for f in /etc/profile.d/pynq_venv.sh /etc/profile.d/xrt_setup.sh; do [ -f "$f" ] && source "$f"; done
CSV=/dev/shm/x500_serve_$T.csv
: > "$CSV" && chmod 0644 "$CSV"                  # the server appends to it (mode kept)
TXT=/dev/shm/x500_serve_$T.txt                  # (go-session0-logging 3.2) the console's tee off the SD card too
: > "$TXT" && chmod 0644 "$TXT"
trap 'cp "$CSV" "$D/logs/serve_$T.csv" 2>/dev/null; cp "$TXT" "$D/logs/serve_$T.txt" 2>/dev/null' EXIT
cd "$D" && python3 -u px4cl_server.py --backend overlay --overlay-dir "$OV" --bind "$BIND" --port "$PORT" \
  --log "$CSV" 2>&1 | tee -a "$TXT"
