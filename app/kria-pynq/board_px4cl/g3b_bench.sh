#!/bin/bash
# G3b, ON THE KV260, run by the user with the server STOPPED:  sudo bash ~/x500_hil/g3b_bench.sh
# Needs overlay-px4cl loaded in this boot (sudo bash ~/x500_hil/prep_px4cl.sh if not). Only computes, about 15 s.
set -uo pipefail
D=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
if pgrep -af '[p]x4cl_server.py|[d]iag_px4cl.py'; then echo "REFUSED: stop px4cl_server.py / diag_px4cl.py first"; exit 1; fi
if pgrep -af '[M]icroXRCEAgent|[m]icro_ros_agent|[m]icro-xrce-dds-agent'; then echo "REFUSED: a uXRCE-DDS agent runs"; exit 1; fi
for f in /etc/profile.d/pynq_venv.sh /etc/profile.d/xrt_setup.sh; do [ -f "$f" ] && source "$f"; done
mkdir -p "$D/logs"
cd "$D" && python3 g3b_bench.py "$D/overlay-px4cl" "$D/g3b_records.json" 5
