#!/bin/bash
# H2 diagnostic, ON THE KV260, run by the user with the server STOPPED (Ctrl-C in its terminal):
#   sudo bash ~/x500_hil/diag_px4cl.sh
# The PL must hold overlay-px4cl (prep_px4cl.sh in this boot). Only computes; prints and saves logs/diag_<time>.json.
set -uo pipefail
D=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
if pgrep -af '[p]x4cl_server.py'; then echo "REFUSED: px4cl_server.py is running; stop it first (Ctrl-C)"; exit 1; fi
for f in /etc/profile.d/pynq_venv.sh /etc/profile.d/xrt_setup.sh; do [ -f "$f" ] && source "$f"; done
mkdir -p "$D/logs"
cd "$D" && python3 diag_px4cl.py "$D/overlay-px4cl" "$D/diag_record.json"
