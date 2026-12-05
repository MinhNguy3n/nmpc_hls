#!/bin/bash
# X500 HIL H2 (2026-12-05), ON THE KV260, run by the user:  sudo bash ~/x500_hil/prep_px4cl.sh [OVERLAY]
# OVERLAY (W8 rebuild, 2026-12-05): the overlay folder to program, a name under ~/x500_hil (overlay-px4cl, the W3 build,
# by default; overlay-px4cl-w8) or a path. Its own manifest's sha256 are checked before anything is programmed.
# PREP_DRYRUN=1 (tests on the PC): only resolve the overlay and check its sha256; no root or process checks, nothing
# programmed.
# Programs the PL with overlay-px4cl (n_U = 3, 10 x 40, W3, x500_est_h0) through this folder's nmpc_overlay.py and
# writes the load marker (/run/nmpc_overlay_loaded.json, cleared on reboot) that the server requires. It only
# programs the PL: it starts no server, commands nothing, and talks to no Pixhawk.
# Refuses if a uXRCE-DDS agent runs on the board (HIL rule). Log: ~/x500_hil/logs/prep_<time>.txt.
# Restore the promoted overlay afterwards: sudo bash ~/nmpc_fsmfix/step_prep.sh   (default overlay-fix6)
set -uo pipefail
D=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ARG=${1:-overlay-px4cl}
case "$ARG" in /*) OV=$ARG ;; *) OV=$D/$ARG ;; esac
[ -f "$OV/manifest.json" ] || { echo "REFUSED: no overlay manifest at $OV"; exit 1; }
if [ "${PREP_DRYRUN:-0}" != 1 ]; then
  mkdir -p "$D/logs"
  LOG=$D/logs/prep_$(date +%Y%m%d_%H%M%S).txt
  exec > >(tee "$LOG") 2>&1
fi
echo "== $(date -u) prep_px4cl: $OV"
[ "${PREP_DRYRUN:-0}" = 1 ] || [ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
# The process checks are board state: a dry run on the PC skips them (the PC may run its own agent or server).
if [ "${PREP_DRYRUN:-0}" != 1 ] && pgrep -af '[M]icroXRCEAgent|[m]icro_ros_agent|[m]icro-xrce-dds-agent' ; then
  echo "REFUSED: a uXRCE-DDS agent is running on the board (HIL rule: it must not run). Stop it first."; exit 1
fi
if [ "${PREP_DRYRUN:-0}" != 1 ] && pgrep -af '[p]x4cl_server.py|[d]iag_px4cl.py|[g]3b_bench.py'; then
  echo "REFUSED: stop the running px4cl_server.py / diag_px4cl.py first (reprogramming under a live driver)"; exit 1
fi
( cd "$OV" && python3 - <<'PY'
import hashlib, json
m = json.load(open("manifest.json"))
bad = [f for f, v in m["files"].items() if hashlib.sha256(open(f, "rb").read()).hexdigest() != v["sha256"]]
print("manifest model", m.get("model"), "solver", m.get("solver"))
raise SystemExit(f"sha256 mismatch: {bad}" if bad else 0)
PY
) || { echo "REFUSED: overlay files do not match their manifest"; exit 1; }
if [ "${PREP_DRYRUN:-0}" = 1 ]; then echo "DRYRUN ok: would program $OV"; exit 0; fi
for f in /etc/profile.d/pynq_venv.sh /etc/profile.d/xrt_setup.sh; do [ -f "$f" ] && source "$f"; done
echo "python: $(command -v python3)"
cd "$D" && python3 - "$OV" <<'PY'
import sys, time
from nmpc_overlay import NmpcOverlay, LOADED_MARKER
t0 = time.time()
ov = NmpcOverlay(sys.argv[1], download=True)
st = ov.runtime_status()
print(f"programmed in {time.time() - t0:.2f} s; model {ov.model}; solver {ov.solver}; "
      f"ap_ctrl=0x{st['ap_ctrl']:x} fsm_phase={st['fsm_phase']}")
ov.close()
print("loaded marker:", LOADED_MARKER.read_text())
PY
rc=$?
echo "python exit=$rc"
cat /sys/class/fpga_manager/fpga0/state 2>/dev/null | sed 's/^/fpga state: /'
exit $rc
