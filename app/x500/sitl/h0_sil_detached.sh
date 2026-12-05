#!/bin/bash
# H0b block, detached from the Claude session (2026-12-04): resume the SIL block (batch.sh skips runs with
# arena.json), then run the offline analysis only after the batch (and so Gazebo) has finished.
#   systemd-run --user --unit h0-sil --collect app/x500/sitl/h0_sil_detached.sh
W=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
L=$HOME/nmpc_sim/logs/x500_sitl
cd "$W" || exit 1
echo "start $(date '+%F %T')"
MODEL=x500_est_mocap PX4CL_POINT=x500_est_h0 app/x500/sitl/batch.sh app/x500/sitl/specs/h0_sil.txt
echo "batch rc=$? $(date '+%F %T')"
while docker ps -a --format '{{.Names}}' | grep -qx nmpc-px4; do sleep 15; done
/usr/bin/python3 -s app/x500/analyze_h0.py > "$L/h0_analyze.log" 2>&1
echo "analyze_h0 rc=$? $(date '+%F %T')"
