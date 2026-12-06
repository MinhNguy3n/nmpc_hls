#!/bin/bash
# HIL-K (2026-12-06), ON THE KV260, run by the user WITHOUT sudo, in its own terminal, once per board session:
#   bash ~/x500_hil/hilk/app/kria-pynq/board_px4cl/hilk_start.sh
# Before: the 6C off or TELEM2 unplugged, no uXRCE-DDS agent on the board, and the solve server running in another
# terminal: sudo bash ~/x500_hil/serve_px4cl.sh overlay-px4cl-w8 (prep_px4cl.sh first if the board rebooted).
# Starts hilk_runner.py in the ROS 2 Humble environment (px4_msgs from ~/px4_ws), on ROS_DOMAIN_ID 42 like the SITL
# container on the PC (Fast DDS, not localhost-only). The runner refuses if an agent runs or the server reports
# another model; then it waits for run commands from the PC (/hilk/run_cmd). Stop it with Ctrl-C.
# ROS's setup scripts read unset variables: source them before nounset is turned on (2026-12-06 fix)
source /opt/ros/humble/setup.bash
source ~/px4_ws/install/setup.bash
set -uo pipefail
# go-node-speed-hilk section 1: the larger receive buffers are part of HIL-K's configuration; they do not persist,
# so they are set each session:  sudo sysctl -w net.core.rmem_max=26214400 net.core.rmem_default=26214400
for k in net.core.rmem_max net.core.rmem_default; do
  v=$(sysctl -n "$k")
  if [ "$v" -lt 26214400 ]; then
    echo "REFUSED: $k = $v < 26214400; first: sudo sysctl -w net.core.rmem_max=26214400 net.core.rmem_default=26214400"
    exit 1
  fi
done
export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_LOCALHOST_ONLY
mkdir -p ~/x500_hil/hilk_runs
python3 -u ~/x500_hil/hilk/app/kria-pynq/board_px4cl/hilk_runner.py "$@" 2>&1 | tee ~/x500_hil/hilk_runs/runner_$(date +%Y%m%d_%H%M%S).log
