#!/bin/bash
# S0 item 5: the stock check, INSIDE the nmpc-jazzy-px4 container (started by run_px4.sh stock-check).
# SITL only: PX4 v1.17.0 with its own gz_x500 (airframe 4001), default world, headless Gazebo.
#   1. Micro-XRCE-DDS-Agent on UDP 8888;
#   2. PX4 SITL (daemon mode; it starts the Gazebo server itself, HEADLESS=1);
#   3. offboard_hover.py: odometry rate, take-off, 30 s hover at 1.5 m, land.
# Output: ~/logs/x500_sitl/stock_check_<time>/ (agent.log, px4.log, hover_result.json, odometry.csv, *.ulg).
# Parameters start clean: the rootfs parameter file and dataman are removed before PX4 starts.
source /opt/ros/jazzy/setup.bash          # before set -u: ROS's setup scripts read unset variables
source ~/px4_ws/install/setup.bash
set -uo pipefail
OUT=~/logs/x500_sitl/stock_check_$(date +%Y%m%d_%H%M%S)
mkdir -p "$OUT"
PX4_DIR=~/px4/PX4-Autopilot
B=$PX4_DIR/build/px4_sitl_default
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
PIDS=()
cleanup() {
  for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done
  sleep 2; pkill -f "gz sim" 2>/dev/null; pkill -f "bin/px4" 2>/dev/null
  wait 2>/dev/null
}
trap cleanup EXIT

echo "stock check -> $OUT"
git -C "$PX4_DIR" describe --tags --exact-match | tee "$OUT/px4_version.txt"
rm -f "$B"/rootfs/parameters*.bson "$B"/rootfs/dataman
touch "$OUT/.start"

MicroXRCEAgent udp4 -p 8888 > "$OUT/agent.log" 2>&1 &
PIDS+=($!)
HEADLESS=1 PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 PX4_GZ_WORLD=default \
  "$B/bin/px4" -d > "$OUT/px4.log" 2>&1 &
PIDS+=($!)

# The one departure from stock: NAV_DLL_ACT 0. The x500 airframe sets it to 2 (fail-safe on GCS link loss),
# and with NAV_DLL_ACT > 0 v1.17 refuses to arm without a GCS ("Preflight Fail: No connection to the GCS";
# rcAndDataLinkCheck.cpp). No GCS is in this loop. Set after the startup script, so the airframe's
# set-default cannot override it; the value PX4 then reports is logged.
for _ in $(seq 120); do grep -q "Startup script returned" "$OUT/px4.log" && break; sleep 0.5; done
( cd "$B/rootfs" && "$B/bin/px4-param" set NAV_DLL_ACT 0 && "$B/bin/px4-param" show NAV_DLL_ACT ) \
  > "$OUT/param_overrides.txt" 2>&1
cat "$OUT/param_overrides.txt"

python3 -B "$HERE/offboard_hover.py" --out "$OUT"
rc=$?
echo "offboard_hover exit code: $rc (0 pass, 1 check failed, 2 incomplete)"
find "$B/rootfs/log" -name '*.ulg' -newer "$OUT/.start" -exec cp {} "$OUT/" \; 2>/dev/null
grep -E "WARN|ERROR" "$OUT/px4.log" | head -20 > "$OUT/px4_warnings.txt"
ls -la "$OUT"
exit $rc
