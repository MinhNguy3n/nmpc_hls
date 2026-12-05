#!/bin/bash
# One SITL session INSIDE the nmpc-jazzy-px4 container (started by run_px4.sh session). SITL only.
#   1. Micro-XRCE-DDS-Agent (UDP 8888);  2. PX4 SITL with $MODEL in $WORLD (headless Gazebo);
#   3. ros_gz_bridge for the ground truth (base_link odometry, rotor joint states), if the model has them;
#   4. PX4 parameter overrides from $PX4_PARAMS ("NAME=value ..."), set after startup and logged;
#   5. flight_tests.py --plan $PLAN.
# Output: ~/logs/x500_sitl/<TAG>_<time>/  (px4.log, agent.log, bridge.log, gz_topics.txt, params_set.txt, *.npz,
# flight.json, the .ulg).
source /opt/ros/jazzy/setup.bash          # before set -u: ROS's setup scripts read unset variables
source ~/px4_ws/install/setup.bash
set -uo pipefail
MODEL=${MODEL:-x500_sniff}
WORLD=${WORLD:-x500_sniff_test}
PLAN=${PLAN:-hover}
TAG=${TAG:-s1_${PLAN}}
PX4_PARAMS=${PX4_PARAMS:-}
OUT=~/logs/x500_sitl/${TAG}_$(date +%Y%m%d_%H%M%S)
mkdir -p "$OUT"
PX4_DIR=~/px4/PX4-Autopilot
B=$PX4_DIR/build/px4_sitl_default
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
PIDS=()
cleanup() {
  for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done
  sleep 2; pkill -f "gz sim" 2>/dev/null; pkill -f "bin/px4" 2>/dev/null; pkill -f parameter_bridge 2>/dev/null
  wait 2>/dev/null
}
trap cleanup EXIT

echo "session $TAG: model $MODEL, world $WORLD, plan $PLAN -> $OUT"
git -C "$PX4_DIR" describe --tags --exact-match > "$OUT/px4_version.txt"
sha256sum "$B/etc/init.d-posix/airframes/"*"_gz_$MODEL" "$PX4_DIR/Tools/simulation/gz/models/$MODEL/model.sdf" \
  "$PX4_DIR/Tools/simulation/gz/worlds/$WORLD.sdf" > "$OUT/installed_sha256.txt" 2>&1
rm -f "$B"/rootfs/parameters*.bson "$B"/rootfs/dataman
touch "$OUT/.start"

MicroXRCEAgent udp4 -p 8888 > "$OUT/agent.log" 2>&1 &
PIDS+=($!)
HEADLESS=1 PX4_SIM_MODEL="gz_$MODEL" PX4_GZ_WORLD="$WORLD" "$B/bin/px4" -d > "$OUT/px4.log" 2>&1 &
PIDS+=($!)
for _ in $(seq 120); do grep -q "Startup script returned" "$OUT/px4.log" && break; sleep 0.5; done
grep -q "Startup script returned" "$OUT/px4.log" || { echo "PX4 did not start"; tail -30 "$OUT/px4.log"; exit 3; }
gz topic -l > "$OUT/gz_topics.txt" 2>&1

GT=/model/${MODEL}_0/odometry_gt
JS=/world/$WORLD/model/${MODEL}_0/joint_state
if grep -qx "$GT" "$OUT/gz_topics.txt"; then
  ros2 run ros_gz_bridge parameter_bridge "$GT@nav_msgs/msg/Odometry[gz.msgs.Odometry" \
    "$JS@sensor_msgs/msg/JointState[gz.msgs.Model" > "$OUT/bridge.log" 2>&1 &
  PIDS+=($!)
fi

: > "$OUT/params_set.txt"
for kv in $PX4_PARAMS; do
  ( cd "$B/rootfs" && "$B/bin/px4-param" set "${kv%%=*}" "${kv#*=}" ) >> "$OUT/params_set.txt" 2>&1
done
( cd "$B/rootfs" && for n in MC_ROLLRATE_P MC_ROLLRATE_I MC_ROLLRATE_D MC_ROLLRATE_K MC_PITCHRATE_P MC_PITCHRATE_K \
    MC_YAWRATE_P MC_YAWRATE_K MC_ROLL_P MC_PITCH_P MC_YAW_P MPC_THR_HOVER NAV_DLL_ACT CA_ROTOR0_CT CA_ROTOR0_KM; do
    "$B/bin/px4-param" show -q "$n" | tr '\n' ' '; echo " $n"; done ) > "$OUT/params_effective.txt" 2>&1

HOVER_THR=$(cd "$B/rootfs" && "$B/bin/px4-param" show -q MPC_THR_HOVER | tr -d '[:space:]')   # 2026-12-02: the vehicle's own
echo "hover thrust for the body-rate phases: $HOVER_THR" | tee -a "$OUT/params_set.txt"
python3 -B "$HERE/flight_tests.py" --out "$OUT" --plan "$PLAN" --gt-topic "$GT" --js-topic "$JS" --hover-thr "$HOVER_THR"
rc=$?
echo "flight_tests exit code: $rc (0 complete, 2 incomplete)"
find "$B/rootfs/log" -name '*.ulg' -newer "$OUT/.start" -exec cp {} "$OUT/" \; 2>/dev/null
grep -E "WARN|ERROR" "$OUT/px4.log" | head -40 > "$OUT/px4_warnings.txt"
ls -la "$OUT"
exit $rc
