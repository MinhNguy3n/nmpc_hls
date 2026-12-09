#!/bin/bash
# The vehicle-rate bench's PC side (2026-12-07, go-callbacks-vehicle-bench 3): bench_mocap.py in the SITL image on
# ROS_DOMAIN_ID 42 (as the SITL container: host network, Fast DDS), for a whole board session; it publishes the
# mocap pose of each run the board's bench_pub.py announces on /bench/sync. Stop it with Ctrl-C / docker stop.
#   bash app/x500/sitl/bench_mocap.sh [OUT]        (default ~/nmpc_sim/logs/x500_sitl/bench_board/mocap)
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REPO=$(cd "$HERE/../../.." && pwd)
IMAGE=${IMAGE:-nmpc-jazzy-px4:2026-11}
OUT=${1:-$HOME/nmpc_sim/logs/x500_sitl/bench_board/mocap}
mkdir -p "$OUT"
docker run --rm --name bench-mocap --network host --memory 2g -e ROS_DOMAIN_ID=${BENCH_DOMAIN:-42} \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -v "$REPO":/home/ubuntu/nmpc_hls:ro -v "$OUT":/out "$IMAGE" \
  bash -c "source /opt/ros/jazzy/setup.bash && source ~/px4_ws/install/setup.bash && \
    python3 -u /home/ubuntu/nmpc_hls/app/x500/sitl/bench_mocap.py --inputs /home/ubuntu/nmpc_hls/app/x500/params/bench --out /out"
