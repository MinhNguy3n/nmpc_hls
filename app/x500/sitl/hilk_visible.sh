#!/bin/bash
# HIL-K (2026-12-07): exit 0 if the board's hilk_runner.py is visible over DDS from the PC (the SITL container's
# settings: host network, ROS_DOMAIN_ID 42, Fast DDS); exit 1 and say so otherwise. Passive; starts no Gazebo.
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
IMAGE=${IMAGE:-nmpc-jazzy-px4:2026-11}
docker run --rm --network host -e ROS_DOMAIN_ID=${HILK_DOMAIN:-42} -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -v "$HERE/hilk_visible.py:/hilk_visible.py:ro" "$IMAGE" \
  bash -c "source /opt/ros/jazzy/setup.bash && python3 -u /hilk_visible.py --wait ${1:-12}"
