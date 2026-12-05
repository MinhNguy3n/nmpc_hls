# nmpc-jazzy-px4:2026-11: the PX4 v1.17.0 SITL toolchain on top of nmpc-jazzy-sim:2026-10
# (Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic: gz-sim 8.11 from the ROS vendor packages).
#
# Built by setup_px4.sh, which assembles the build context:
#   px4_setup/   Tools/setup/{ubuntu.sh,requirements.txt} from the host PX4 clone at the pinned tag
#   px4_msg/, px4_srv/   the PX4 clone's msg/ and srv/ trees (the px4_msgs check runs against them below)
#   check_px4_msgs.py    that check
#
# The PX4 source tree itself is NOT in the image. It is a host clone at the pinned tag
# (~/nmpc_sim/px4/PX4-Autopilot), bind-mounted by run_px4.sh, so that:
#   - `make px4_sitl` output (build/) persists between containers;
#   - S1's generated airframe and Gazebo model can be added and rebuilt without rebuilding this image.
#
# Memory: BuildKit has no --memory cap, so every compile step here is limited to JOBS parallel jobs.
FROM nmpc-jazzy-sim:2026-10

ARG DEBIAN_FRONTEND=noninteractive
ARG PX4_TAG
ARG PX4_COMMIT
ARG PX4_MSGS_BRANCH
ARG PX4_MSGS_COMMIT
ARG XRCE_AGENT_TAG
ARG XRCE_AGENT_COMMIT
ARG JOBS=2

USER root

# 1. PX4's own setup script from the pinned tag.
#    --no-nuttx:      no ARM toolchain (SITL only; firmware for the Pixhawk is a later, separate step).
#    --no-sim-tools:  it would add the OSRF apt repository and install gz-harmonic. Harmonic is already
#                     here (ROS vendor packages; CMake finds gz-sim8, gz-transport13, gz-msgs10, sdformat14).
#    PIP_CONSTRAINT keeps pip (run with --break-system-packages by the script) from replacing the numpy
#    that ROS's Python packages were built against.
COPY px4_setup/ /tmp/px4_setup/
RUN test -n "${PX4_TAG}" && test -n "${PX4_COMMIT}" \
 && python3 -c 'import numpy; print("numpy==" + numpy.__version__)' > /tmp/px4_setup/constraints.txt \
 && PIP_CONSTRAINT=/tmp/px4_setup/constraints.txt bash /tmp/px4_setup/ubuntu.sh --no-nuttx --no-sim-tools \
 && rm -rf /var/lib/apt/lists/* /root/.cache/pip

# 2. The simulation dependencies from the same script (v1.17.0, INSTALL_SIM branch), without gz-harmonic.
RUN apt-get update && apt-get install -y --no-install-recommends \
        bc dmidecode \
        gstreamer1.0-plugins-bad gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
        gstreamer1.0-plugins-ugly gstreamer1.0-libav libgstreamer-plugins-base1.0-dev \
        libeigen3-dev libimage-exiftool-perl libopencv-dev libxml2-utils pkg-config protobuf-compiler \
        libunwind-dev cppzmq-dev \
 && rm -rf /var/lib/apt/lists/*

# 3. Micro-XRCE-DDS-Agent at the pinned tag, against ROS Jazzy's own Fast DDS 2.14.6 / Fast CDR 2.2.7.
#    The agent's superbuild would otherwise fetch the moving 2.14.x / 2.2.x branches and install a second
#    Fast DDS into /usr/local. P2P profile off (it would fetch the XRCE client).
#    spdlog: the superbuild's own pinned v1.9.2 (static, bundled fmt). Ubuntu's spdlog 1.12 uses the
#    system fmt 9, which rejects the agent's endpoint logging (static assertion in fmt/core.h; first image
#    build, 2026-11-23). Tested in a throwaway container: builds in 78 s, links /opt/ros/jazzy Fast DDS.
#    Installed into /opt/xrce-agent; runs with ROS sourced (the entrypoint does that).
RUN git clone --depth 1 -b "${XRCE_AGENT_TAG}" https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /tmp/xrce \
 && test "$(git -C /tmp/xrce rev-parse HEAD)" = "${XRCE_AGENT_COMMIT}" \
 && . /opt/ros/jazzy/setup.sh \
 && cmake -S /tmp/xrce -B /tmp/xrce/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/xrce-agent \
        -DUAGENT_USE_SYSTEM_FASTDDS=ON -DUAGENT_USE_SYSTEM_FASTCDR=ON \
        -DUAGENT_P2P_PROFILE=OFF -DUAGENT_BUILD_TESTS=OFF \
 && cmake --build /tmp/xrce/build -j"${JOBS}" \
 && cmake --install /tmp/xrce/build \
 && rm -rf /tmp/xrce \
 && ln -s /opt/xrce-agent/bin/MicroXRCEAgent /usr/local/bin/MicroXRCEAgent \
 && echo /opt/xrce-agent/lib > /etc/ld.so.conf.d/xrce-agent.conf && ldconfig

# 4. px4_msgs at the commit matching the PX4 tag, in a colcon workspace (~/px4_ws).
#    First a message-by-message check against the PX4 clone's msg/ tree: the build stops on any difference.
USER ubuntu
WORKDIR /home/ubuntu
COPY --chown=ubuntu:ubuntu px4_msg/ /tmp/px4_iface/msg/
COPY --chown=ubuntu:ubuntu px4_srv/ /tmp/px4_iface/srv/
COPY --chown=ubuntu:ubuntu check_px4_msgs.py /tmp/px4_iface/
RUN git clone -b "${PX4_MSGS_BRANCH}" https://github.com/PX4/px4_msgs.git px4_ws/src/px4_msgs \
 && git -C px4_ws/src/px4_msgs checkout --detach "${PX4_MSGS_COMMIT}" \
 && rm -rf px4_ws/src/px4_msgs/.git \
 && python3 /tmp/px4_iface/check_px4_msgs.py /tmp/px4_iface/msg /tmp/px4_iface/srv px4_ws/src/px4_msgs
RUN . /opt/ros/jazzy/setup.sh && cd px4_ws \
 && MAKEFLAGS="-j${JOBS}" colcon build --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release \
 && rm -rf build log \
 && echo 'source ~/px4_ws/install/setup.bash' >> ~/.bashrc

LABEL org.opencontainers.image.description="PX4 ${PX4_TAG} (${PX4_COMMIT}) SITL toolchain, Micro-XRCE-DDS-Agent ${XRCE_AGENT_TAG}, px4_msgs ${PX4_MSGS_COMMIT}; PX4 source bind-mounted from the host"
